/*
  Mouse Scale - non-blocking multi-sensor logger
  Feather M4 Express + Adalogger FeatherWing (PCF8523 RTC + microSD, CS = 10)
  Sensors: NAU7802 (load cell), SCD-30 (CO2/T/RH), AMG8833 (8x8 thermal),
           BH1750 (lux), XM125 radar (CUSTOM sparse-IQ firmware, see contract below),
           BME680 (T/RH/pressure/gas; its pressure is also fed to the SCD-30)
  Display: 128x64 SH1107 OLED FeatherWing

  How it avoids waiting:
    - Each sensor is polled on its own schedule and only read when it has new data.
    - Each reading becomes one row/record in that sensor's RAM ring buffer.
    - The SD writer drains the buffers in <=512-byte pieces, one piece per loop pass,
      and skips its turn while the card reports busy (internal housekeeping).
    - "Heavy" I2C jobs (thermal frame, SCD-30, radar chunk, OLED page) run at most ONE
      per loop pass, in rotation, so a pass never blocks longer than the slowest one.
    - Radar frames are read in <=64-byte chunks, one chunk per heavy-job turn.
    - I2C runs at 400 kHz, dropping to 100 kHz only for SCD-30 transactions.
  The scale CSV has a "missed" column: NAU7802 conversions overwritten before being read.
  It should be ~0; if not, something is still blocking.

  Files, one per sensor per run, named from the RTC:
    <YYYYMMDD>/<hhmmss>_scale.csv     t,raw,tared,grams,missed
    <YYYYMMDD>/<hhmmss>_env.csv       t,co2_ppm,temp_c,rh_pct
    <YYYYMMDD>/<hhmmss>_lux.csv       t,lux
    <YYYYMMDD>/<hhmmss>_radar.csv     t,seq,flags,i0,q0,v0,...   (RADAR_RAW_MODE 0)
    <YYYYMMDD>/<hhmmss>_radar_iq.bin  header + frame records      (RADAR_RAW_MODE 1)
    <YYYYMMDD>/<hhmmss>_thermal.csv   t,ir_min,ir_max,ir_mean,ir_hot,px0..px63
    <YYYYMMDD>/<hhmmss>_bme.csv       t,temp_c,rh_pct,pressure_hpa,gas_ohm
  "t" is Unix time in seconds with ms precision, shared by all files, e.g.
    pd.to_datetime(df.t, unit="s"), then pd.merge_asof() to line sensors up.

  Radar binary file (little-endian):
    RadarBinHeader (see struct), then repeated records:
    uint32 t_sec, uint16 t_ms, uint16 len, uint32 seq, uint32 flags, len payload bytes.

  Radar firmware contract (what the custom XM125 firmware must implement):
    I2C address 0x52. Register address = 16 bits, register value = 32 bits, both
    big-endian on the wire. Reading N*4 bytes starting at register R returns
    R, R+1, ... (auto-increment). DATA is the exception (a byte stream).
      0x0000 VERSION           R
      0x0001 STATUS            R   bit0 busy, bit1 frame ready, bit2 calibration needed,
                                   bit3 data saturated, bit4 error
      0x0002 FRAME_SEQ         R   +1 per completed frame
      0x0003 FRAME_LEN         R   payload bytes of the ready frame
      0x0010 START_POINT       RW  A121 points (2.5 mm each)
      0x0011 NUM_POINTS        RW
      0x0012 STEP_LENGTH       RW
      0x0013 PROFILE           RW  1..5
      0x0014 HWAAS             RW
      0x0015 SWEEPS_PER_FRAME  RW
      0x0016 FRAME_RATE_mHz    RW
      0x0017 OUTPUT_MODE       RW  0 reduced, 1 raw
      0x0100 COMMAND           W   1 apply config + calibrate, 2 start, 3 stop,
                                   4 recalibrate, 5 ack frame
      0x1000 DATA              R   each read continues where the last one stopped;
                                   read position resets on ACK
    Frame payload, little-endian (STM32 native):
      reduced: per point: int16 I_mean, int16 Q_mean, uint16 var   (6 B/point)
               mean = average over the frame's sweeps; var = mean |x - mean|^2 over
               sweeps, scaled/clipped to uint16 (fast-motion energy)
      raw:     per sweep, per point: int16 I, int16 Q              (4 B/point/sweep)
    Firmware must double-buffer: a new frame never overwrites one being read. If the
    host is slow, frames are skipped and FRAME_SEQ shows the gap. It must keep
    answering STATUS reads while busy (calibrating).

  SD hot-plug: the FeatherWing has no card-detect line, so a failed write/sync is
  treated as "card pulled". With no card, a remount is tried every 10 s.

  Buttons: A = cycle page (WT -> ENV -> IR -> RAD -> INFO)
           B = 2-step grams calibration (saved to SD)
           C = tare

  Libraries: SdFat - Adafruit Fork (NOT the built-in SD library), Adafruit NAU7802,
             Adafruit SCD30, Adafruit AMG88xx, BH1750 (Christopher Laws),
             Adafruit BME680, RTClib, Adafruit SH110X, Adafruit GFX.
             (SparkFun XM125 library no longer needed.)
  Board: "Adafruit Feather M4 Express (SAMD51)".
*/

#include <Wire.h>
#include <SPI.h>
#include <SdFat.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <Adafruit_NAU7802.h>
#include <Adafruit_SCD30.h>
#include <Adafruit_AMG88xx.h>
#include <BH1750.h>
#include <Adafruit_BME680.h>
#include "RTClib.h"

// ===================================================================================
// Settings
// ===================================================================================

// >>> Mass of your calibration weight, in grams. <<<
#define KNOWN_MASS_G 20.0

// 1 = bus at 400 kHz (SCD-30 calls temporarily drop to 100 kHz). 0 = everything at
// 100 kHz; simpler, but AMG frames (~13 ms) then exceed a scale sample period.
#define USE_FAST_I2C 1
const uint32_t I2C_SLOW_HZ = 100000;                  // SCD-30 maximum
const uint32_t I2C_BUS_HZ = USE_FAST_I2C ? 400000 : I2C_SLOW_HZ;

// 1 = also stream tared scale counts to Serial (as the old sketch did).
#define SERIAL_SCALE 0

// Scale rate. SCALE_PERIOD_US must match (80 SPS -> 12500 us, 40 SPS -> 25000 us).
const NAU7802_SampleRate SCALE_RATE = NAU7802_RATE_80SPS;
const uint32_t SCALE_PERIOD_US = 12500;

// ---- Radar (custom firmware) ----
// 0 = reduced: per point mean IQ + across-sweep variance, logged as CSV (long runs)
// 1 = raw: every sweep's IQ, logged as binary (development / ground-truth runs)
#define RADAR_RAW_MODE 0
#define RADAR_ADDR 0x52

// A121 distances are in "points" of 2.5 mm. Set these to the cage geometry.
const uint32_t RADAR_START_POINT = 40;     // 40 * 2.5 = 100 mm from the sensor face
const uint32_t RADAR_NUM_POINTS = 14;      // 14 points ...
const uint32_t RADAR_STEP_LENGTH = 12;     // ... every 30 mm -> 100-490 mm
const uint32_t RADAR_PROFILE = 3;
const uint32_t RADAR_HWAAS = 16;           // raise if phase looks noisy
const uint32_t RADAR_SWEEPS = 8;           // spread within a frame = fast motion
const uint32_t RADAR_FRAME_mHz = 30000;    // 30 Hz: headroom for 2-4 Hz mouse breathing

const uint16_t RADAR_POLL_MS = 8;          // STATUS check interval (frame period ~33 ms)
const uint8_t RADAR_CHUNK = 64;            // bytes per DATA read (bounds bus hold time)
const uint16_t RADAR_MAX_FRAME = 2048;     // largest payload we accept
const uint32_t RADAR_RECAL_MS = 5000;      // min gap between recalibration requests

// The radar shares the main bus by default. To move it to its own bus later, point
// this at a second TwoWire on a free SERCOM (check the M4 variant pinout first).
TwoWire &radarBus = Wire;

// Poll intervals. These only decide how often we *check*; data is logged when new.
const uint16_t IR_MS = 100;            // AMG8833 runs at 10 frames/s
const uint16_t ENV_POLL_MS = 250;      // SCD-30 produces a reading every ~2 s

// BME680: one forced measurement (incl. 150 ms gas-heater pulse) started every
// BME_MS. It could go ~5/s, but the hotplate then warms the chip and biases its
// temperature/RH; 1 s keeps that small and gives the gas reading a steady cycle.
const uint16_t BME_MS = 1000;
#define BME_ADDR 0x77                  // 0x76 if the SDO/ADR jumper is bridged
const uint32_t SCD_PRESSURE_MS = 600000;  // re-send BME pressure to SCD-30 every 10 min

// 1000 ms keeps the OLED near ~3% of the bus (250 ms was ~13%).
const uint16_t DRAW_MS = 1000;         // screen refresh while awake
const uint32_t SLEEP_MS = 60000;       // blank the screen after 60 s idle (burn-in)
const uint32_t SD_RETRY_MS = 10000;    // remount attempt interval with no card
const uint32_t SYNC_MS = 2000;         // max data at risk per file on power loss
const size_t SD_CHUNK = 512;           // bytes per SD write call (one sector)

// Pins
#define SD_CS 10                       // Adalogger FeatherWing chip select on M4
#define MODE_BTN 9                     // OLED wing button A
#define CAL_BTN 6                      // OLED wing button B
#define TARE_BTN 5                     // OLED wing button C
#define OLED_ADDR 0x3C
#define CAL_FILE "CALIB.TXT"

// ===================================================================================
// Radar register map (must match the firmware contract in the header comment)
// ===================================================================================

const uint16_t REG_VERSION = 0x0000;
const uint16_t REG_STATUS = 0x0001;    // STATUS, FRAME_SEQ, FRAME_LEN read together
const uint16_t REG_CFG_FIRST = 0x0010; // START_POINT .. OUTPUT_MODE, 8 registers
const uint16_t REG_COMMAND = 0x0100;
const uint16_t REG_DATA = 0x1000;

const uint32_t ST_BUSY = 1UL << 0;
const uint32_t ST_FRAME_READY = 1UL << 1;
const uint32_t ST_CAL_NEEDED = 1UL << 2;
const uint32_t ST_SATURATED = 1UL << 3;
const uint32_t ST_ERROR = 1UL << 4;

const uint32_t CMD_APPLY = 1, CMD_START = 2, CMD_STOP = 3, CMD_RECAL = 4, CMD_ACK = 5;

// Binary file header (raw mode). headerBytes lets readers skip fields added later.
struct __attribute__((packed)) RadarBinHeader {
  char magic[4];                       // "XMIQ"
  uint16_t version;                    // file format version
  uint16_t headerBytes;
  uint32_t fwVersion;
  uint32_t startPoint, numPoints, stepLength, profile, hwaas, sweepsPerFrame, frameRate_mHz;
};

// Prefix of every binary frame record.
struct __attribute__((packed)) RadarRecHeader {
  uint32_t tSec;
  uint16_t tMs;
  uint16_t len;                        // payload bytes that follow
  uint32_t seq;
  uint32_t flags;                      // STATUS word when the frame was picked up
};

// ===================================================================================
// OLED that can be sent one page at a time
// ===================================================================================

// The stock display() sends the whole 1 KB framebuffer in one go (~25 ms at 400 kHz,
// ~90 ms at 100 kHz), long enough to miss scale samples. This subclass sends a single
// 8-pixel-tall page (64 bytes, ~2 ms) per call so the loop can interleave sensors.
class PagedSH1107 : public Adafruit_SH1107 {
 public:
  PagedSH1107(uint16_t w, uint16_t h, TwoWire *twi, int16_t rst, uint32_t preclk, uint32_t postclk)
      : Adafruit_SH1107(w, h, twi, rst, preclk, postclk) {}

  uint8_t pageCount() const { return (HEIGHT + 7) / 8; }

  // Mirrors the I2C branch of Adafruit_SH110X::display() for one full page, minus
  // its bus-speed changes (the bus stays at whatever we set).
  void pushPage(uint8_t p) {
    uint8_t *ptr = buffer + (uint16_t)p * WIDTH;
    uint8_t cmd[] = {0x00, (uint8_t)(SH110X_SETPAGEADDR + p),
                     (uint8_t)(0x10 + (_page_start_offset >> 4)),
                     (uint8_t)(_page_start_offset & 0xF)};
    i2c_dev->write(cmd, 4);

    uint8_t dataPrefix = 0x40;                       // "following bytes are pixel data"
    uint16_t maxChunk = i2c_dev->maxBufferSize() - 1;
    uint16_t left = WIDTH;
    while (left) {
      uint16_t n = min(left, maxChunk);
      i2c_dev->write(ptr, n, true, &dataPrefix, 1);
      ptr += n;
      left -= n;
    }
  }
};

// pre/post clock = bus speed, so the library's own display() (setup only) never
// leaves the bus at a different speed than the rest of the sketch expects.
PagedSH1107 display(64, 128, &Wire, -1, I2C_BUS_HZ, I2C_BUS_HZ);

// ===================================================================================
// Byte ring buffer + per-sensor log streams
// ===================================================================================

class ByteRing {
 public:
  ByteRing(uint8_t *mem, size_t size) : mem_(mem), size_(size) {}

  size_t used() const { return count_; }
  size_t size() const { return size_; }

  // All-or-nothing, so a full buffer drops whole rows rather than half a row.
  bool push(const char *data, size_t len) {
    if (len > size_ - count_) return false;
    for (size_t i = 0; i < len; i++) {
      mem_[head_] = data[i];
      head_ = (head_ + 1) % size_;
    }
    count_ += len;
    if (count_ > highWater) highWater = count_;
    return true;
  }

  // Longest stretch readable without wrapping, so SD can write straight from the ring.
  size_t contiguous(const uint8_t **p) const {
    *p = mem_ + tail_;
    size_t toEnd = size_ - tail_;
    return count_ < toEnd ? count_ : toEnd;
  }

  void consume(size_t n) {
    tail_ = (tail_ + n) % size_;
    count_ -= n;
  }

  void clear() { head_ = tail_ = count_ = 0; highWater = 0; }

  size_t highWater = 0;              // peak fill since the run started (INFO page)

 private:
  uint8_t *mem_;
  size_t size_;
  size_t head_ = 0, tail_ = 0, count_ = 0;
};

// One CSV row is built here with normal print() calls, then committed to a ring.
class LineBuf : public Print {
 public:
  using Print::write;
  size_t write(uint8_t c) override {
    if (len < sizeof(buf)) buf[len++] = (char)c;
    else overflow = true;
    return 1;
  }
  void reset() { len = 0; overflow = false; }

  // Thermal row ~360 chars; reduced radar row ~20 chars/point (~300 at 14 points).
  char buf[1024];
  size_t len = 0;
  bool overflow = false;
};

struct LogStream {
  LogStream(const char *n, const char *e, const char *h, uint8_t *mem, size_t sz)
      : name(n), ext(e), header(h), ring(mem, sz) {}
  const char *name;                  // file suffix: <hhmmss>_<name>.<ext>
  const char *ext;                   // "csv" or "bin"
  const char *header;                // CSV header; nullptr = generated (thermal, radar)
  ByteRing ring;
  FsFile file;
  uint32_t rows = 0;                 // rows/records buffered this run
  uint32_t dropped = 0;              // rows lost to a full buffer this run
  uint32_t lastSync = 0;
};

// Sized for several seconds of card stall at each stream's data rate
// (thermal ~3.6 KB/s, scale ~2.5 KB/s, radar ~7.5 KB/s reduced / ~13.4 KB/s raw).
// ~90-106 KB of the M4's 192 KB.
uint8_t scaleMem[16384], envMem[2048], luxMem[4096], thermMem[32768], bmeMem[4096];
uint8_t radarMem[RADAR_RAW_MODE ? 49152 : 32768];

LogStream sScale("scale", "csv", "t,raw,tared,grams,missed", scaleMem, sizeof scaleMem);
LogStream sEnv("env", "csv", "t,co2_ppm,temp_c,rh_pct", envMem, sizeof envMem);
LogStream sLux("lux", "csv", "t,lux", luxMem, sizeof luxMem);
#if RADAR_RAW_MODE
LogStream sRadar("radar_iq", "bin", nullptr, radarMem, sizeof radarMem);
#else
LogStream sRadar("radar", "csv", nullptr, radarMem, sizeof radarMem);
#endif
LogStream sTherm("thermal", "csv", nullptr, thermMem, sizeof thermMem);
LogStream sBme("bme", "csv", "t,temp_c,rh_pct,pressure_hpa,gas_ohm", bmeMem, sizeof bmeMem);

LogStream *streams[] = {&sScale, &sEnv, &sLux, &sRadar, &sTherm, &sBme};
const uint8_t N_STREAMS = sizeof(streams) / sizeof(streams[0]);

LineBuf line;                        // shared row builder (everything runs in loop())

// ===================================================================================
// Devices and state
// ===================================================================================

Adafruit_NAU7802 nau;
RTC_PCF8523 rtc;
Adafruit_SCD30 scd30;
Adafruit_AMG88xx amg;
BH1750 lightMeter;
Adafruit_BME680 bme;
SdFs sd;

bool haveSCD = false, haveAMG = false, haveBH = false, haveRadar = false, haveBME = false;

// Time base: RTC read once (aligned to a second edge), then millis() offsets.
// Avoids an RTC I2C read per row. Valid for ~49 days of uptime (millis wrap).
uint32_t anchorUnix = 0, anchorMillis = 0;

// Scale
const uint8_t AVG_N = 8;             // display smoothing / tare average
int32_t ring[AVG_N];
uint8_t ringIdx = 0;
bool ringFull = false;
int32_t tareOffset = 0;
float countsPerGram = 0;             // 0 = uncalibrated
uint32_t lastReadUs = 0, lastScalePollUs = 0;
uint32_t missedTotal = 0;            // missed conversions this run

// Estimated time of the last conversion (not of the last read). Accurate whenever a
// poll in the current window saw "not ready" first: the data then landed < 0.5 ms ago.
uint32_t lastConvUs = 0;
bool haveConv = false;
bool sawNotReady = false;

// Calibration capture (filled by pollScale while active)
bool calCapturing = false;
int64_t calSum = 0;
uint16_t calN = 0;

// Latest values, for the display only
float co2 = NAN, tempC = NAN, rh = NAN, lux = NAN;
float pixels[AMG88xx_PIXEL_ARRAY_SIZE];
float irMin = NAN, irMax = NAN, irMean = NAN;
uint8_t irHot = 0;
bool irValid = false;

float bmeT = NAN, bmeRH = NAN, bmeHpa = NAN;
uint32_t bmeGas = 0;                 // ohms; 0 = heater not stable yet

uint32_t lastIR = 0, lastEnvPoll = 0;
uint32_t lastBmeStart = 0, bmeReadyAt = 0, lastPressurePush = 0;
bool bmeMeasuring = false;
bool pressurePushed = false;         // SCD-30 has had at least one pressure update

// Radar reader state
enum RadarState : uint8_t { RADAR_IDLE, RADAR_READING };
RadarState radarState = RADAR_IDLE;
uint8_t radarRec[sizeof(RadarRecHeader) + RADAR_MAX_FRAME];   // record header + payload
uint8_t *const radarFrame = radarRec + sizeof(RadarRecHeader);
uint16_t radarLen = 0, radarGot = 0;
uint32_t radarSeq = 0, radarLastSeq = 0, radarFlags = 0, radarFrameMs = 0;
bool radarHaveSeq = false;
uint32_t radarVersion = 0;
uint32_t radarDropped = 0;           // frames skipped (FRAME_SEQ gaps) this run
uint32_t radarErrors = 0;            // I2C failures / bad lengths this run
uint32_t lastRadarPoll = 0, lastRecal = 0;

// Radar display stats
bool radValid = false;
float radRateHz = 0;
uint32_t radRateFrames = 0, radRateT0 = 0;
uint16_t radPeakIdx = 0;
float radPeakAmp = 0;
uint32_t radMotion = 0;              // sum of per-point variance (reduced mode)

// SD
bool logging = false;                // true = card mounted and run files open
bool calUnsaved = false;             // cal done with no card; save on next mount
uint32_t lastSdTry = 0, logStartMillis = 0;
char runDir[9] = "";                 // YYYYMMDD
char runStem[8] = "";                // hhmmss (+ optional letter)

// UI
enum { PAGE_WEIGHT, PAGE_ENV, PAGE_IR, PAGE_RADAR, PAGE_INFO, PAGE_COUNT };
uint8_t page = PAGE_WEIGHT;
bool lastModeBtn = HIGH, lastCalBtn = HIGH, lastTareBtn = HIGH;
uint32_t lastModePress = 0, lastInteraction = 0, lastDraw = 0;
bool screenOn = true;
int8_t pushNext = -1;                // next OLED page to send; -1 = idle

// ===================================================================================
// Small helpers
// ===================================================================================

// SCD-30 is limited to 100 kHz; bracket its transactions with these.
void i2cForSCD30() { if (USE_FAST_I2C) Wire.setClock(I2C_SLOW_HZ); }
void i2cRestore()  { if (USE_FAST_I2C) Wire.setClock(I2C_BUS_HZ); }

uint32_t nowUnix() { return anchorUnix + (millis() - anchorMillis) / 1000; }

// millis() value -> Unix seconds + milliseconds.
void splitTime(uint32_t ms, uint32_t &sec, uint16_t &frac) {
  uint32_t dt = ms - anchorMillis;
  sec = anchorUnix + dt / 1000;
  frac = dt % 1000;
}

// Writes "1763415123.456" for a millis() value.
void printTimestamp(Print &p, uint32_t ms) {
  uint32_t sec;
  uint16_t frac;
  splitTime(ms, sec, frac);
  p.print(sec);
  p.print('.');
  if (frac < 100) p.print('0');
  if (frac < 10) p.print('0');
  p.print(frac);
}

// Lock the time base to the RTC. Waits for the seconds digit to tick (<= 1 s, boot
// only) so millisecond offsets start from a real second boundary.
void anchorTime() {
  uint8_t s0 = rtc.now().second();
  while (rtc.now().second() == s0) delay(2);
  anchorMillis = millis();
  anchorUnix = rtc.now().unixtime();
}

// SdFat callback: stamps files with the RTC date/time instead of 1/1/2000.
void sdDateTime(uint16_t *date, uint16_t *time) {
  DateTime n(nowUnix());
  *date = FS_DATE(n.year(), n.month(), n.day());
  *time = FS_TIME(n.hour(), n.minute(), n.second());
}

// Finish a row in `line` and queue it on a stream. With no card the row is discarded.
void commitRow(LogStream &s) {
  if (!logging) return;
  line.println();
  if (line.overflow || !s.ring.push(line.buf, line.len)) s.dropped++;
  else s.rows++;
}

void pushSample(int32_t v) {
  ring[ringIdx] = v;
  ringIdx = (ringIdx + 1) % AVG_N;
  if (ringIdx == 0) ringFull = true;
}

int32_t readAveraged() {
  uint8_t n = ringFull ? AVG_N : ringIdx;
  if (n == 0) return 0;
  int64_t sum = 0;
  for (uint8_t i = 0; i < n; i++) sum += ring[i];
  return (int32_t)(sum / n);
}

// Little-endian 16-bit fields in radar payloads.
int16_t le16s(const uint8_t *p) { return (int16_t)(p[0] | (p[1] << 8)); }
uint16_t le16u(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }

// ===================================================================================
// Radar I2C helpers (16-bit register address, 32-bit big-endian registers)
// ===================================================================================

// Sets the register pointer and keeps the bus (repeated start) for the read.
bool radarSetAddr(uint16_t reg) {
  radarBus.beginTransmission(RADAR_ADDR);
  radarBus.write((uint8_t)(reg >> 8));
  radarBus.write((uint8_t)(reg & 0xFF));
  return radarBus.endTransmission(false) == 0;
}

bool radarReadBytes(uint16_t reg, uint8_t *dst, uint8_t n) {
  if (!radarSetAddr(reg)) return false;
  if (radarBus.requestFrom((uint8_t)RADAR_ADDR, (size_t)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) dst[i] = radarBus.read();
  return true;
}

// Reads n consecutive registers (firmware auto-increments).
bool radarReadRegs(uint16_t reg, uint32_t *out, uint8_t n) {
  uint8_t b[16];
  if (n > 4 || !radarReadBytes(reg, b, n * 4)) return false;
  for (uint8_t i = 0; i < n; i++) {
    const uint8_t *p = b + i * 4;
    out[i] = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
  }
  return true;
}

bool radarWriteReg(uint16_t reg, uint32_t v) {
  radarBus.beginTransmission(RADAR_ADDR);
  radarBus.write((uint8_t)(reg >> 8));
  radarBus.write((uint8_t)(reg & 0xFF));
  radarBus.write((uint8_t)(v >> 24));
  radarBus.write((uint8_t)(v >> 16));
  radarBus.write((uint8_t)(v >> 8));
  radarBus.write((uint8_t)v);
  return radarBus.endTransmission() == 0;
}

// Setup only (blocking is fine before logging starts): check the firmware answers,
// write the config, apply (includes sensor calibration), then start frames.
bool radarBegin() {
  if (!radarReadRegs(REG_VERSION, &radarVersion, 1)) return false;

  // Same order as registers 0x0010..0x0017.
  const uint32_t cfg[8] = {RADAR_START_POINT, RADAR_NUM_POINTS, RADAR_STEP_LENGTH,
                           RADAR_PROFILE, RADAR_HWAAS, RADAR_SWEEPS, RADAR_FRAME_mHz,
                           (uint32_t)RADAR_RAW_MODE};
  for (uint8_t i = 0; i < 8; i++)
    if (!radarWriteReg(REG_CFG_FIRST + i, cfg[i])) return false;

  radarWriteReg(REG_COMMAND, CMD_STOP);          // in case it was already running
  if (!radarWriteReg(REG_COMMAND, CMD_APPLY)) return false;

  // Calibration takes ~50 ms on the XM125; allow up to 2 s.
  uint32_t st = ST_BUSY, t0 = millis();
  while (millis() - t0 < 2000) {
    delay(10);
    if (!radarReadRegs(REG_STATUS, &st, 1)) return false;
    if (!(st & ST_BUSY)) break;
  }
  if (st & (ST_BUSY | ST_ERROR)) return false;

  lastRecal = millis();
  return radarWriteReg(REG_COMMAND, CMD_START);
}

// ===================================================================================
// Sensor polling - each returns immediately unless it has new data to log.
// The "heavy" ones return true when they used the bus (see serviceCore).
// ===================================================================================

void pollScale() {
  uint32_t nowUs = micros();
  // Don't touch the bus until the next conversion is nearly due, then check every
  // 0.5 ms. Gated on the last READ time, which self-corrects if the ADC clock drifts.
  if (nowUs - lastReadUs < SCALE_PERIOD_US * 3 / 4) return;
  if (nowUs - lastScalePollUs < 500) return;
  lastScalePollUs = nowUs;
  if (!nau.available()) { sawNotReady = true; return; }

  int32_t raw = nau.read();
  uint32_t ms = millis();

  // Missed conversions, measured from the last CONVERSION time (not read time), so a
  // read that is merely late isn't counted. Floor with 1/4-period slack for clock
  // drift: a read up to ~0.75 period late counts as caught; ~2 periods means one was
  // overwritten. (The NAU7802 has no sample counter, so this is the best available.)
  uint32_t missed = 0;
  if (haveConv) {
    uint32_t periods = (nowUs - lastConvUs + SCALE_PERIOD_US / 4) / SCALE_PERIOD_US;
    if (periods > 1) missed = periods - 1;
    if (periods == 0) periods = 1;               // at least one conversion happened

    if (sawNotReady) {
      lastConvUs = nowUs;                        // fresh anchor: landed < 0.5 ms ago
    } else {
      // No anchor: advance the grid, but never past "now".
      uint32_t est = lastConvUs + periods * SCALE_PERIOD_US;
      lastConvUs = ((int32_t)(est - nowUs) > 0) ? nowUs : est;
    }
  } else {
    lastConvUs = nowUs;
    haveConv = true;
  }
  sawNotReady = false;
  lastReadUs = nowUs;
  missedTotal += missed;

  pushSample(raw);
  if (calCapturing) { calSum += raw; calN++; }

  int32_t tared = raw - tareOffset;
#if SERIAL_SCALE
  Serial.println(tared);
#endif

  // raw is logged too, so tare/cal changes mid-run can be redone offline.
  line.reset();
  printTimestamp(line, ms);
  line.print(','); line.print(raw);
  line.print(','); line.print(tared);
  line.print(',');
  if (countsPerGram > 0) line.print(tared / countsPerGram, 3);
  else line.print("nan");
  line.print(','); line.print(missed);
  commitRow(sScale);
}

bool pollIR() {
  if (!haveAMG || millis() - lastIR < IR_MS) return false;
  lastIR = millis();
  amg.readPixels(pixels);            // 128 bytes, ~3 ms at 400 kHz

  float mn = pixels[0], mx = pixels[0], sum = 0;
  uint8_t hot = 0;
  for (uint8_t i = 0; i < AMG88xx_PIXEL_ARRAY_SIZE; i++) {
    float v = pixels[i];
    sum += v;
    if (v < mn) mn = v;
    if (v > mx) { mx = v; hot = i; }  // hottest pixel: row = idx/8, col = idx%8
  }
  irMin = mn; irMax = mx; irMean = sum / AMG88xx_PIXEL_ARRAY_SIZE; irHot = hot;
  irValid = true;

  line.reset();
  printTimestamp(line, lastIR);
  line.print(','); line.print(irMin, 2);
  line.print(','); line.print(irMax, 2);
  line.print(','); line.print(irMean, 2);
  line.print(','); line.print(irHot);
  for (uint8_t i = 0; i < AMG88xx_PIXEL_ARRAY_SIZE; i++) { line.print(','); line.print(pixels[i], 2); }
  commitRow(sTherm);
  return true;
}

// ---- SCD-30, read without waiting ----
// The Adafruit library delay()s ~3 ms between each command and its reply (Sensirion
// requires the gap), twice per reading: enough to miss scale samples. Here the gap
// is a state: send the command on one turn, read the reply on a later turn.
// (The library is still used for begin() and the occasional pressure update.)
const uint8_t SCD_ADDR = 0x61;
const uint16_t SCD_CMD_DATA_READY = 0x0202;
const uint16_t SCD_CMD_READ = 0x0300;
const uint8_t SCD_GAP_MS = 4;          // >= 3 ms command-to-read gap, plus margin

enum ScdState : uint8_t { SCD_IDLE, SCD_WAIT_READY, SCD_WAIT_DATA };
ScdState scdState = SCD_IDLE;
uint32_t scdCmdAt = 0;

bool scdSend(uint16_t cmd) {
  i2cForSCD30();
  Wire.beginTransmission(SCD_ADDR);
  Wire.write((uint8_t)(cmd >> 8));
  Wire.write((uint8_t)(cmd & 0xFF));
  bool ok = Wire.endTransmission() == 0;
  i2cRestore();
  return ok;
}

bool scdRead(uint8_t *b, uint8_t n) {
  i2cForSCD30();
  bool ok = Wire.requestFrom(SCD_ADDR, (size_t)n) == n;
  for (uint8_t i = 0; ok && i < n; i++) b[i] = Wire.read();
  i2cRestore();
  return ok;
}

// Sensirion CRC-8 (poly 0x31, init 0xFF) over one 2-byte word.
uint8_t scdCrc(const uint8_t *d) {
  uint8_t c = 0xFF;
  for (uint8_t i = 0; i < 2; i++) {
    c ^= d[i];
    for (uint8_t b = 0; b < 8; b++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x31) : (uint8_t)(c << 1);
  }
  return c;
}

// One float = two CRC-checked words: [b0 b1 crc][b2 b3 crc], big-endian.
bool scdFloat(const uint8_t *p, float &out) {
  if (scdCrc(p) != p[2] || scdCrc(p + 3) != p[5]) return false;
  uint32_t u = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[3] << 8) | p[4];
  memcpy(&out, &u, 4);
  return true;
}

// IDLE -> (every ENV_POLL_MS) send "data ready?" -> WAIT_READY -> (4 ms later) read
// the flag; if ready send "read" -> WAIT_DATA -> (4 ms later) read 18 bytes, log.
// Each step is one short transaction; returns true when it used the bus.
bool pollEnv() {
  if (!haveSCD) return false;
  uint32_t now = millis();

  if (scdState == SCD_IDLE) {
    if (now - lastEnvPoll < ENV_POLL_MS) return false;
    lastEnvPoll = now;
    if (scdSend(SCD_CMD_DATA_READY)) { scdState = SCD_WAIT_READY; scdCmdAt = now; }
    return true;
  }

  if (now - scdCmdAt < SCD_GAP_MS) return false;   // gap not over: let others run

  if (scdState == SCD_WAIT_READY) {
    uint8_t b[3];
    bool ready = scdRead(b, 3) && scdCrc(b) == b[2] && b[1] == 1;
    if (ready && scdSend(SCD_CMD_READ)) { scdState = SCD_WAIT_DATA; scdCmdAt = millis(); }
    else scdState = SCD_IDLE;
    return true;
  }

  // SCD_WAIT_DATA: CO2, T, RH as three CRC-checked floats.
  scdState = SCD_IDLE;
  uint8_t b[18];
  float c, t, h;
  if (!scdRead(b, 18) || !scdFloat(b, c) || !scdFloat(b + 6, t) || !scdFloat(b + 12, h)) return true;
  if (c <= 0) return true;               // CO2 = 0 during warm-up

  co2 = c; tempC = t; rh = h;

  line.reset();
  printTimestamp(line, scdCmdAt);        // when the read command was sent
  line.print(','); line.print(co2, 1);
  line.print(','); line.print(tempC, 2);
  line.print(','); line.print(rh, 1);
  commitRow(sEnv);
  return true;
}

void pollLux() {
  // Continuous mode: the sensor converts on its own; measurementReady() is just a
  // timer check (~120 ms), so neither call waits.
  if (!haveBH || !lightMeter.measurementReady()) return;
  float v = lightMeter.readLightLevel();
  if (v < 0) return;                    // -1 / -2 = read or config error
  lux = v;

  line.reset();
  printTimestamp(line, millis());
  line.print(','); line.print(lux, 1);
  commitRow(sLux);
}

// Called once a whole frame payload is in radarFrame: display stats + logging.
void radarFrameDone() {
  radValid = true;

  // Measured frame rate, updated about once a second.
  radRateFrames++;
  uint32_t now = millis();
  if (now - radRateT0 >= 1000) {
    radRateHz = radRateFrames * 1000.0f / (now - radRateT0);
    radRateFrames = 0;
    radRateT0 = now;
  }

  // Strongest point (display only). Reduced: 6 B/point. Raw: first sweep, 4 B/point.
  const uint8_t stride = RADAR_RAW_MODE ? 4 : 6;
  uint16_t nPts = radarLen / stride;
  if (RADAR_RAW_MODE && nPts > RADAR_NUM_POINTS) nPts = RADAR_NUM_POINTS;
  radPeakAmp = 0;
  radMotion = 0;
  for (uint16_t p = 0; p < nPts; p++) {
    const uint8_t *q = radarFrame + p * stride;
    float i = le16s(q), qv = le16s(q + 2);
    float amp = sqrtf(i * i + qv * qv);
    if (amp > radPeakAmp) { radPeakAmp = amp; radPeakIdx = p; }
    if (!RADAR_RAW_MODE) radMotion += le16u(q + 4);
  }

  if (!logging) return;

#if RADAR_RAW_MODE
  // Fill the record header in front of the payload, then push both in one piece.
  RadarRecHeader h;
  splitTime(radarFrameMs, h.tSec, h.tMs);
  h.len = radarLen;
  h.seq = radarSeq;
  h.flags = radarFlags;
  memcpy(radarRec, &h, sizeof h);
  if (!sRadar.ring.push((const char *)radarRec, sizeof h + radarLen)) sRadar.dropped++;
  else sRadar.rows++;
#else
  line.reset();
  printTimestamp(line, radarFrameMs);
  line.print(','); line.print(radarSeq);
  line.print(','); line.print(radarFlags);
  for (uint16_t p = 0; p < nPts; p++) {
    const uint8_t *q = radarFrame + p * 6;
    line.print(','); line.print(le16s(q));
    line.print(','); line.print(le16s(q + 2));
    line.print(','); line.print(le16u(q + 4));
  }
  commitRow(sRadar);
#endif
}

// A chunk read failed mid-frame: drop the frame (ACK resets the firmware's stream
// position) and count it, rather than log a frame with a hole in it.
void radarAbort() {
  radarErrors++;
  radarDropped++;
  radarWriteReg(REG_COMMAND, CMD_ACK);
  radarState = RADAR_IDLE;
}

// Two states: IDLE checks STATUS every RADAR_POLL_MS; READING pulls one <=64 B chunk
// per call. Returns true whenever it used the bus.
bool pollRadar() {
  if (!haveRadar) return false;

  if (radarState == RADAR_READING) {
    uint16_t left = radarLen - radarGot;
    uint8_t n = left < RADAR_CHUNK ? left : RADAR_CHUNK;
    if (!radarReadBytes(REG_DATA, radarFrame + radarGot, n)) { radarAbort(); return true; }
    radarGot += n;
    if (radarGot >= radarLen) {
      radarWriteReg(REG_COMMAND, CMD_ACK);       // firmware may now hand over the next frame
      radarState = RADAR_IDLE;
      radarFrameDone();
    }
    return true;
  }

  if (millis() - lastRadarPoll < RADAR_POLL_MS) return false;
  lastRadarPoll = millis();

  // STATUS, FRAME_SEQ, FRAME_LEN in one transaction.
  uint32_t r[3];
  if (!radarReadRegs(REG_STATUS, r, 3)) { radarErrors++; return true; }
  radarFlags = r[0];

  // Temperature drift etc.: let the firmware recalibrate, at most every RADAR_RECAL_MS.
  if ((radarFlags & ST_CAL_NEEDED) && millis() - lastRecal > RADAR_RECAL_MS) {
    radarWriteReg(REG_COMMAND, CMD_RECAL);
    lastRecal = millis();
    return true;
  }
  if (!(radarFlags & ST_FRAME_READY)) return true;

  uint32_t seq = r[1], len = r[2];

  // Same frame as last time (our ACK was lost): ACK again and skip it.
  if (radarHaveSeq && seq == radarLastSeq) {
    radarWriteReg(REG_COMMAND, CMD_ACK);
    return true;
  }
  // Bad length: skip the frame.
  if (len == 0 || len > RADAR_MAX_FRAME) {
    radarErrors++;
    radarWriteReg(REG_COMMAND, CMD_ACK);
    return true;
  }

  // Frames the firmware produced that we never saw.
  if (radarHaveSeq && seq - radarLastSeq > 1) radarDropped += seq - radarLastSeq - 1;
  radarLastSeq = seq;
  radarHaveSeq = true;

  radarSeq = seq;
  radarLen = (uint16_t)len;
  radarGot = 0;
  radarFrameMs = lastRadarPoll;      // within RADAR_POLL_MS of the frame finishing
  radarState = RADAR_READING;
  return true;
}

// Two-phase read: beginReading() just kicks off a forced measurement and returns;
// endReading() is only called once the measurement time has passed, because
// before that it would delay() until done.
void pollBME() {
  if (!haveBME) return;

  if (!bmeMeasuring) {
    if (millis() - lastBmeStart < BME_MS) return;
    lastBmeStart = millis();
    uint32_t end = bme.beginReading();
    if (end == 0) return;            // couldn't start; try next cycle
    bmeReadyAt = end + 5;            // small margin: the library rounds its duration down
    bmeMeasuring = true;
    return;
  }

  if ((int32_t)(millis() - bmeReadyAt) < 0) return;  // still measuring
  bmeMeasuring = false;
  if (!bme.endReading()) return;

  bmeT = bme.temperature;
  bmeRH = bme.humidity;
  bmeHpa = bme.pressure / 100.0f;    // library reports Pa
  bmeGas = bme.gas_resistance;

  line.reset();
  printTimestamp(line, lastBmeStart);   // time the measurement started
  line.print(','); line.print(bmeT, 2);
  line.print(','); line.print(bmeRH, 2);
  line.print(','); line.print(bmeHpa, 2);
  line.print(',');
  if (bmeGas > 0) line.print(bmeGas);
  else line.print("nan");               // heater not stable: no valid gas reading
  commitRow(sBme);

  pushPressureToSCD30();
}

// SCD-30 CO2 depends on air pressure. Feeding it the measured pressure replaces the
// fixed altitude setting (Sensirion: pressure compensation overrides altitude).
// Re-sent occasionally; weather moves pressure only slowly.
void pushPressureToSCD30() {
  if (!haveSCD || isnan(bmeHpa)) return;
  // Don't slip a command in between pollEnv's command and its reply.
  if (scdState != SCD_IDLE) return;
  if (pressurePushed && millis() - lastPressurePush < SCD_PRESSURE_MS) return;
  uint16_t mbar = (uint16_t)(bmeHpa + 0.5f);   // hPa == mbar
  if (mbar < 700 || mbar > 1400) return;       // outside SCD-30's accepted range
  i2cForSCD30();
  bool ok = scd30.startContinuousMeasurement(mbar);
  i2cRestore();
  if (ok) { pressurePushed = true; lastPressurePush = millis(); }
}

// One OLED page (64 B) per call, if a frame is being sent.
bool pushDisplayPage() {
  if (pushNext < 0) return false;
  display.pushPage(pushNext++);
  if (pushNext >= display.pageCount()) pushNext = -1;
  return true;
}

// ===================================================================================
// SD card: mount, name files, drain buffers, detect removal
// ===================================================================================

// Builds runDir/runStem from the clock and creates the day folder. If files for this
// second already exist (two runs in one second), a letter a-z is appended.
bool makeRunNames() {
  DateTime n(nowUnix());
  snprintf(runDir, sizeof runDir, "%04u%02u%02u", n.year(), n.month(), n.day());
  if (!sd.exists(runDir) && !sd.mkdir(runDir)) return false;

  char base[7];
  snprintf(base, sizeof base, "%02u%02u%02u", n.hour(), n.minute(), n.second());

  char probe[40];
  for (char suffix = 0; suffix <= 'z'; suffix = (suffix == 0) ? 'a' : suffix + 1) {
    if (suffix == 0) snprintf(runStem, sizeof runStem, "%s", base);
    else             snprintf(runStem, sizeof runStem, "%s%c", base, suffix);
    snprintf(probe, sizeof probe, "%s/%s_scale.csv", runDir, runStem);
    if (!sd.exists(probe)) return true;
  }
  return false;
}

bool saveCalibration() {
  FsFile f;
  if (!f.open(CAL_FILE, O_WRONLY | O_CREAT | O_TRUNC)) return false;
  f.println(countsPerGram, 6);
  return f.close();
}

void loadCalibration() {
  FsFile f;
  if (!f.open(CAL_FILE, O_RDONLY)) return;
  float v = f.parseFloat();
  f.close();
  if (v > 0) countsPerGram = v;
}

void writeThermalHeader(FsFile &f) {
  f.print("t,ir_min,ir_max,ir_mean,ir_hot");
  for (uint8_t p = 0; p < AMG88xx_PIXEL_ARRAY_SIZE; p++) { f.print(",px"); f.print(p); }
  f.println();
}

// Reduced: CSV header with i/q/v per point. Raw: binary header with the full config,
// so each .bin file can be decoded on its own.
void writeRadarHeader(FsFile &f) {
#if RADAR_RAW_MODE
  RadarBinHeader h;
  memcpy(h.magic, "XMIQ", 4);
  h.version = 1;
  h.headerBytes = sizeof h;
  h.fwVersion = radarVersion;
  h.startPoint = RADAR_START_POINT;
  h.numPoints = RADAR_NUM_POINTS;
  h.stepLength = RADAR_STEP_LENGTH;
  h.profile = RADAR_PROFILE;
  h.hwaas = RADAR_HWAAS;
  h.sweepsPerFrame = RADAR_SWEEPS;
  h.frameRate_mHz = RADAR_FRAME_mHz;
  f.write((const uint8_t *)&h, sizeof h);
#else
  f.print("t,seq,flags");
  for (uint32_t p = 0; p < RADAR_NUM_POINTS; p++) {
    f.print(",i"); f.print(p);
    f.print(",q"); f.print(p);
    f.print(",v"); f.print(p);
  }
  f.println();
#endif
}

void stopSD() {
  for (uint8_t i = 0; i < N_STREAMS; i++) {
    if (streams[i]->file.isOpen()) streams[i]->file.close();  // may fail if card gone
    streams[i]->ring.clear();
  }
  logging = false;
  lastSdTry = millis();               // next mount attempt in SD_RETRY_MS
}

// Mount, sync calibration, open a fresh file per sensor. True = logging.
bool startSD() {
  sd.end();                           // reset state from any earlier mount
  // Dedicated SPI: nothing else is on SPI, and it lets SdFat stream sectors faster.
  if (!sd.begin(SdSpiConfig(SD_CS, DEDICATED_SPI, SD_SCK_MHZ(12)))) return false;

  // A cal done while the card was out wins over the copy on the card.
  if (calUnsaved) { if (saveCalibration()) calUnsaved = false; }
  else loadCalibration();

  if (!makeRunNames()) return false;

  char path[40];
  for (uint8_t i = 0; i < N_STREAMS; i++) {
    LogStream &s = *streams[i];
    snprintf(path, sizeof path, "%s/%s_%s.%s", runDir, runStem, s.name, s.ext);
    if (!s.file.open(path, O_WRONLY | O_CREAT | O_TRUNC)) { stopSD(); return false; }

    if (s.header)            s.file.println(s.header);
    else if (&s == &sTherm)  writeThermalHeader(s.file);
    else if (&s == &sRadar)  writeRadarHeader(s.file);
    s.file.sync();

    s.ring.clear();
    s.rows = 0;
    s.dropped = 0;
    // Stagger sync times so the files don't all sync on the same pass.
    s.lastSync = millis() - i * (SYNC_MS / N_STREAMS);
  }

  missedTotal = 0;
  radarDropped = 0;
  radarErrors = 0;
  logging = true;
  logStartMillis = millis();
  return true;
}

void sdFail(const char *what) {
  Serial.print("SD ");
  Serial.print(what);
  Serial.println(" failed - card removed? logging stopped");
  stopSD();
}

// Write up to maxBytes from a stream's ring. False = card error (logging stopped).
bool writeChunk(LogStream &s, size_t maxBytes) {
  const uint8_t *p;
  size_t n = s.ring.contiguous(&p);
  if (n > maxBytes) n = maxBytes;
  if (n == 0) return true;
  if (s.file.write(p, n) != n) { sdFail("write"); return false; }
  s.ring.consume(n);
  return true;
}

// At most one write or one sync per call, so each loop pass stays short.
void serviceSD() {
  if (!logging || sd.isBusy()) return;   // busy card: skip; sensors keep running
  uint32_t now = millis();

  // 1) Write a full sector's worth from whichever stream has the most waiting.
  LogStream *best = nullptr;
  for (uint8_t i = 0; i < N_STREAMS; i++) {
    LogStream *s = streams[i];
    if (s->ring.used() >= SD_CHUNK && (!best || s->ring.used() > best->ring.used())) best = s;
  }
  if (best) { writeChunk(*best, SD_CHUNK); return; }

  // 2) Otherwise flush one overdue stream: write its partial data, then sync on a
  //    later pass. Slow streams (env, lux) reach the card this way, and a power cut
  //    loses at most ~SYNC_MS per file.
  for (uint8_t i = 0; i < N_STREAMS; i++) {
    LogStream &s = *streams[i];
    if (now - s.lastSync < SYNC_MS) continue;
    if (s.ring.used()) { writeChunk(s, SD_CHUNK); return; }
    if (!s.file.sync()) { sdFail("sync"); return; }
    s.lastSync = now;
    return;
  }
}

// With no card: retry the mount every SD_RETRY_MS. Each failed attempt can block
// for SdFat's init timeout - only while nothing is being logged anyway.
void checkSDRetry() {
  if (logging || millis() - lastSdTry < SD_RETRY_MS) return;
  lastSdTry = millis();
  if (startSD()) Serial.println("SD mounted - new run started");
}

// Everything that must keep running, including inside blocking UI flows (calibration).
void serviceCore() {
  pollScale();                        // every pass: cheap unless a sample is due

  // At most one heavy bus job per pass, rotating so none starves. Worst-case
  // blocking is then the slowest single job (~3-5 ms) instead of their sum.
  static uint8_t turn = 0;
  const uint8_t N_HEAVY = 4;
  for (uint8_t i = 0; i < N_HEAVY; i++) {
    uint8_t job = (turn + i) % N_HEAVY;
    bool used = (job == 0) ? pollIR()
              : (job == 1) ? pollEnv()
              : (job == 2) ? pollRadar()
              :              pushDisplayPage();
    if (used) { turn = job + 1; break; }
  }

  // Second chance right after a heavy job, when a sample is most likely waiting.
  pollScale();

  pollLux();                          // small transactions
  pollBME();
  serviceSD();                        // SPI, not I2C
}

// Keep sensors and SD running while waiting ms (replaces delay()).
void serviceFor(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) serviceCore();
}

// ===================================================================================
// Setup / loop
// ===================================================================================

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(I2C_BUS_HZ);

  display.begin(OLED_ADDR, true);
  display.setRotation(1);
  display.setTextColor(SH110X_WHITE);
  display.clearDisplay();
  display.display();

  if (!nau.begin()) { showError("NAU7802 not found"); while (1) delay(10); }
  nau.setLDO(NAU7802_3V0);
  nau.setGain(NAU7802_GAIN_128);
  nau.setRate(SCALE_RATE);
  for (uint8_t i = 0; i < 10; i++) { while (!nau.available()) delay(1); nau.read(); }  // settle
  nau.calibrate(NAU7802_CALMOD_INTERNAL);
  nau.calibrate(NAU7802_CALMOD_OFFSET);

  if (!rtc.begin()) { showError("RTC not found"); while (1) delay(10); }
  if (!rtc.initialized() || rtc.lostPower()) rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
  rtc.start();
  anchorTime();
  FsDateTime::setCallback(sdDateTime);

  i2cForSCD30();
  haveSCD = scd30.begin();
  // Altitude offset not needed: live BME680 pressure is sent instead (pollBME).
  // scd30.selfCalibrationEnabled(false); // disable ASC if it won't see fresh air daily
  i2cRestore();
  if (!haveSCD) showWarn("SCD30 not found");

  haveAMG = amg.begin();                  // default 0x69, 10 frames/s
  if (!haveAMG) showWarn("AMG8833 not found");

  haveBH = lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE);
  if (!haveBH) showWarn("BH1750 not found");

  // Custom firmware: config + calibrate + start (blocks ~0.1-2 s, setup only).
  haveRadar = radarBegin();
  if (haveRadar) radRateT0 = millis();
  else showWarn("XM125 fw not found");

  haveBME = bme.begin(BME_ADDR);
  if (haveBME) {
    // Bosch's suggested defaults for indoor air: moderate oversampling, light IIR
    // filter, 320 C / 150 ms heater pulse for the gas reading.
    bme.setTemperatureOversampling(BME680_OS_8X);
    bme.setHumidityOversampling(BME680_OS_2X);
    bme.setPressureOversampling(BME680_OS_4X);
    bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
    bme.setGasHeater(320, 150);
  } else {
    showWarn("BME680 not found");
  }

  pinMode(MODE_BTN, INPUT_PULLUP);
  pinMode(CAL_BTN, INPUT_PULLUP);
  pinMode(TARE_BTN, INPUT_PULLUP);

  // Initial tare from a few fresh samples.
  for (uint8_t i = 0; i < AVG_N; i++) { while (!nau.available()) delay(1); pushSample(nau.read()); }
  tareOffset = readAveraged();

  if (!startSD()) showWarn("No SD - retry 10s");
  lastSdTry = millis();

  Wire.setClock(I2C_BUS_HZ);              // reassert in case a begin() changed it
  lastInteraction = millis();
}

void loop() {
  serviceCore();
  handleButtons();
  checkSDRetry();
  updateDisplay();
}

// ===================================================================================
// Buttons, calibration
// ===================================================================================

void handleButtons() {
  bool aNow = digitalRead(MODE_BTN);
  bool bNow = digitalRead(CAL_BTN);
  bool cNow = digitalRead(TARE_BTN);
  bool aEdge = (lastModeBtn == HIGH && aNow == LOW);   // falling edge = fresh press
  bool bEdge = (lastCalBtn == HIGH && bNow == LOW);
  bool cEdge = (lastTareBtn == HIGH && cNow == LOW);

  if (aNow == LOW || bNow == LOW || cNow == LOW) lastInteraction = millis();

  // Asleep: the first press only wakes the screen.
  if (!screenOn && (aEdge || bEdge || cEdge)) {
    screenOn = true;
    redrawNow();
  } else if (screenOn) {
    if (aEdge && millis() - lastModePress > 200) {
      page = (page + 1) % PAGE_COUNT;
      lastModePress = millis();
      redrawNow();
    }
    if (bEdge) {
      runCalibration();                 // sensors + SD keep running inside
      lastInteraction = millis();
      bNow = digitalRead(CAL_BTN);
    }
    if (cEdge) tareOffset = readAveraged();
  }

  lastModeBtn = aNow;
  lastCalBtn = bNow;
  lastTareBtn = cNow;
}

// Average the next n scale conversions (logged as normal meanwhile).
int32_t captureScale(uint16_t n) {
  calSum = 0;
  calN = 0;
  calCapturing = true;
  while (calN < n) serviceCore();
  calCapturing = false;
  return (int32_t)(calSum / calN);
}

// One full press + release of B, with 40 ms debounce, servicing sensors throughout.
void waitCalButton() {
  while (digitalRead(CAL_BTN) == HIGH) serviceCore();
  serviceFor(40);
  while (digitalRead(CAL_BTN) == LOW) serviceCore();
  serviceFor(40);
}

void runCalibration() {
  calScreen("CAL 1/2", "Empty platform", "then press B");
  waitCalButton();
  int32_t zero = captureScale(32);

  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);  display.print("CAL 2/2");
  display.setCursor(0, 22); display.print("Place "); display.print(KNOWN_MASS_G, 1); display.print("g");
  display.setCursor(0, 44); display.print("then press B");
  pushWholeScreen();
  waitCalButton();
  int32_t loaded = captureScale(32);

  float cpg = (float)(loaded - zero) / KNOWN_MASS_G;
  if (cpg <= 0) {                       // wrong load direction or no change
    calScreen("CAL FAILED", "reading <= 0", "check direction");
    serviceFor(2500);
    return;
  }

  countsPerGram = cpg;
  tareOffset = zero;                    // adopt the cal zero as the current tare
  bool saved = logging && saveCalibration();
  if (!saved) calUnsaved = true;        // write it when a card is mounted

  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);  display.print("CAL DONE");
  display.setCursor(0, 22); display.print(cpg, 2); display.print(" cts/g");
  display.setCursor(0, 44); display.print(saved ? "saved to SD" : "no SD - saves later");
  pushWholeScreen();
  serviceFor(2500);
}

void calScreen(const char *l1, const char *l2, const char *l3) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);  display.print(l1);
  display.setCursor(0, 22); display.print(l2);
  display.setCursor(0, 44); display.print(l3);
  pushWholeScreen();
}

// ===================================================================================
// Display
// ===================================================================================

// Send the whole framebuffer; pages go out through the heavy-job rotation in
// serviceCore, so sensors keep their turns while it's sent.
void pushWholeScreen() {
  pushNext = 0;
  while (pushNext >= 0) serviceCore();
}

// Render now and start the incremental send (used for button feedback).
void redrawNow() {
  drawScreen();
  pushNext = 0;
  lastDraw = millis();
}

// Renders frames and starts their send; pages are sent by pushDisplayPage().
void updateDisplay() {
  // Sleep: blank framebuffer = all pixels off (no burn-in). Logging is unaffected.
  if (screenOn && millis() - lastInteraction > SLEEP_MS) {
    screenOn = false;
    display.clearDisplay();
    pushNext = 0;
  }

  // Only start a new frame once the previous one is fully sent (no tearing).
  if (screenOn && pushNext < 0 && millis() - lastDraw >= DRAW_MS) redrawNow();
}

void drawHeader() {
  DateTime now(nowUnix());
  char hhmmss[] = "hh:mm:ss";
  now.toString(hhmmss);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(hhmmss);

  const char *tag = (page == PAGE_WEIGHT) ? "WT"
                  : (page == PAGE_ENV)    ? "ENV"
                  : (page == PAGE_IR)     ? "IR"
                  : (page == PAGE_RADAR)  ? "RAD"
                  : "INFO";
  int tagW = (int)strlen(tag) * 6;
  display.setCursor(128 - tagW, 0);
  display.print(tag);
  if (logging) { display.setCursor(128 - tagW - 12, 0); display.print("*"); }    // REC
  else         { display.setCursor(128 - tagW - 24, 0); display.print("SD?"); }  // no card
}

void drawWeightPage() {
  int32_t tared = readAveraged() - tareOffset;
  display.setTextSize(3);
  display.setCursor(0, 20);
  if (countsPerGram > 0) display.print(tared / countsPerGram, 1);
  else                   display.print(tared);
  display.setTextSize(1);
  display.setCursor(0, 44);
  display.print(countsPerGram > 0 ? "grams" : "counts (uncal)");
  display.setCursor(0, 54);
  display.print("C=tare  B=cal");
}

// Five text rows. T/RH come from the BME680 when present (the SCD-30's own
// temperature reads high from self-heating), otherwise from the SCD-30.
void drawEnvPage() {
  display.setTextSize(1);

  display.setCursor(0, 12);
  display.print("CO2 ");
  if (!haveSCD)        display.print("n/a");
  else if (isnan(co2)) display.print("warming up");
  else { display.print((int)co2); display.print(" ppm"); }

  float t = haveBME ? bmeT : tempC;
  float h = haveBME ? bmeRH : rh;
  display.setCursor(0, 22);
  display.print("T ");
  if (isnan(t)) display.print("--");
  else { display.print(t, 1); display.print("C RH "); display.print((int)h); display.print('%'); }

  display.setCursor(0, 32);
  display.print("P ");
  if (isnan(bmeHpa)) display.print(haveBME ? "--" : "n/a");
  else { display.print(bmeHpa, 1); display.print(" hPa"); }

  display.setCursor(0, 42);
  display.print("Gas ");
  if (!haveBME)         display.print("n/a");
  else if (bmeGas == 0) display.print("heating");
  else { display.print(bmeGas / 1000.0f, 1); display.print(" kOhm"); }

  display.setCursor(0, 52);
  display.print("Lux ");
  if (!haveBH)         display.print("n/a");
  else if (isnan(lux)) display.print("...");
  else                 display.print(lux, 1);
}

void drawIRPage() {
  display.setTextSize(1);
  if (!haveAMG) { display.setCursor(0, 28); display.print("AMG8833 not found"); return; }
  if (!irValid) { display.setCursor(0, 28); display.print("IR reading..."); return; }

  // Cells above the frame midpoint are filled, so a warm blob (mouse) shows up
  // regardless of room temperature. If mirrored, flip r or c in the index.
  float thr = (irMin + irMax) * 0.5f;
  const int cell = 5, x0 = 0, y0 = 14;  // 8*5 = 40 px grid
  for (uint8_t r = 0; r < 8; r++)
    for (uint8_t c = 0; c < 8; c++)
      if (pixels[r * 8 + c] >= thr)
        display.fillRect(x0 + c * cell, y0 + r * cell, cell, cell, SH110X_WHITE);

  display.setCursor(48, 16); display.print("Mx"); display.print(irMax, 1);
  display.setCursor(48, 30); display.print("Mn"); display.print(irMin, 1);
  display.setCursor(48, 44); display.print("Av"); display.print(irMean, 1);
}

void drawRadarPage() {
  display.setTextSize(1);
  if (!haveRadar) { display.setCursor(0, 28); display.print("XM125 fw not found"); return; }
  if (!radValid)  { display.setCursor(0, 28); display.print("Radar starting..."); return; }

  // Mode + measured frame rate
  display.setCursor(0, 12);
  display.print(RADAR_RAW_MODE ? "RAW " : "RED ");
  display.print(radRateHz, 1); display.print(" Hz");

  display.setCursor(0, 22);
  display.print("Seq "); display.print(radarSeq);

  display.setCursor(0, 32);
  display.print("Drop "); display.print(radarDropped);
  display.print(" Err "); display.print(radarErrors);

  // Strongest point: distance = (start + idx*step) * 2.5 mm
  display.setCursor(0, 42);
  display.print("Pk ");
  display.print((uint32_t)((RADAR_START_POINT + radPeakIdx * RADAR_STEP_LENGTH) * 2.5f));
  display.print("mm A"); display.print((uint32_t)radPeakAmp);

  // Motion (reduced mode) and live status flags
  display.setCursor(0, 52);
  if (!RADAR_RAW_MODE) { display.print("Mot "); display.print(radMotion); display.print(' '); }
  if (radarFlags & ST_CAL_NEEDED) display.print("CAL ");
  if (radarFlags & ST_SATURATED)  display.print("SAT ");
  if (radarFlags & ST_ERROR)      display.print("ERR");
}

void print2(uint32_t v) { if (v < 10) display.print('0'); display.print(v); }

// Elapsed ms as [Dd ]HH:MM:SS.
void printDuration(uint32_t ms) {
  uint32_t s = ms / 1000;
  uint32_t d = s / 86400; s %= 86400;
  uint32_t h = s / 3600;  s %= 3600;
  uint32_t m = s / 60;    s %= 60;
  if (d > 0) { display.print(d); display.print("d "); }
  print2(h); display.print(':'); print2(m); display.print(':'); print2(s);
}

void drawInfoPage() {
  display.setTextSize(1);

  if (!logging) {
    display.setCursor(0, 16);
    display.print("SD: not mounted");
    display.setCursor(0, 28);
    uint32_t since = millis() - lastSdTry;
    uint32_t left = (since < SD_RETRY_MS) ? (SD_RETRY_MS - since + 999) / 1000 : 0;
    display.print("Retry in "); display.print(left); display.print("s");
    display.setCursor(0, 40);
    if (calUnsaved) display.print("Cal pending save");
    return;
  }

  // Health: worst buffer peak (%) and total rows dropped to full buffers.
  uint32_t dropped = 0;
  uint8_t peakPct = 0;
  for (uint8_t i = 0; i < N_STREAMS; i++) {
    dropped += streams[i]->dropped;
    uint8_t pct = (uint8_t)(100UL * streams[i]->ring.highWater / streams[i]->ring.size());
    if (pct > peakPct) peakPct = pct;
  }

  display.setCursor(0, 12); display.print("Run  "); display.print(runDir); display.print('/'); display.print(runStem);
  display.setCursor(0, 22); display.print("Rec  "); printDuration(millis() - logStartMillis);
  display.setCursor(0, 32); display.print("Rows "); display.print(sScale.rows); display.print(" scale");
  display.setCursor(0, 42); display.print("Miss "); display.print(missedTotal);
  display.print(" Drop "); display.print(dropped);
  display.setCursor(0, 52); display.print("Buf "); display.print(peakPct); display.print('%');
  display.print(" RDrop "); display.print(radarDropped);
}

// Renders into the framebuffer only; sending happens in pushDisplayPage().
void drawScreen() {
  display.clearDisplay();
  drawHeader();
  switch (page) {
    case PAGE_WEIGHT: drawWeightPage(); break;
    case PAGE_ENV:    drawEnvPage();    break;
    case PAGE_IR:     drawIRPage();     break;
    case PAGE_RADAR:  drawRadarPage();  break;
    case PAGE_INFO:   drawInfoPage();   break;
  }
}

// Setup-time messages: blocking full send is fine before logging starts.
void showError(const char *msg) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);  display.print("ERROR:");
  display.setCursor(0, 12); display.print(msg);
  display.display();
  Serial.println(msg);
}

void showWarn(const char *msg) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);  display.print("WARN:");
  display.setCursor(0, 12); display.print(msg);
  display.display();
  Serial.println(msg);
  delay(1500);
}
