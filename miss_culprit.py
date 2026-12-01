import sys
from pathlib import Path
import pandas as pd

# Show full Unix timestamps instead of 1.796133e+09
pd.set_option("display.float_format", "{:.3f}".format)

# Usage: python miss_culprit.py <path to ..._scale.csv>
scale_path = Path(sys.argv[1])
stem = scale_path.name.replace("_scale.csv", "")

scale = pd.read_csv(scale_path)
misses = scale[scale.missed > 0][["t", "missed"]].reset_index(drop=True)

# The stall happens just BEFORE the late scale read, so look for another
# sensor's row stamped in the window [miss_t - WINDOW_S, miss_t].
# 30 ms covers a stall plus the ~12.5 ms sample period.
WINDOW_S = 0.030
others = ["env", "thermal", "bme", "lux", "radar"]

for name in others:
    path = scale_path.with_name(f"{stem}_{name}.csv")
    if not path.exists():
        continue
    t_other = pd.read_csv(path, usecols=["t"]).t.to_numpy()

    # For each miss: did this sensor log a row in the window before it?
    hits = [((t_other >= mt - WINDOW_S) & (t_other <= mt)).any() for mt in misses.t]
    misses[name] = hits

print(misses)
print("\nMisses with no sensor row nearby (likely SD):",
      (~misses[[c for c in others if c in misses]].any(axis=1)).sum(), "of", len(misses))