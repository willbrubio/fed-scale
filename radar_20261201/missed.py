import pandas as pd

df = pd.read_csv("C:\\Users\\william.b\\Documents\\Github\\fed-scale\\radar_20261201\\134738_scale.csv")
m = df[df.missed > 0]
print(m[["t", "missed"]])
print(m.t.diff().describe())
