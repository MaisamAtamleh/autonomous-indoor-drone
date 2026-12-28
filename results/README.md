# Flight logs

Each file is the log that `mono_realtime_localization.exe` writes in every flight, one line per picture:
`frame, tracking (1 = tracked), state, map_id, tracked_points, line_corners_found, line_corners_tracked, line_segments, outside_found, outside_tracked`.
All flights: the same circle in the room with the white wall, 1800 ORB features (except 112357, which is in the second room).

| File | Version | Tracking after start | Losses | Min / avg tracked points |
|---|---|---|---|---|
| `line_corners_log_20261223_210052_OFF.csv` | original ORB-SLAM3 | 60.6% | 1 | 35 / 149 |
| `line_corners_log_20261223_212438_OFF.csv` | + Weak Texture | 100% | 0 | 37 / 131 |
| `line_corners_log_20261223_204510_ON.csv` | + Weak Texture + crossings | 97.2% | 1 | 32 / 214 |
| `line_corners_log_20261223_211201_ON.csv` | + Weak Texture + crossings | 100% | 0 | 31 / 181 |
| `line_corners_log_20261223_214244_ON.csv` | + crossings + Line Map | 100% | 0 | 32 / 180 |
| `line_corners_log_20261223_215625_ON.csv` | + crossings, Line Map off | 100% | 0 | 35 / 162 |
| `line_corners_log_20261224_093130_ON.csv` | **final code** | 100% | 0 | 45 / 180 |
| `line_corners_log_20261224_112357_ON.csv` | **final code, second room** | 100% | 0 | 59 / 194 |

"Tracking after start" = the share of pictures with `tracking=1`, counted from the first picture in which SLAM started
(after the first map was built).
To compute again:
```
python tools\summarize_logs.py results
```
