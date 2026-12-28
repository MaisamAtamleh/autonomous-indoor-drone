# קובצי ה-log של הטיסות

כל קובץ הוא log שהתוכנית `mono_realtime_localization.exe` כותבת בכל טיסה, שורה לכל תמונה:
`frame, tracking (1 = במעקב), state, map_id, tracked_points, line_corners_found, line_corners_tracked, line_segments, outside_found, outside_tracked`.
כל הטיסות: אותו סיבוב בחדר עם הקיר הלבן, 1800 נקודות ORB (חוץ מ-112357, שהיא בחדר השני).

| קובץ | גרסה | מעקב אחרי ההתחלה | איבודים | מינימום / ממוצע נקודות |
|---|---|---|---|---|
| `line_corners_log_20261223_210052_OFF.csv` | ORB-SLAM3 המקורי | 60.6% | 1 | 35 / 149 |
| `line_corners_log_20261223_212438_OFF.csv` | + Weak Texture | 100% | 0 | 37 / 131 |
| `line_corners_log_20261223_204510_ON.csv` | + Weak Texture + חיתוכים | 97.2% | 1 | 32 / 214 |
| `line_corners_log_20261223_211201_ON.csv` | + Weak Texture + חיתוכים | 100% | 0 | 31 / 181 |
| `line_corners_log_20261223_214244_ON.csv` | + חיתוכים + Line Map | 100% | 0 | 32 / 180 |
| `line_corners_log_20261223_215625_ON.csv` | + חיתוכים, Line Map כבוי | 100% | 0 | 35 / 162 |
| `line_corners_log_20261224_093130_ON.csv` | **הקוד הסופי** | 100% | 0 | 45 / 180 |
| `line_corners_log_20261224_112357_ON.csv` | **הקוד הסופי, חדר שני** | 100% | 0 | 59 / 194 |

"מעקב אחרי ההתחלה" = אחוז התמונות עם `tracking=1`, מהתמונה הראשונה שבה ה-SLAM התחיל (אחרי בניית המפה הראשונה).
חישוב מחדש:
```
python tools\summarize_logs.py results
```
