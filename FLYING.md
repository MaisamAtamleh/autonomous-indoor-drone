# איך מטיסים

לפני הכול: ההתקנה ב-[INSTALL.md](INSTALL.md), ו-`0_check_setup.bat` בלי FAIL.

## השרשרת

```
DJI Neo --WiFi--> טלפון (DJI Fly, מסך הג'ויסטיקים) --USB--> מחשב
   מחשב: scrcpy (מסך הטלפון) -> OBS (Window Capture, 1280x720) -> OBS Virtual Camera
         -> mono_realtime_localization.exe (חיתוך + מסכה -> ORB-SLAM3 + YOLOv8)
              -> nav_status.txt, door_frame.txt, map_snapshot.txt
         -> door_watch.py (YOLOE: דלת פתוחה, חפצים)
         -> המשימה (Python) -> ADB: נגיעות על הג'ויסטיקים בטלפון
```
לרחפן אין SDK, ולכן DJI Fly חייב להיות על **מסך הג'ויסטיקים הידני** בזמן כל הטיסה.

## בטיחות
- **אגודל ליד LAND** ב-DJI Fly כל הטיסה. ‏**Ctrl+C** בחלון המשימה עוצר את הפקודות, וה-Neo מרחף לבד.
- **סוללה מלאה**, ושטח פתוח של 3–4 מטר מסביב לנקודת ההתחלה.
- **אור קבוע, בלי שמש ישירה על קירות לבנים.**
- הסקריפטים לא טסים קדימה כש-SLAM לא רואה: הם מרחפים עד שהוא חוזר.

## בכל טיסה (4 חלונות)

| # | מה | איך |
|---|---|---|
| 1 | מסך הטלפון | הטלפון מחובר בכבל, DJI Fly מחובר לרחפן ← `1_start_phone_mirror.bat` |
| 2 | ‏OBS | לפתוח OBS. הסצנה `drone` מראה את חלון scrcpy ← **Start Virtual Camera** |
| 3 | ‏SLAM | `2_start_slam.bat` |
| 4 | ‏YOLO | `3_start_door_watch.bat`, אחרי שחלון ה-SLAM מראה תמונה |
| 5 | משימה | `4_mission1.bat` או `5_mission2.bat` |

**בחלון ה-SLAM צריך לראות:**
```
Video crop from video_roi.txt: x=110 y=3 1018x714
Loaded ui_mask.png: 26% of the video is overlay strokes (inpainted)
[Enhance] CLAHE for SLAM: OFF
[WeakTexture] ON  extra FAST thresholds for empty cells: 3 2
[LineCorners] ON
[LineMap] direct pairing of line crossings for new map points: ON
YOLOv8 loaded successfully.
```
אם כתוב `video_roi.txt does not fit` או `Mask DISABLED`, תצוגת OBS שונה משלנו ← [NEW_ROOM.md](NEW_ROOM.md), חלק 2.

## משימה 1 (רחפן 1)
התחלה: חדר 1, נקודה פתוחה, הדלת למסדרון פתוחה.
1. חלונות 1–4 רצים.
2. `4_mission1.bat` ← שואל מה לחפש (למשל `teddy bear`; ENTER = בלי חיפוש).
3. ממריאים **ידנית** ב-DJI Fly, עוברים ל-**manual control** (הג'ויסטיקים מופיעים), אגודל ליד LAND ← ENTER.

מה קורה: טיפוס ← סיבוב מלא בחדר (Ctrl+C פעם אחת מסיים את הסיבוב מוקדם) ← מציאת הדלת במצלמה ←
התקרבות ומעבר בדלת ← חדר 2: סריקה וחיפוש ← ריחוף והודעה לרחפן 2 (מופיעה בגדול בחלון ה-SLAM).
בסוף מודפסת שאלה על הגובה שמראה DJI Fly (H): מקלידים אותו, וממנו מחושב קנה המידה של המפה במטרים.
תוצאת החיפוש נשמרת ב-`ORB_SLAM3\build_vs2022\Release\search_<word>.png`.

אפשרויות: `4_mission1.bat --dry-run` (רק מזהה ומדפיס, לא מזיז), ‏`--no-scan`, ‏`--find chair`.

## משימה 2 (רחפן 2)
התחלה: במסדרון אחרי דלת 2, הפנים לאורך המסדרון.
1. חלונות 1–4 רצים.
2. `5_mission2.bat` ← שואל מה לחפש (ENTER = מה שרחפן 1 חיפש).
3. המראה ידנית, manual control, ריחוף נמוך במסדרון ← ENTER.

מה קורה: יציאה מהמסדרון לכיוון שבו המצלמה רואה חדר (טלוויזיה, ספה, כיסא, שולחן). דלת סגורה אף פעם לא נבחרת כדרך ←
סריקה במעגל גדול (`Release\scan_seen.csv`) ← תוצאת החיפוש ← ריחוף.

אפשרויות: `--dry-run`, ‏`--scan-only`, ‏`--enter-only`, ‏`--find chair`.

## בסוף
‏Ctrl+C בחלון ה-SLAM. הוא שומר את המפה (`realtime_map_points.ply`), את המסלול ואת החפצים (קובצי PLY ל-CloudCompare),
ואת ה-log של הטיסה (`line_corners_log_<תאריך>_ON.csv`). כל הקבצים נשמרים ב-`ORB_SLAM3\build_vs2022\Release`.

## בדיקות בלי לטוס
- `python python\drone_control.py`: שולט ברחפן בפקודות שמקלידים (forward, ‏left-rotate, ‏up...). כך בודקים את הג'ויסטיקים.
- `4_mission1.bat --dry-run`: כל המשימה בלי שליחת פקודות לרחפן.
