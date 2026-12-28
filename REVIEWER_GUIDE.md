# מדריך לבודק ולמנחה (Reviewer Guide)

**פרויקט 3444** · מבצעות: Malak Abu Shkara, Maisam Atamleh · מנחה: פרופ׳ דן פלדמן · דצמבר 2026

## להריץ אצלך
1. [INSTALL.md](INSTALL.md), **חלק A** (מוכן להרצה, בלי Visual Studio): להוריד את הריפוזיטורי, ואת ה-zip מ-Releases, ולחלץ אותו לתוך התיקייה.
   אחר כך: Visual C++ Redistributable, ‏Python ו-`pip install -r requirements.txt`, ‏scrcpy, ‏OBS (ייבוא הסצנה), והטלפון.
2. `0_check_setup.bat`: בודק הכול ואומר בדיוק מה חסר.
3. [FLYING.md](FLYING.md): ‏`1_start_phone_mirror` ← OBS Virtual Camera ← `2_start_slam` ← `3_start_door_watch` ← `4_mission1`.

**בלי רחפן:** `4_mission1.bat --dry-run` מריץ את כל ההחלטות בלי לשלוח פקודות.

**עם ציוד אחר:** טלפון אחר מכיילים עם `setup\calibrate_sticks.py`. תצוגת OBS אחרת מטפלים לפי [NEW_ROOM.md](NEW_ROOM.md).

## מה כדאי לקרוא
| קובץ | מה יש בו |
|---|---|
| `ORB_SLAM3/src/ORBextractor.cc` | ‏Weak Texture, וחיתוכי הקווים (LSD, חיתוכים בתוך התמונה ומחוצה לה, מתאר משני הקווים) |
| `ORB_SLAM3/src/ORBmatcher.cc` | ‏Line Map: התאמה ישירה של חיתוך לחיתוך עם בדיקה אפיפולרית; הפרדה בין חיתוכים לנקודות ORB במעקב |
| `ORB_SLAM3/src/LocalMapping.cc` | מונה של נקודות מפה מחיתוכים |
| `ORB_SLAM3/src/Frame.cc`, `include/Frame.h` | אזור חיפוש מורחב לחיתוכים מחוץ לתמונה |
| `ORB_SLAM3/Examples/Monocular/mono_realtime_localization.cc` | התוכנית: SLAM חי מ-OBS, חיתוך ומסכה, YOLOv8 ברקע, וקבצים למשימות (`nav_status.txt`, ‏`map_snapshot.txt`) |
| `python/autopilot_circle.py` | הסיבוב בחדר עם כללי הבטיחות |
| `python/find_doorway_approach.py` | משימה 1 |
| `python/mission2_route_search.py` | משימה 2 |
| `python/drone_control.py` | שליטה ברחפן: נגיעות על הג'ויסטיקים דרך ADB |

## התוצאות
‏ORB-SLAM3 המקורי איבד מעקב בקיר הלבן ולא התאושש (60.6% מהזמן במעקב). הקוד הסופי: 100% מעקב, בלי איבודים, ובשני חדרים.
‏Line Map: פי 2.6 נקודות מפה מחיתוכים, ופי 1.8 חיתוכים שנעקבו. הגרפים ב-`docs/graphs`, וה-log של הטיסות ב-`results/`.

## מגבלות ידועות
שמש ישירה על קיר לבן מקשה על המעקב. נקודות הג'ויסטיקים, החיתוך והמסכה מותאמים לציוד שלנו (יש כלים לכיול מחדש).
פירוט: [README.md](README.md#מגבלות-ידועות).
