# התקנה במחשב חדש (Windows 10/11, ‏64 ביט)

יש שתי דרכים:
- **חלק A: מוכן להרצה (מומלץ).** בלי Visual Studio ובלי לבנות. כ-20 דקות.
- **חלק B: בנייה מהקוד.** רק למי שרוצה לשנות את קוד ה-C++ של ORB-SLAM3.

בסוף כל דרך מריצים `0_check_setup.bat`, שבודק הכול ואומר מה חסר.

---

## חלק A: מוכן להרצה

### 1. להוריד את הפרויקט
1. ב-GitHub: **Code ← Download ZIP**, ולחלץ לתיקייה בלי רווחים ובלי עברית בנתיב, למשל `C:\Drone_SLAM`.
   (או: `git clone <כתובת הריפוזיטורי> C:\Drone_SLAM`)
2. ב-GitHub, בצד ימין: **Releases ←** להוריד את `Drone_SLAM_Windows_ready.zip`.
3. לחלץ את ה-zip **לתוך** `C:\Drone_SLAM`. אחרי החילוץ צריך להיות קיים הקובץ
   `C:\Drone_SLAM\ORB_SLAM3\build_vs2022\Release\mono_realtime_localization.exe`, ולידו קובצי ה-DLL.

ה-DLL של OpenCV, ‏Pangolin, ‏GLEW, ‏Boost ו-OpenSSL נמצאים ליד ה-exe, ולכן **לא צריך להתקין את הספריות ולא לשנות PATH**.

### 2. ‏Microsoft Visual C++ Redistributable
להתקין (חינם, דקה): https://aka.ms/vs/17/release/vc_redist.x64.exe

### 3. ‏Python
1. להתקין **Python 3.12 (64-bit)** מ-https://www.python.org/downloads/ ולסמן **"Add python.exe to PATH"**.
2. בחלון PowerShell, בתיקיית הפרויקט:
   ```
   cd C:\Drone_SLAM
   python -m pip install -r requirements.txt
   ```
   (מתקין numpy, ‏opencv-python, ‏matplotlib, ‏ultralytics ו-torch. לוקח כמה דקות.)
3. בהרצה הראשונה של `3_start_door_watch.bat`, ‏ultralytics מוריד את מודל YOLOE (צריך אינטרנט פעם אחת).

### 4. ‏scrcpy (מסך הטלפון במחשב) ו-ADB
1. להוריד `scrcpy-win64-vX.Y.zip` מ-https://github.com/Genymobile/scrcpy/releases
2. לחלץ לתוך `C:\Drone_SLAM\tools\` (נוצרת תיקייה כמו `tools\scrcpy-win64-v4.1`).
   בתוכה יש גם `adb.exe`, והקוד מוצא אותו לבד, בלי PATH.

### 5. ‏OBS Studio
1. להתקין מ-https://obsproject.com
2. **Settings ← Video:** ‏Base (Canvas) **1280x720**, ‏Output **1280x720**, ‏FPS **30**.
3. **Scene Collection ← Import ←** לבחור `config\obs\Drone_SLAM_scene.json`, ואז לבחור אותה בתפריט Scene Collection.
   בסצנה יש מקור אחד, `drone`: **Window Capture** של חלון scrcpy, עם **Stretch to bounds 1280x720**.
4. אם החלון לא נמצא (טלפון אחר): לחיצה כפולה על `drone` ← **Window** ← לבחור את חלון scrcpy.
5. **Start Virtual Camera** (בצד ימין למטה).

### 6. הטלפון (פעם אחת)
1. **Developer options** (לוחצים 7 פעמים על Build number) ← **USB debugging = ON**.
2. לחבר בכבל למחשב, ולאשר "Allow USB debugging" עם **Always**.
3. **"נא לא להפריע" דלוק** בזמן טיסה: התראה שקופצת יכולה "לגעת" במסך במקום הקוד.

### 7. בדיקה
```
0_check_setup.bat
```
כל השורות צריכות להיות `OK`. השורה של המצלמה מראה איזה מספר (index) הוא OBS Virtual Camera.
את המספר הזה כותבים ב-`config\camera_index.txt` (אצלנו: `2`).

ממשיכים ל-[FLYING.md](FLYING.md).

---

## חלק B: בנייה מהקוד (למי שמשנה את ORB-SLAM3)

הגרסאות שאיתן בנינו ובדקנו:

| רכיב | גרסה | מאיפה |
|---|---|---|
| Visual Studio 2022 Community | Desktop development with C++ | https://visualstudio.microsoft.com |
| CMake | 4.x (בנינו עם 4.3) | https://cmake.org/download |
| OpenCV | **4.13** (כולל dnn), החבילה המוכנה ל-Windows | https://opencv.org/releases → `opencv-4.13.0-windows.exe` |
| Eigen | 3.4.0 | https://eigen.tuxfamily.org |
| GLEW | 2.1.0 (binaries) | https://glew.sourceforge.net |
| Pangolin | master (בנייה מקוד) | https://github.com/stevenlovegrove/Pangolin |
| Boost (serialization) + OpenSSL | דרך vcpkg | https://github.com/microsoft/vcpkg |

### B1. ספריות
1. **vcpkg** (ל-Boost ול-OpenSSL). כל הפקודות בחלק B רצות ב-**"x64 Native Tools Command Prompt for VS 2022"**:
   ```
   git clone https://github.com/microsoft/vcpkg C:\vcpkg
   C:\vcpkg\bootstrap-vcpkg.bat
   C:\vcpkg\vcpkg install boost-serialization openssl --triplet x64-windows
   ```
2. **OpenCV 4.13:** להריץ את `opencv-4.13.0-windows.exe` ולחלץ ל-`C:\opencv`.
   (התיקייה שצריך בהמשך: `C:\opencv\build`)
3. **Eigen 3.4.0:** לחלץ ל-`C:\eigen\eigen-3.4.0`, ואז:
   ```
   cd C:\eigen\eigen-3.4.0
   cmake -B build
   ```
   (רק יוצר קובץ הגדרות ל-CMake, בלי קומפילציה)
4. **GLEW 2.1.0:** לחלץ את ה-binaries ל-`C:\glew\glew-2.1.0`.
5. **Pangolin:**
   ```
   git clone --recursive https://github.com/stevenlovegrove/Pangolin C:\Pangolin
   cd C:\Pangolin
   cmake -B build -G "Visual Studio 17 2022" -A x64 -DBUILD_PANGOLIN_PYTHON=OFF -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF ^
         -DEigen3_DIR=C:\eigen\eigen-3.4.0\build ^
         -DGLEW_INCLUDE_DIR=C:\glew\glew-2.1.0\include -DGLEW_LIBRARY=C:\glew\glew-2.1.0\lib\Release\x64\glew32.lib
   cmake --build build --config Release
   ```
   **חשוב: Release ולא Debug.** ‏DLL שנבנו ב-Debug צריכים את ה-runtime של Visual Studio, ולא ירוצו במחשב בלי Visual Studio.
   (`0_check_setup.bat` מזהה את זה ומדווח FAIL.)

### B2. בניית ORB-SLAM3 והתוכנית שלנו
ב-**"x64 Native Tools Command Prompt for VS 2022"** (מתפריט Start; זה חלון cmd, ולכן `^` ממשיך שורה), בתיקיית הפרויקט:
```
cd C:\Drone_SLAM\ORB_SLAM3
cmake -B build_vs2022 -G "Visual Studio 17 2022" -A x64 ^
      -DCMAKE_TOOLCHAIN_FILE=C:\vcpkg\scripts\buildsystems\vcpkg.cmake ^
      -DOpenCV_DIR=C:\opencv\build ^
      -DEigen3_DIR=C:\eigen\eigen-3.4.0\build ^
      -DPangolin_DIR=C:\Pangolin\build
cmake --build build_vs2022 --config Release --target mono_realtime_localization
```
התוצאה: `ORB_SLAM3\build_vs2022\Release\mono_realtime_localization.exe`.
אין בקוד שום נתיב קבוע. כל הנתיבים של הספריות נכנסים רק בפקודת ה-cmake שלמעלה.

### B3. להעתיק את ה-DLL ליד ה-exe
```
powershell -ExecutionPolicy Bypass -File ..\tools\copy_dlls.ps1 -OpenCV C:\opencv\build -Pangolin C:\Pangolin\build -Glew C:\glew\glew-2.1.0 -Vcpkg C:\vcpkg
```
ואז ממשיכים מחלק A, שלב 2 (Visual C++, ‏Python, ‏scrcpy, ‏OBS, טלפון, בדיקה).

### בעיות נפוצות
| הודעה | פתרון |
|---|---|
| `...dll was not found` כשמריצים את ה-exe | להעתיק את ה-DLL ששמו מופיע להודעה לתיקיית Release (B3) |
| `Could not find a package configuration file provided by "Pangolin"` | לבדוק את `-DPangolin_DIR` (התיקייה שבה נמצא `PangolinConfig.cmake`) |
| `OpenCV > 4.4 not found` | `-DOpenCV_DIR` צריך להצביע על `...\opencv\build` |
| `Cannot open camera index 2` | המספר הנכון של OBS Virtual Camera מופיע ב-`0_check_setup.bat`. לכתוב אותו ב-`config\camera_index.txt` |
| `No ADB device` | כבל, USB debugging, ואישור "Allow USB debugging" בטלפון |
