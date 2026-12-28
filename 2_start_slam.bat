@echo off
REM ==== 2_start_slam.bat : starts the SLAM program (window 1 of 3) ====
REM Before: OBS is showing the phone and "Start Virtual Camera" is ON.
REM Optional: 2_start_slam.bat 1   -> use camera index 1 (default: config\camera_index.txt)
setlocal
set "ROOT=%~dp0"
set "SLAM=%ROOT%ORB_SLAM3"
set "REL=%SLAM%\build_vs2022\Release"
set "VOC=%SLAM%\Vocabulary\ORBvoc.txt"
set "CAM=2"
if exist "%ROOT%config\camera_index.txt" set /p CAM=<"%ROOT%config\camera_index.txt"
if not "%~1"=="" set "CAM=%~1"

REM the project's default settings: clear any switch left in this window from tests
for %%V in (ORB_LC_JUNCTION ORB_LC_LOOSE ORB_LC_MORE ORB_LINE_CORNERS ORB_LINE_MAP ORB_LINE_POINTS ORB_LINE_VIRTUAL ORB_LP_ENDS ORB_LSD_SCALE ORB_WEAK_TEXTURE ORB_WEAK_THS SLAM_ENHANCE SLAM_SHOW_TRACKED) do set "%%V="

if not exist "%REL%\mono_realtime_localization.exe" (
  echo *** %REL%\mono_realtime_localization.exe is missing.
  echo     Download the ready-to-run zip or build it - see INSTALL.md
  goto :end
)
if not exist "%VOC%" (
  echo Unpacking the ORB vocabulary (first time only, ~1 minute^)...
  tar -xzf "%SLAM%\Vocabulary\ORBvoc.txt.tar.gz" -C "%SLAM%\Vocabulary"
)
for %%F in (neo_calibrated.yaml ui_mask.png video_roi.txt) do (
  if not exist "%REL%\%%F" copy "%ROOT%config\release_files\%%F" "%REL%\" >nul
)

REM start INSIDE Release: ui_mask.png / video_roi.txt are read there and all logs are written there
cd /d "%REL%"
echo Starting SLAM   camera index %CAM%   in %CD%
mono_realtime_localization.exe "%VOC%" "%REL%\neo_calibrated.yaml" %CAM%

:end
echo.
pause
