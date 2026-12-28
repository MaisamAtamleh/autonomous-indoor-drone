@echo off
REM ==== 3_start_door_watch.bat : YOLO door/object watcher (window 2 of 3) ====
REM Start it AFTER 2_start_slam.bat shows the camera picture. Keep it running during the mission.
REM The first run downloads the YOLOE model (internet needed once).
cd /d "%~dp0python"
python door_watch.py
echo.
pause
