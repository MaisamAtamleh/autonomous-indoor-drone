@echo off
REM ==== 5_mission2.bat : MISSION 2 - corridor, living room, scan, search (window 3 of 3) ====
REM Windows 1 and 2 must already run. Options can be added, e.g.  5_mission2.bat --dry-run
cd /d "%~dp0python"
python mission2_route_search.py %*
echo.
pause
