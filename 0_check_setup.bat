@echo off
REM ==== 0_check_setup.bat : checks that this computer has everything (run it first) ====
cd /d "%~dp0"
python tools\check_setup.py
echo.
pause
