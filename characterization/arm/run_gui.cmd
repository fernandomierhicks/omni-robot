@echo off
cd /d "%~dp0"
"C:\Users\ferna\.venvs\omni-robot-sim\Scripts\python.exe" servo_gui.py --port COM14
if errorlevel 1 pause
