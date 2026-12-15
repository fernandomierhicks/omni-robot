@echo off
rem The arm bench: the console's Arm page drives the bench SO-101 through the robot's own arm stack.
rem   window 1: tcp_bridge.py  (the Waveshare adapter (COM10), else the ESP8266 bridge -> tcp:127.0.0.1:5770)
rem   window 2: ros/omni.sh arm-bench in WSL (its console on http://localhost:8090, ROS domain 42)
rem Close both windows (Ctrl+C) to stop. The servos hold their last goal; relax them from the Arm page first.
cd /d "%~dp0"
if not exist so101_calibration.json (
  echo No so101_calibration.json here: run run_gui.cmd, Setup/Cal ^(Tab^), zero, record limits, Save JSON first.
  pause
  exit /b 1
)
start "arm bench: servo relay" "C:\Users\ferna\.venvs\omni-robot-sim\Scripts\python.exe" tcp_bridge.py
start "arm bench: robot stack" C:\Windows\System32\wsl.exe -d Ubuntu-24.04 -- bash "/mnt/c/Dropbox/Personal Projects/Robotics/omni-robot/ros/omni.sh" arm-bench
echo Waiting for the console ...
timeout /t 25 /nobreak >nul
start "" http://localhost:8090/#arm
