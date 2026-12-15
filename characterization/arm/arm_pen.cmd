@echo off
rem The arm pen (Dec 6): the bench SO-101 on its riser with the D435, picking from a surface at the robot's floor.
rem   window 1: tcp_bridge.py  (the Waveshare adapter (COM10), else the ESP8266 bridge -> tcp:127.0.0.1:5770)
rem   window 2: d435_bridge.py (the D435 on this PC, colour registered -> tcp:127.0.0.1:5772)
rem   window 3: ros/omni.sh arm-bench --pen in WSL (its console on http://localhost:8090, ROS domain 42; fixed base)
rem Check the mount first: d435_bridge.py --probe (README: The arm pen). Close the windows (Ctrl+C) to stop.
cd /d "%~dp0"
if not exist so101_calibration.json (
  echo No so101_calibration.json here: calibrate first ^(bench_calibrate.py --zero, README^).
  pause
  exit /b 1
)
rem the floor: the D435 measures the surface and the robot's config is lowered onto it (robot_arm_pen.json)
echo Measuring the surface (keep the arm stowed, nothing but the pen's things under the camera) ...
"C:\Users\ferna\.venvs\rs-test\Scripts\python.exe" d435_bridge.py --probe --pen-config
if errorlevel 1 (
  echo The D435 measured no surface: check it is plugged in ^(USB 3^) and sees the pen.
  pause
  exit /b 1
)
start "arm pen: servo relay" "C:\Users\ferna\.venvs\omni-robot-sim\Scripts\python.exe" tcp_bridge.py
rem the rs-test venv: pyrealsense2 2.55.1 (2.59.1 hangs at the D435's first command on this PC, Dec 6)
start "arm pen: D435 bridge" "C:\Users\ferna\.venvs\rs-test\Scripts\python.exe" d435_bridge.py
start "arm pen: robot stack" C:\Windows\System32\wsl.exe -d Ubuntu-24.04 -- bash "/mnt/c/Dropbox/Personal Projects/Robotics/omni-robot/ros/omni.sh" arm-bench --pen
echo Waiting for the console ...
timeout /t 25 /nobreak >nul
start "" http://localhost:8090/#arm
