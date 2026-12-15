@echo off
rem The touch target (Dec 8; README "the calibration scheme", cal_target/): the D435 tied to the arm on the printed
rem target. Needs the arm pen running (arm_pen.cmd). Each round, pen.py target place:
rem   the arm goes high and looks; hold the arm, Enter (torque off); seat the fixed fingertip in each post's cone, fingers
rem   about straight down, hold still, Enter (s skips a post); Enter again (torque on, it goes high and looks again).
rem Lay the target with its CAMERA edge toward the arm, its middle at x 0.34-0.36 m, turned differently each round.
rem 3-4 rounds, then S: target_cal.py; a pass (under 2 mm rms) writes the camera into robot_arm_pen.json /
rem robot_arm_cal.json and restarts the arm stack.
cd /d "%~dp0"
set PEN=C:\Windows\System32\wsl.exe -d Ubuntu-24.04 -- bash "/mnt/c/Dropbox/Personal Projects/Robotics/omni-robot/ros/omni.sh" arm-pen target
choice /c NC /m "N: a new session, C: continue the latest"
if errorlevel 2 goto place
%PEN% new
:place
%PEN% place
:ask
choice /c PSQ /m "P: another place (move and turn the target first), S: solve and apply, Q: quit"
if errorlevel 3 goto :eof
if errorlevel 2 goto solve
goto place
:solve
%PEN% solve --apply
pause
