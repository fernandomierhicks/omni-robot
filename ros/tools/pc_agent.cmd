@echo off
rem The main PC's agent for the real robot (Dec 5): host_agent role pc in WSL (ros/tools/pc_agent.sh), on the robot's
rem ROS domain 0 with the Pi as its static peer (rpi.md: WSL's multicast never reaches the Pi). It shows the PC in the
rem console's status band and runs SLAM on the PC when the page asks (SLAM > Run on: Main PC).
rem
rem   pc_agent.cmd             start it (one copy: does nothing if it already runs); close its window to stop it,
rem                            the robot falls back to its own SLAM within 1.5 s
rem   pc_agent.cmd --register  make the page's "Start on main PC" button (link omni-pc:start) run this file
rem                            (HKCU, no admin; the browser asks once before opening it)
rem
rem Needs ~/omni_ws built in WSL (ros/omni.sh build). OMNI_PI (default omni-cam) names the robot computer.
setlocal
set "REPO=%~dp0..\.."
for %%I in ("%REPO%") do set "REPO=%%~fI"
if "%OMNI_PI%"=="" set "OMNI_PI=omni-cam"
set "WSL=%SystemRoot%\System32\wsl.exe"

if /i "%~1"=="--register" (
  "%SystemRoot%\System32\reg.exe" add "HKCU\Software\Classes\omni-pc" /ve /d "URL:Omni main PC agent" /f >nul
  "%SystemRoot%\System32\reg.exe" add "HKCU\Software\Classes\omni-pc" /v "URL Protocol" /d "" /f >nul
  "%SystemRoot%\System32\reg.exe" add "HKCU\Software\Classes\omni-pc\shell\open\command" /ve /d "\"%~f0\" \"%%1\"" /f >nul
  echo registered omni-pc: -^> %~f0
  goto :eof
)

rem one copy: an agent already running in WSL answers for this PC
"%WSL%" -d Ubuntu-24.04 -- pgrep -f "host_agent.*role:=pc" >nul 2>nul
if not errorlevel 1 (
  echo the main PC's agent already runs
  "%SystemRoot%\System32\timeout.exe" /t 2 >nul
  goto :eof
)
rem Dec 15: offloading needs the PC on 5 GHz Wi-Fi (rpi.md); Windows falls back to 2.4 GHz Minnexico by itself
"%SystemRoot%\System32\netsh.exe" wlan show interfaces | "%SystemRoot%\System32\findstr.exe" /R /C:"Band *: 2\.4" >nul
if not errorlevel 1 (
  echo WARNING: this PC is on 2.4 GHz Wi-Fi: offloading to it needs Minnexico_5ghz ^(rpi.md^)
  echo          netsh wlan connect name=Minnexico_5ghz
  "%SystemRoot%\System32\timeout.exe" /t 5 >nul
)
start "Omni PC agent (close to stop)" /min "%WSL%" -d Ubuntu-24.04 --cd "%REPO%" -- env ROS_DOMAIN_ID=0 ^
  ROS_STATIC_PEERS=%OMNI_PI%.local OMNI_ROBOT_SSH=%OMNI_PI% bash ros/tools/pc_agent.sh
endlocal
