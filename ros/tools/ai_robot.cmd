@echo off
rem Talk to the robot with Claude Code (AI control, omni_mcp: ros/tools/omni_mcp/README.md). Double-click it, or
rem Launcher.cmd > AI control. Usage:
rem   ai_robot.cmd            the robot (the Pi, 192.168.1.90)
rem   ai_robot.cmd sim        the sim on this PC (127.0.0.1)
rem   ai_robot.cmd 10.0.0.5   another address
rem What it does: 1) checks the robot answers (server.py --check through the robot's rosbridge, port 9090: its status);
rem 2) opens Claude Code in the repo with the omni MCP server pointed at that robot, so the session has the robot's
rem tools (robot_status, robot_goto, robot_look ...). The robot's step must be running (Robot > System on its console).
rem The server runs only while that Claude Code window is open; close the window to stop it (the AI's lease ends and the
rem robot stops what the AI started). Needs the omni-mcp venv (README "Setup") and Claude Code on this PC.
setlocal
cd /d "%~dp0\..\.."
set "HOST=%~1"
if "%HOST%"=="" set "HOST=192.168.1.90"
if /i "%HOST%"=="pi" set "HOST=192.168.1.90"
if /i "%HOST%"=="sim" set "HOST=127.0.0.1"
set "PY=%USERPROFILE%\.venvs\omni-mcp\Scripts\python.exe"
if not exist "%PY%" (
  echo The omni-mcp venv is missing: %PY%
  echo Make it once ^(ros\tools\omni_mcp\README.md, Setup^):
  echo   %USERPROFILE%\.venvs\omni-robot-sim\Scripts\python.exe -m venv %USERPROFILE%\.venvs\omni-mcp
  echo   %USERPROFILE%\.venvs\omni-mcp\Scripts\python.exe -m pip install -r ros\tools\omni_mcp\requirements.txt
  pause
  exit /b 1
)
title Omni AI control: %HOST%
echo == 1/2  Checking the robot at %HOST% (rosbridge 9090) ...
set "OMNI_HOST=%HOST%"
set "OMNI_ROSBRIDGE_PORT=9090"
set "OMNI_VIDEO_PORT=8081"
set "OMNI_SNAP_PORT=8086"
"%PY%" ros\tools\omni_mcp\server.py --check
if errorlevel 1 (
  echo.
  echo The robot didn't answer at %HOST%. Check: is its step running ^(http://%HOST%:8080, Robot ^> System ^> Start^)?
  echo Can this PC reach it ^(ping %HOST%^)? For the sim, is it running ^(Launcher.cmd ^> Start^)?
  pause
  exit /b 1
)
rem the MCP config for this robot (the repo's .mcp.json is the Pi's; another host gets its own file)
set "CFG=%TEMP%\omni_mcp_%HOST%.json"
set "PYJ=%PY:\=/%"
> "%CFG%" echo {"mcpServers": {"omni": {"command": "%PYJ%", "args": ["ros/tools/omni_mcp/server.py"],
>> "%CFG%" echo  "env": {"OMNI_HOST": "%HOST%", "OMNI_ROSBRIDGE_PORT": "9090", "OMNI_VIDEO_PORT": "8081", "OMNI_SNAP_PORT": "8086"}}}}
set "CLAUDE=claude"
where claude >nul 2>nul
if errorlevel 1 (
  for /d %%D in ("%USERPROFILE%\.vscode\extensions\anthropic.claude-code-*-win32-x64") do (
    if exist "%%D\resources\native-binary\claude.exe" set "CLAUDE=%%D\resources\native-binary\claude.exe"
  )
)
echo.
echo == 2/2  Opening Claude Code with the robot's tools (omni, %HOST%). Try: "what is the robot doing?", "look around",
echo         "go to the kitchen". A person always wins: STOP on the console, the RC, or "stop" here.
echo.
"%CLAUDE%" -n "Omni AI control (%HOST%)" --mcp-config "%CFG%" --strict-mcp-config ^
  "You control the omni robot through the omni MCP tools (ros/tools/omni_mcp/README.md). Start with robot_status and robot_capabilities, tell me in two lines what the robot is doing and what it can do now, then wait for my request."
endlocal
