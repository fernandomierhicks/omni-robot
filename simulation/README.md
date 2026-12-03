# Simulation

**The simulator is [`v11 sil`](v11%20sil/README.md)**: the robot's own code in the loop. The Teensy firmware's C++ core ticks every 1 ms (software in the loop, behind raw CAN frames and sensor values) and the robot computer's code runs on it (the arm, the full ROS stack, the parked catch code). The arm robot `robot_export.ARM` / `ARM_D435` is the design baseline, the home (`world:=home`) the testing world; it is the sim `ros/omni.sh` and the Launcher run (design.md 5).

The earlier simulators (v1–v10: the catch robot's physics, the compact and swerve explorations, home floors, sensors, the first ROS bridge) are superseded and kept in [`../archive/`](../archive/README.md) as `archive/sim v1 hello world` … `archive/sim v10 ros bridge`, to trace decisions and reproduce old results.

The design baseline (with sim-predicted performance and the chosen parts) is [../design.md](../design.md); the CAD is listed in [../cad](../cad/README.md).

## Python environment

The only Python on this PC is PlatformIO's bundled interpreter, so the sim has its own venv outside Dropbox (so it doesn't sync):

```powershell
& "$env:USERPROFILE\.platformio\python3\python.exe" -m venv "$env:USERPROFILE\.venvs\omni-robot-sim"
& "$env:USERPROFILE\.venvs\omni-robot-sim\Scripts\python.exe" -m pip install -r requirements.txt build123d
```

The setup is already done on this PC (MuJoCo 3.16, build123d 0.13). In VS Code, select `~\.venvs\omni-robot-sim\Scripts\python.exe` as the interpreter.
