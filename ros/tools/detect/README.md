# Object detection: the PC side (design.md 4.16, proposal)

The robot names what a camera sees with a pretrained detector (YOLO, no training: the classes the models ship with),
places each thing with the D435's depth (or on the floor under it), and tracks it with an id. Missions, the console's
**Sensors › Objects** page and the AI use the things: "follow that person", "go to the left of that table", "pick up
that shoe".

| Where | What |
| --- | --- |
| `ros/src/omni_perception/omni_perception/objects.py` | The ROS-free core: ONNX detectors (Ultralytics "yolov8" and Megvii "yolox" outputs), merging, label filters, placing, `ObjectTracker` |
| `.../objects_node.py` | One node per camera, `objects_<camera>`: `/objects/<camera>` (things + status), `/view/compressed` and `/view/overlay` while the page watches |
| `.../detect_link.py` | The node's end of the PC link (TCP; the PC dials in) |
| `ros/tools/detect/detect_server.py` | This folder: the PC's GPU end (DirectML) |
| `ros/tools/detect/export_models.py` | Ultralytics `.pt` → ONNX with the class names inside |
| `ros/src/omni_console/omni_console/console_objects.py` | The console's verbs: `objects_set` (live settings), `object_act` (goto, look, follow, pick) |
| `ros/src/omni_console/web/js/tabs/objects.js` | The Objects page: live boxes, right-click actions, settings, timing |
| `ros/tools/omni_mcp` `robot_objects`, `robot_object_act` | The AI's tools (the same verb) |

## Models

Default: **`yolov8s-oiv7` + `yolo11s`**, merged (`objects_node` `models`). Open Images V7 has 600 classes (Footwear,
Boot, Toy, Teddy bear, Ball, Table, Coffee table, Chair, Couch, Bed, Person, Man, Woman, ...); COCO's 80 are fewer but
more accurate on what they cover (person, chair, couch, bed, dining table, tv). COCO has no shoe. Overlapping boxes from
either model are one thing (class-agnostic NMS): the best label wins and the others are kept as `alts`, so "Man" has
"Person" among its names. The node ignores body parts and clothes by default (`ignore`), which Open Images boxes on
every person.

Ultralytics' models are AGPL-3.0: fine for this robot, which isn't distributed (Fernando, Dec 14). The robot runs only
the ONNX files (onnxruntime), with no torch or Ultralytics.

## The omni-detect venv (Windows)

```powershell
python -m venv C:\Users\ferna\.venvs\omni-detect
C:\Users\ferna\.venvs\omni-detect\Scripts\python.exe -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
C:\Users\ferna\.venvs\omni-detect\Scripts\python.exe -m pip install -r ros\tools\detect\requirements.txt
C:\Users\ferna\.venvs\omni-detect\Scripts\python.exe -m pip uninstall -y onnxruntime onnxruntime-directml
C:\Users\ferna\.venvs\omni-detect\Scripts\python.exe -m pip install onnxruntime-directml
```

The last two lines matter. Ultralytics installs the CPU onnxruntime, which shares onnxruntime-directml's package
folder and hides DirectML. Check that `onnxruntime.get_available_providers()` lists `DmlExecutionProvider`.

## Export the models

```powershell
C:\Users\ferna\.venvs\omni-detect\Scripts\python.exe ros\tools\detect\export_models.py --wsl
```

This writes `%USERPROFILE%\.omni_robot\models\<name>.onnx` and a `.json` beside it (source, classes, sha256). `--wsl`
copies them into WSL's `~/.omni_robot/models`, where the sim's nodes look. WSL has no DNS: download on Windows. For the
robot computer, copy the same files to its `~/.omni_robot/models`.

## Where detection runs

`backend` is a live parameter, and the page's **Runs on** switch:

| Value | Where it runs |
| --- | --- |
| `auto` (default) | The PC's GPU while its server is connected, else the robot's CPU |
| `pc` | Only the PC; while it's away, nothing is found |
| `robot` | onnxruntime on the robot's CPU |

The node listens on a port: `OMNI_DETECT_PORT` (default 9886), plus 0 for d435, 1 for front, 2 for usb and 3 for vio.
The PC's `detect_server.py` dials in, so Windows needs no firewall rule. In the sim, the node starts the server on
Windows itself through WSL's interop. `ros/omni.sh` exports `OMNI_WIN_DETECT_PY` and `OMNI_WIN_DETECT`, and the server
logs to `/tmp/detect_server_<port>.log`. On the robot, start it on the PC:

```powershell
C:\Users\ferna\.venvs\omni-detect\Scripts\python.exe ros\tools\detect\detect_server.py --robot <robot-ip> --port 9886
```

The protocol sends one frame at a time: a JSON line, then the JPEG. The server answers with each model's boxes and its
time. A model's first frame on a connection may take up to `load_timeout` (20 s), while the server loads it and builds
its GPU kernels; the hello's `loaded` lists the models it already has. Any other answer slower than `pc_timeout`
(0.5 s) drops the link, and the node detects on its own CPU until the server dials again.

## Launch

The arm step runs it by default: `detect:=auto` (the D435, plus the forward camera when `front_cam` is on; nothing on
the Pi profile). Other options:

- `detect:=none`
- `detect:=d435,front`
- `detect_backend:=auto|pc|robot`
- `detect_rate:=5`

The D435's colour stream in the sim follows the rate. The console's step options and both Launchers carry `detect`.

## Measured (sim, Dec 14)

All on the main PC (RTX 4070 Ti SUPER, DirectML). Times include decode, at 960 × 540:

| Model | GPU alone | CPU (4 threads) |
| --- | --- | --- |
| yolo11s | 8.1 ms | ~50 ms |
| yolov8s-oiv7 | 16.9 ms | ~70 ms |
| yolov8m-oiv7 | 19.6 ms | ~160 ms |

**In the arm step, with the sim on the same PC:**
- 4.1 Hz (rate 5; the sim at 0.84× real time).
- 88 ms per frame at p50, all on the PC: 49 ms for yolov8s-oiv7 and 42 ms for yolo11s. The GPU shares the PC with
  the sim.

**`simulation/v11 sil/studies/objects_detect.py --quick`:**
- yolo11s named the sim's person in 8 of 20 forward-camera frames.
- The ball was seen as "Ball" / "sports ball".
- Cubes, bricks and crayons went unnamed.

**Forward camera (`front_cam:=imx662`, home):**
- 1.3–1.7 Hz with both nodes on the PC, about 110 ms a frame.
- The sim's person was boxed from the head to the hips, so the floor point can't place them. The lidar's returns between the box's sides place them instead (`how: scan`, at 1.3–2.2 m).
- `robot_object_act follow` followed the walking person for 60 s.
- The vote called the primitive person "traffic light" more often than "Person", so the test added `traffic light` to the node's live `ignore`.

The sim tests the plumbing and people, not accuracy: real-camera accuracy is open (design.md 7).
