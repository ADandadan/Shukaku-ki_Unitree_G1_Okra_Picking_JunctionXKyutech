# Okra detection and picking with the Unitree G1

This project detects okra with the G1 head camera, estimates each pod's 3D position, and provides tools to reach, grasp, and pull it. Vision and planning run on a Windows laptop in WSL 2; the robot streams camera data and receives motion commands only when a movement script is explicitly run in live mode.

> **Want to run the demo?** Start with the [demo runbook](DEMO.md). It covers preflight, finding a target, optional walking, picking, and recovery.

## How it works

```text
G1 head camera ── colour / depth over ZMQ ──► laptop (WSL 2)
                                                ├─ YOLO11n-seg → okra masks
                                                ├─ RealSense depth or size estimate → distance
                                                └─ camera-frame 3D position
G1 DDS state ────────────────────────────────► read-only checks and motion planning
```

The head camera is an Intel RealSense D435i. Its aligned depth image is used to estimate distance from the median depth inside each okra mask. Coordinates are in the camera frame, in metres: **x** right, **y** down, **z** forward. If depth is unavailable, detection can estimate distance from an assumed okra length (~10 cm, with about ±30% uncertainty).

## Get started

The supported development setup is Windows with WSL 2 (Ubuntu). The laptop and robot communicate over the robot LAN; the setup script configures the laptop's static address and mirrored WSL networking.

### 1. Configure the laptop network (once)

Connect the robot LAN cable, then run this in **Administrator PowerShell** from the repository folder:

```powershell
powershell -ExecutionPolicy Bypass -File windows_network_setup.ps1
```

If prompted to choose an adapter, pass its name, for example `-Adapter "Ethernet 2"`. The script configures the laptop as `192.168.123.222`; the robot's motion and development PCs are `192.168.123.161` and `192.168.123.164`.

### 2. Install the WSL environment (once)

In Ubuntu/WSL, change to the repository directory and run:

```bash
cd "/mnt/c/Users/aqilq/Documents/okra-g1"
bash setup_wsl.sh
```

The script creates `~/okra-venv`, installs the Python dependencies and Unitree SDK, and downloads the model. **Use Python 3.12 or earlier**: the pinned CycloneDDS dependency is not compatible with newer Python versions. Setup uses CPU PyTorch by default; on a supported NVIDIA GPU, use `OKRA_GPU=1 bash setup_wsl.sh` for the CUDA build. Open a new WSL terminal when setup finishes; the script adds an `okra` shortcut for activating the environment and entering the project directory.

Nothing is installed or written on the robot.

### 3. Check connectivity (read-only)

```bash
okra
ping -c 2 192.168.123.164
python preflight.py
```

`preflight.py` checks the network, robot state, grippers, camera, and laptop GPU, then prints any required fixes. It does not send motion commands or change robot settings. For a fuller link report, run:

```bash
bash robot_inventory.sh
python probe_robot.py
```

The inventory and probe write reports on the **laptop** (`robot_inventory.txt`, `probe_report.json`, and probe images).

## Try detection

Start with an image or video file; this does not need a connection to the robot:

```bash
python detect_okra.py --source some_okra_photo.jpg
python detect_okra.py --source webcam:0
```

For small or distant pods, tiled inference can help:

```bash
python detect_okra.py --source some_okra_photo.jpg --tile 400 --tile-imgsz 1280
```

For head-camera colour only, start the robot's installed teleimager server with mentor approval, then run:

```bash
python detect_okra.py --source robot
```

Teleimager sends colour JPEGs, not depth, so this mode uses the size-based distance estimate. For live depth, use the project's read-only depth server in one terminal and the detector in another:

```bash
bash run_depth_server.sh
python detect_okra.py --source robot-depth
```

The depth server streams RealSense colour and aligned depth on ZMQ port `55570`. It runs from memory on the robot using its existing `teleimager` environment; it writes no files and sends no robot commands. **Only one program can use the RealSense at a time.** If the camera is busy, another service (often Unitree's `videohub_pc4`) may own it. Ask a mentor before stopping any robot service.

Other supported depth sources include a locally connected RealSense and recordings:

```bash
python detect_okra.py --source realsense
python detect_okra.py --source recording.bag
```

The D435i's useful minimum range is about 0.2 m; detections closer than this may use the size estimate instead. For machine-readable output, add `--json`; use `--no-show --save out/` for headless runs. Green stakes and poles can be mistaken for okra, and the model may miss small or end-on pods, so inspect candidates before acting on them.

## Robot movement tools

Movement tools are **dry-run by default**. They publish no motion commands unless run with `--live`; before moving, they also require an explicit typed confirmation (`move` or `walk`).

| Script | Purpose |
|---|---|
| `arm_test.py` | Small, bounded arm movement and return; first arm-control check |
| `gripper_test.py` | Small gripper close/open test; specify `--side left` or `right` |
| `reach_test.py` | Plan or execute a hover reach, grasp, lift, and optional pull |
| `pick.py` | Re-measures detections, selects an arm and finger angle, then calls `reach_test.py` |
| `walk_test.py` | Short forward/back, turn, or side-step patterns |

Before any live test, follow the G1 safety guide and the [demo runbook](DEMO.md). For debug or low-level movement tests, suspend the robot in the frame with its feet off the floor. Keep the area clear, have the remote in hand, use the approved support/gantry setup, and ensure **only one command source** is active. The emergency stop is **L2 + B held for 5 seconds**; the joints go limp, so the support must hold the robot. Do not run live commands unless the setup and motion have been approved. Motion logs are saved on the laptop under `logs/`.

For arm or walking control, the robot must be in motion-control mode: remote **L2 + Up**, then **R1 + Y**. Do not use Development Mode (**L2 + R2**) for these tests. Before attempting movement, a dry run of `arm_test.py` should show a walk-capable FSM (`500`, `501`, `801`, or `802`) and a subscriber to `rt/arm_sdk`. `preflight.py` checks these conditions.

## Repository guide

| File | Purpose |
|---|---|
| `DEMO.md` | Step-by-step live demo runbook and recovery guidance |
| `windows_network_setup.ps1` | One-time Windows static-IP and WSL networking setup |
| `setup_wsl.sh` | Creates the laptop Python environment and downloads the model |
| `preflight.py` | Read-only session readiness check |
| `robot_inventory.sh`, `probe_robot.py` | Read-only robot and connection diagnostics |
| `run_depth_server.sh`, `robot_depth_server.py` | Read-only RealSense colour + depth streaming |
| `detect_okra.py`, `okra_vision.py` | Detector CLI and vision/depth library |
| `g1_kinematics.py` | Arm forward/inverse kinematics and camera-to-torso transform from the robot URDF |
| `arm_test.py`, `gripper_test.py`, `reach_test.py`, `pick.py`, `walk_test.py` | Dry-run-by-default motion and picking tools |
| `ARM_STATUS.md`, `DEPTH_STATUS.md` | Current arm-control and camera-depth status |

Model: [Kota0612/okra11n-seg-v5](https://huggingface.co/Kota0612/okra11n-seg-v5) (YOLO11n-seg, one okra class; AGPL-3.0).
