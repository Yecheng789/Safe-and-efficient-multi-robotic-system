# Safe and Efficient Multi-Robotic System

![Simulator](https://img.shields.io/badge/Simulator-Gazebo%20Harmonic-orange)
![Python](https://img.shields.io/badge/Language-Python%203.12-blue)
![Status](https://img.shields.io/badge/Status-Experimental-yellow)

This repository contains the final project from the Dependable Autonomous Systems course at KTH Royal Institute of Technology. A warehouse management system (WMS) coordinates five robots as they unload a single conveyor and store cartons on four racks. The experiment tests how a fleet can share narrow aisles, keep track of its cargo and finish its deliveries when a robot runs low on charge or an aisle becomes blocked.

[Watch the demo on YouTube](https://youtu.be/SU3ZyAhdhKU) · [View the recording (MP4)](artifacts/warehouse-demo.mp4) · [Read the experiment report (PDF)](artifacts/task2-report.pdf)

## Overview

**Dispatch and storage.** Five cartons enter through the west wall on one conveyor. The belt presents the next carton only after a robot has moved the previous one onto its deck. The WMS reserves one bay per carton, balancing inventory across the four racks before minimizing the travel distance to the chosen bays. Each rack also blocks the floor grid. A robot parks in the adjacent aisle and places the carton on its shelf using its onboard pincer.

**Routing and traffic safety.** A discrete Imperialist Competitive Algorithm (ICA) searches joint routes using travel distance, shared cells and timing conflicts. The WMS reserves moves one time slot at a time. A monitor reads Gazebo poses to check separation between bases and clearance from obstacles. When a pallet blocks R2's aisle, R2 makes a local detour and the WMS replans from the measured positions of all five robots.

**Energy and handoff.** An empty robot with insufficient charge follows the shortest traversable route to a free corner charger. A loaded robot holds position while an idle robot takes its carton and inherits the shelf reservation. In the recorded run, R5 takes carton A from R1 and delivers it to S3-1 while R1 goes to charge.

## Requirements

| Component | Tested configuration |
| --- | --- |
| Operating system | Ubuntu 24.04 LTS (amd64) |
| Simulator | Gazebo Harmonic (Sim 8.12.0), Python system loader and OGRE2 renderer |
| Runtime | System Python 3.12 with Gazebo bindings, NumPy, OpenCV and Pillow |
| Recording | EGL-capable rendering driver, FFmpeg with `libx264`, DejaVu Sans and Sans Mono |
| Local communication | Gazebo Transport uses the loopback interface (`127.0.0.1`) for camera frames |

The demo runs headless. Use `/usr/bin/python3` so the simulator and the recording script load compatible Gazebo bindings.

## Installation

On Ubuntu 24.04, add the Gazebo package repository. [Gazebo Harmonic installation guide](https://gazebosim.org/docs/harmonic/install_ubuntu/)

```bash
sudo apt-get update
sudo apt-get install -y ca-certificates curl git
sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
  -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable noble main" \
  | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt-get update
sudo apt-get install -y gz-harmonic libgz-sim8-plugins libgz-rendering8-ogre2 \
  python3-gz-sim8 python3-gz-math7 python3-gz-msgs10 python3-gz-transport13 \
  python3-numpy python3-opencv python3-pil ffmpeg fonts-dejavu-core fonts-dejavu-mono
```

Clone the project and run the remaining commands from its root directory.

```bash
git clone https://github.com/Yecheng789/Safe-and-efficient-multi-robotic-system.git
cd Safe-and-efficient-multi-robotic-system
```

## Reproduce the experiment

```bash
/usr/bin/python3 run_demo.py --output runs/demo
```

This command generates the world, runs the five-robot mission, verifies its event trace and encodes the camera frames with synchronized telemetry. Reusing an output directory replaces the four files listed below. The bundled reference run is in `artifacts/`.

| File in `runs/demo/` | Contents |
| --- | --- |
| `warehouse-demo.mp4` | 3D camera recording with fleet telemetry, H.264 at 1600 × 900 and 20 fps |
| `warehouse.sdf` | Generated Gazebo world with the five robots, conveyor, racks and chargers |
| `trace.jsonl` | Timestamped reservations, measured poses, gripper events, custody transfers and charging events |
| `result.json` | Final shelf inventory, carton poses, battery ledger and minimum robot separation |

Replay the checks and print the final inventory. To check the bundled run, change `runs/demo` to `artifacts` in the command.

```bash
/usr/bin/python3 -c "from warehouse.verify import verify; print(verify('runs/demo')['shelf_inventory'])"
```

The supplied scenario produces this inventory.

```text
{'S3-1': 'A', 'S4-1': 'B', 'S1-2': 'C', 'S1-1': 'D', 'S2-1': 'E'}
```

## Recorded run

| Video time | What to watch |
| --- | --- |
| 00:02–00:07 | Empty R5 visits the southwest charger before accepting work. |
| 00:09–00:15 | R1 closes its pincer around carton A and places it on its deck. The belt can now feed B. |
| 00:17–00:26 | R1 has 6 charge units and needs 10. It stops while R5 reaches across and takes A. |
| 00:41–00:47 | R5 lowers A onto bay S3-1, opens the fingers and retracts the arm. |
| 00:50–00:52 | R2 encounters a pallet in the aisle. The WMS replans after its sidestep. |
| 01:56–02:03 | R1 stores E on S2, completing the mission. |

The reference run completed five pickups, one handoff, five shelf placements and two charging cycles in 123.375 simulated seconds. The fleet moved 72 grid cells. Its minimum measured base-center separation was 1.18 m across 4,934 samples. [Run summary](artifacts/result.json) · [Event trace](artifacts/trace.jsonl)

## Experiment configuration

| Setting | Default | Source |
| --- | --- | --- |
| Floor and storage | 11 × 7 grid, 1.18 m pitch, four racks with two upper bays each | [Planner](warehouse/planner.py) |
| Energy | One unit per grid move, one unit of reserve, capacity of 48 units | [Planner](warehouse/planner.py) |
| Gripper and carton | Two opposed fingers, 0.34 m carton width | [Equipment geometry](warehouse/equipment.py) |
| Disturbances | A loaded robot loses charge while carrying A. A pallet blocks the route of B. | [Mission controller](warehouse/mission.py) |

The [Gazebo controller](warehouse/warehouse_system.py) checks measured finger and carton poses during each transfer. The [trace verifier](warehouse/verify.py) independently checks the FIFO order, bay reservations, handoff, charging and final shelf positions.
