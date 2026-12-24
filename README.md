<div align="center">

# 🏒 Air Hockey Robot

**An ABB IRB 1200 industrial arm that plays air hockey against a human.**

One overhead camera, a Kalman filter, bounce prediction and a 250 Hz link to the robot.

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros)
![C++17](https://img.shields.io/badge/C++-17-00599C?logo=cplusplus)
![OpenCV](https://img.shields.io/badge/OpenCV-AprilTag-5C3EE8?logo=opencv)
![Gazebo](https://img.shields.io/badge/Simulation-Gazebo-F58113)
![ABB EGM](https://img.shields.io/badge/ABB-IRB_1200_·_EGM-FF000F)
![License](https://img.shields.io/badge/License-All_rights_reserved-lightgrey)

<img src="docs/media/demo.gif" alt="The robot returning shots from a human player" width="720">

</div>

## See it play

| Rally, side view | Full session |
|:---:|:---:|
| [<img src="docs/media/rally.gif" alt="Rally seen from the side of the table" width="400">](docs/media/rally.mp4) | [<img src="docs/media/demo.gif" alt="Longer session with the robot in view" width="400">](docs/media/full_session.mp4) |
| [Watch the video (0:45)](docs/media/rally.mp4) | [Watch the video (2:41)](docs/media/full_session.mp4) |

Real hardware, filmed on 20 August 2026.

## What it does

- **Tracks the puck** with an AprilTag on top of it. Eight more tags around the table map camera pixels to millimetres.
- **Predicts the shot**, including a bounce off the wall or the table's rounded corners.
- **Blocks and strikes.** The arm moves to where the puck will arrive, then times a forward hit back along the puck's path.
- **Attacks on its own.** If the puck stops within reach, the arm backs off, winds up and pushes it away.
- **Runs without the robot.** A Gazebo simulation replaces the camera and the arm, and the control code runs unchanged.

## How it works

```mermaid
flowchart LR
    CAM["📷 Overhead camera<br/>(Raspberry Pi or Gazebo)"]
    P["perception_node<br/>AprilTags + homography"]
    T["trajectory_node<br/>Kalman filter + bounces"]
    M["movement_node<br/>track / strike / attack"]
    R["🦾 ABB IRB 1200<br/>(real or simulated)"]

    CAM -- "/camera/raw_stream" --> P
    P -- "/puck/detection" --> T
    T -- "/puck/predicted_entry" --> M
    M <-- "EGM over UDP :6511" --> R
```

| Stage | Details |
|---|---|
| **Perception** | Always works on the newest frame. Ignores detections that imply more than 15 m/s unless the next frame agrees. |
| **Prediction** | Constant-velocity Kalman filter. Finds where and when the puck enters the defense zone, up to 2 s ahead. |
| **Motion** | A state machine that answers every robot packet with a new target, limited to the arm's safe reach. |
| **Robot** | RAPID program using ABB Externally Guided Motion (EGM) with a 4 ms sample time. |

The arm switches between three behaviours:

```mermaid
stateDiagram-v2
    [*] --> Tracking
    Tracking --> Striking: in position and puck about to arrive
    Striking --> Tracking: after 150 ms
    Tracking --> Attacking: puck still for 1 s within reach
    Attacking --> Tracking: push finished or puck gone
```

## Simulation

| Gazebo | What the robot's camera sees |
|:---:|:---:|
| <img src="docs/media/sim_view.png" alt="Simulated table and robot arm in Gazebo" width="430"> | <img src="docs/media/sim_camera.png" alt="Simulated overhead camera view with AprilTags" width="430"> |

The table and puck come from CAD models, and the simulated robot speaks the same EGM protocol as the real one.

### 1. Install

You need Ubuntu 22.04 with [ROS 2 Humble](https://docs.ros.org/en/humble/Installation.html).

```bash
sudo apt install python3-colcon-common-extensions libopencv-dev libeigen3-dev \
  libprotobuf-dev protobuf-compiler nlohmann-json3-dev python3-opencv python3-tk \
  ros-humble-cv-bridge ros-humble-xacro ros-humble-ros-gz ros-humble-robot-state-publisher
pip install "ikpy==3.4.2"
```

> Keep `ikpy` at 3.4.2. With version 5 the simulation starts, but the arm does not move.

### 2. Build

```bash
git clone --recurse-submodules https://github.com/BoredAmi/air_hockey_robot_ros.git
cd air_hockey_robot_ros
cp config.example.json config.json
./build_script.sh
```

### 3. Play

Run both from the repository root, in separate terminals:

```bash
# Terminal 1: table, camera, robot and puck control panel
source install/setup.bash
ros2 launch air_hockey_sim air_hockey_table.launch.py
```

```bash
# Terminal 2: perception, prediction and motion
./run_pc_nodes.sh
```

Shoot the puck with the control panel, or from a terminal. This one banks off the wall:

```bash
source install/setup.bash
ros2 run air_hockey_sim reset_puck.sh -1.7 -0.5325
ros2 run air_hockey_sim launch_puck.sh 1.0 0.75
```

## Real robot

> [!WARNING]
> This drives an industrial arm at high speed, and the RAPID program turns motion supervision **off**. Keep people out of its reach, keep an emergency stop at hand and start at low speed.

1. Print the tags from [`markers_png/`](markers_png). Tag 5 goes on the puck and tags 10–17 go around the table.
2. Measure the tag positions into [`table_markers.yml`](table_markers.yml) and calibrate your camera into [`calibration.yml`](calibration.yml).
3. Publish camera frames as `PuckState` on `/camera/raw_stream`. The Raspberry Pi camera node is not part of this repository.
4. Load [`robot/`](robot) onto the controller. Set your own start position in `main.mod`, and point the EGM UDP device (`Rpi4b:` in `EGM.mod`) at your PC on port 6511.
5. Start `./run_pc_nodes.sh`, then the RAPID program.

## Tools

| Command | Purpose |
|---|---|
| `ros2 run pc_node kalman_monitor` | Live view of the puck, its predicted path, the robot and filter error |
| `ros2 run pc_node config_tuner` | Edit `config.json` on top of the live camera image |

## Repository

```text
src/pc_node/                 perception, prediction and motion control (C++)
src/air_hockey_sim/          Gazebo simulation
src/air_hockey_robot_msgs/   ROS 2 messages
src/abb_ros2/                ABB robot models (git submodule)
robot/                       RAPID code for the ABB controller
table_models/, markers_png/  CAD meshes and printable tags
docs/                        technical documentation and media
```

For the full design, topics and parameters, read the [technical documentation (PDF)](docs/documentation.pdf).

## License

**© 2026 Inlader. All rights reserved.** This project was created by BoredAmi while working for Inlader. It is public for viewing only: you may not use, copy, modify or redistribute it without written permission from Inlader. See [LICENSE](LICENSE).

Third-party components, such as `abb_ros2`, keep their own licenses.
