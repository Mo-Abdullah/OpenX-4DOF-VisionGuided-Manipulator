# OpenXLogic: Autonomous Pick-and-Place

Vision-guided pick-and-place implementation for the ROBOTIS OpenManipulator-X platform using ROS 2, an OAK-D RGB-D camera, Python perception nodes, and MATLAB motion control.

This repository contains the practical code for **OpenXLogic**, an autonomous tabletop manipulation system developed for Robotics Systems - MTR 550 at the American University of Sharjah, Spring 2026. The system detects colored blocks or common objects, estimates their 3D positions from RGB-D point-cloud data, transforms detections into the robot base frame, and executes a real-hardware stacking routine.

## System Overview

The project follows a simulation-first workflow. The complete pipeline was first validated in Gazebo using the same OpenManipulator-X model and ROS 2 topic interfaces, then deployed on the physical robot with the same MATLAB control code.

The system is organized into four layers:

- **Hardware layer:** OpenManipulator-X arm, OAK-D RGB-D camera, joint-state feedback, trajectory controller, and gripper action server.
- **Perception layer:** ROS 2 Python nodes for LAB color segmentation and YOLOv8n object detection.
- **MATLAB interface layer:** ROS 2 topic aggregation, object-priority logic, and camera-to-base coordinate transformation.
- **Motion-control layer:** analytical inverse kinematics, point-to-point trajectory generation, arm execution, and gripper commands.

The main hardware task is a block-stacking sequence with the order:

```text
green -> yellow -> blue -> red
```

## Graphical Abstract

The graphical abstract summarizes the complete OpenXLogic workflow: task objective, sensing and perception, MATLAB planning and control, execution on the OpenManipulator-X arm, validation results, and the main technologies used in the project.

<p align="center">
  <img src="media/images/graphical_abstract.png" alt="OpenXLogic graphical abstract" width="950">
</p>

## System Architecture

The system architecture shows the three-level implementation used in the project. The high-level MATLAB orchestrator performs target selection, coordinate transformation, inverse kinematics, trajectory planning, gripper control, and stack management. The middle level handles RGB-D perception through LAB color segmentation and YOLOv8 detection nodes, while the low level contains the OAK-D camera and OpenManipulator-X hardware.

<p align="center">
  <img src="media/images/system_architecture.png" alt="OpenXLogic system architecture" width="950">
</p>

## Hardware and Results

<table>
  <tr>
    <td align="center" width="50%"><img src="media/images/hardware_setup.jpeg" alt="OpenManipulator-X hardware setup"><br><sub>OpenManipulator-X and OAK-D hardware setup</sub></td>
    <td align="center" width="50%"><img src="media/gifs/successful_pick_replacement.gif" alt="Successful pick replacement demo"><br><sub>Successful pick-and-place preview</sub></td>
  </tr>
  <tr>
    <td align="center" width="50%"><img src="media/gifs/real_hardware_test_1.gif" alt="Real hardware test 1"><br><sub>Real hardware test 1</sub></td>
    <td align="center" width="50%"><img src="media/gifs/real_hardware_test_2.gif" alt="Real hardware test 2"><br><sub>Real hardware test 2</sub></td>
  </tr>
</table>

## Repository Layout

```text
.
|-- media/
|   |-- gifs/              # Rendered README demonstrations
|   |-- images/            # README figures and setup images
|   `-- videos/            # Full experiment videos for download
|-- models/                # OpenManipulator-X URDF and YOLO weights
|-- scripts/               # ROS 2 setup and launch command notes
|-- src/
|   |-- matlab_control/    # MATLAB kinematics, trajectory, and hardware logic
|   `-- ros2_perception/   # ROS 2 Python detection and pose publisher nodes
|-- CITATION.cff
|-- LICENSE
|-- README.md
`-- requirements.txt
```

## Main Components

### ROS 2 Perception

| File | Purpose |
|---|---|
| `src/ros2_perception/color_pose_node.py` | Detects calibrated LAB color regions and publishes 3D poses for red, green, yellow, and blue blocks. |
| `src/ros2_perception/yolo_pose_node.py` | Runs YOLO detection for bottle, cup, and mobile phone targets, then publishes 3D poses. |
| `src/ros2_perception/lab_picker.py` | Interactive LAB calibration helper for selecting color thresholds from the live camera stream. |

Both perception nodes use the same pose-estimation strategy: detect a target in the RGB image, sample a local neighborhood around the target pixel in the organized point cloud, reject invalid depth values outside the working range, and publish the median 3D point as a `PoseStamped` message. This makes the pose estimate more robust than relying on a single noisy depth sample.

Published pose topics include:

```text
/openx/color/red/pose
/openx/color/green/pose
/openx/color/yellow/pose
/openx/color/blue/pose
/openx/yolo/bottle/pose
/openx/yolo/cup/pose
/openx/yolo/mobile_phone/pose
```

### MATLAB Control

| File | Purpose |
|---|---|
| `src/matlab_control/FullHardwarePicknPlace.m` | Full real-hardware stacking routine. |
| `src/matlab_control/HardwarePicknPlace.m` | Hardware pick-and-place workflow. |
| `src/matlab_control/readOpenXPoses.m` | Reads ROS 2 object-pose topics for MATLAB control logic. |
| `src/matlab_control/OpenXMovePoint2Point.m` | Cartesian point-to-point motion helper. |
| `src/matlab_control/OpenXMovePoint2PointJspace.m` | Joint-space point-to-point motion helper. |
| `src/matlab_control/OpenXinvKine.m` | OpenManipulator-X inverse-kinematics utility. |
| `src/matlab_control/OpenXGripperCMD.m` | Gripper action command helper. |
| `src/matlab_control/OpenXHome.m` | Moves the robot to a safe home pose. |

The MATLAB layer reads object poses from ROS 2, applies the calibrated camera-to-base transform, solves the OpenManipulator-X inverse kinematics analytically, and executes smooth point-to-point motions. The gripper command logic uses the controller action result to distinguish an empty close from a contact-confirmed grasp.

## Validation Summary

- **Gazebo simulation:** validated perception, inverse kinematics, trajectory execution, and full stacking behavior before hardware deployment.
- **Hardware experiments:** demonstrated real pick, transport, and stack behavior using colored foam blocks on the acrylic workspace.
- **Pose estimation:** OAK-D point-cloud measurements provided practical object localization for the demonstrated tabletop setup.
- **Grasp confirmation:** gripper stall behavior was used as a simple contact signal without adding external sensors.

## Requirements

- ROS 2 Jazzy
- OpenManipulator-X ROS 2 packages
- MATLAB with Robotics System Toolbox
- Python 3
- OAK RGB-D camera or compatible RGB image and point-cloud topics
- OpenManipulator-X hardware for real-robot experiments

Install Python-side packages:

```bash
pip install -r requirements.txt
```

ROS 2 packages such as `rclpy`, `sensor_msgs`, `geometry_msgs`, and `cv_bridge` should come from the ROS 2 environment, not from `pip`.

## Quick Start

Source your ROS 2 workspace and start the OpenManipulator-X drivers. Helpful command notes are collected in:

```bash
scripts/openx_ros2_commands.sh
```

Run color-based pose detection:

```bash
python src/ros2_perception/color_pose_node.py
```

Run YOLO-based pose detection:

```bash
python src/ros2_perception/yolo_pose_node.py
```

Run LAB color calibration:

```bash
python src/ros2_perception/lab_picker.py
```

Then launch MATLAB, make `src/matlab_control` available on the MATLAB path, and run:

```matlab
FullHardwarePicknPlace
```

## Demo Videos

The full experiment videos are kept as downloadable repository assets rather than embedded README media:

- [Hardware demo - 2026-05-12](media/videos/hardware_demo_2026-05-12.mp4)
- [Hardware demo - 2026-05-14 early session](media/videos/hardware_demo_2026-05-14_early.mp4)
- [Hardware demo - 2026-05-14 late session](media/videos/hardware_demo_2026-05-14_late.mp4)

## Authors

- **Mohamed H. Abdullah** - [![ORCID](https://img.shields.io/badge/ORCID-A6CE39?logo=orcid&logoColor=white)](https://orcid.org/0009-0006-9253-5994) [![Google Scholar](https://img.shields.io/badge/Scholar-4285F4?logo=googlescholar&logoColor=white)](https://scholar.google.com/citations?hl=en&user=ynpcFeQAAAAJ&view_op=list_works&sortby=pubdate)
- **Samuel Philip**

## Citation

If this repository helps your work, please cite it using `CITATION.cff`.

## License

This project is released under the MIT License. See `LICENSE` for details.
