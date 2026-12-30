# Vision-Guided Autonomous Robotic Manipulator

A simulation-based vision-guided pick-and-place system using a 7-DOF Franka Panda manipulator, ROS 2 Jazzy, Gazebo Harmonic and MoveIt 2.

**Author:** Karthigeyan S | Mechanical Engineering, NIT Puducherry | December 2026

## Overview

This project integrates robot perception, coordinate transformations, motion planning and grasp execution into an autonomous manipulation pipeline. An overhead RGB-D camera estimates the position of a green cube using HSV-based segmentation. The detected position is transformed into the robot base frame and used to execute approach, grasp, lift, transfer and placement operations.

## System pipeline

```mermaid
flowchart TD
    A[RGB-D camera] --> B[HSV segmentation]
    B --> C[3D object localization]
    C --> D[Robot base-frame target]
    D --> E[MoveIt 2 motion planning]
    E --> F[Franka Panda arm and gripper]
    F --> G[Pick, lift, transfer and place]
    G --> H[Gazebo pose verification]
```

## Technology stack

| Area | Implementation |
|---|---|
| Robot | Franka Panda, 7-DOF |
| Middleware | ROS 2 Jazzy |
| Simulation | Gazebo Harmonic |
| Motion planning | MoveIt 2 |
| Perception | RGB-D camera, HSV segmentation, OpenCV |
| Kinematics and frames | FK/IK, TF2, robot base-frame localization |
| Development environment | Ubuntu 24.04, Python |

## Experimental results

The evaluation randomized the initial position of a single 40 mm green cube and measured the accuracy of localization and placement at a fixed destination. All trials were simulated.

| Metric | Evaluation 1 (seed 42) | Evaluation 2 (seed 43) |
|---|---:|---:|
| Trials | 10 | 23 |
| Verified successes | 9 | 22 |
| Verified end-to-end success rate | 90.00% | **95.65%** |
| Mean localization error | 1.473 mm | **1.517 mm** |
| Mean placement error | 0.869 mm | **0.818 mm** |
| Mean observed lift | 125.031 mm | 125.063 mm |
| Mean execution time | 25.536 s | 25.574 s |

Evaluation 2 localization statistics use 23 recorded estimates, while placement statistics use 22 verified final poses. One trial completed controller execution but its final pose could not be verified, so it was not counted as a success. Evaluation 1 had one setup failure. The configurations differ, so their success rates should not be interpreted as a controlled causal comparison.

**Detailed analysis:** [Manipulator Evaluation Report (PDF)](Documentation/Manipulator_Evaluation_Report.pdf)

## Repository structure

```text
vision-guided-manipulator/
├── ros2_ws/
│   └── src/                    # ROS 2 source packages to be imported
├── Documentation/
│   └── Manipulator_Evaluation_Report.pdf
├── .gitignore
└── README.md
```

The evaluation report is included. The original ROS 2 package tree, experiment scripts, trial datasets and exact launch instructions will be added after the local workspace is inventoried. This starter repository is not yet a standalone runnable simulation.

## Limitations

The experiment used a single known object, an overhead camera, a fixed destination and simulated physics. The results do not establish real-hardware accuracy, general object recognition, industrial reliability or grasp robustness across diverse objects. Future work includes physical robot validation, camera calibration, diverse objects and more extensive testing.
