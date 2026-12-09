# NavFailureLab

**Exploring the strengths, limitations, and failure modes of mobile robot navigation algorithms through practical implementation and experimentation.**

![ROS 2](https://img.shields.io/badge/ROS_2-Humble-22314E)
![Gazebo](https://img.shields.io/badge/Gazebo-Classic_11-orange)
![Nav2](https://img.shields.io/badge/Navigation-Nav2-blue)
![Python](https://img.shields.io/badge/Python-3.10-3776AB)
![C++](https://img.shields.io/badge/C++-17-00599C)
![Status](https://img.shields.io/badge/Status-Active_Development-brightgreen)

## Overview

NavFailureLab is an ongoing hands-on project dedicated to developing a deeper practical understanding of mobile robot navigation, motion planning, and autonomous decision-making.

The project explores different navigation algorithms through implementation, controlled experiments, comparative benchmarking, and systematic failure analysis.

The name **NavFailureLab** reflects the philosophy behind the project: understanding not only when navigation algorithms succeed, but also how and why they fail.

## Project Objectives

- Gain practical experience with classical and modern navigation algorithms.
- Explore algorithmic strengths, limitations, and performance trade-offs.
- Analyze robot behavior in static and dynamic environments.
- Develop modular and reproducible experimental pipelines.
- Investigate collision avoidance, localization, and navigation robustness.
- Visualize and interpret experimental results.

## Navigation Methods

| Method | Description | Status |
|---|---|---|
| DWB | Dynamic Window-based local planning | Integrated |
| MPPI | Model Predictive Path Integral control | Integrated |
| DWB + CM | DWB with Collision Monitor | Integrated |
| MPPI + CM | MPPI with Collision Monitor | Integrated |
| Predictive navigation | Explicit dynamic obstacle prediction | Planned |

The current controllers are provided by ROS 2 Nav2 and integrated into a custom experimental framework.

## Experimental Demonstrations

### Dynamic Obstacle Crossing

A TurtleBot3 Burger navigates toward a goal while a moving obstacle crosses its intended path.

| DWB | MPPI |
|:---:|:---:|
| ![DWB](media/demos/dwb.gif) | ![MPPI](media/demos/mppi.gif) |
| Standard controller | Standard controller |

### Navigation with Collision Monitor

| DWB + Collision Monitor | MPPI + Collision Monitor |
|:---:|:---:|
| ![DWB CM](media/demos/dwb_cm.gif) | ![MPPI CM](media/demos/mppi_cm.gif) |
| Collision-free Nav2 success | Collision-free run, but goal timeout |

The animations are reconstructed offline from recorded simulation ground-truth poses and SDF collision geometry.

## Preliminary Results

| Method | Contacts | Time (s) | Path (m) | Nav2 result |
|---|---:|---:|---:|---|
| DWB | 1 | 21.2 | 3.925 | Succeeded |
| MPPI | 1 | 60.0 | 8.931 | Timeout |
| DWB + CM | 0 | 27.1 | 3.915 | Succeeded |
| MPPI + CM | 0 | 60.1 | 4.183 | Timeout |

These results represent individual exploratory trials, not statistically validated performance rankings.

A successful Nav2 result does not necessarily indicate collision-free navigation or ground-truth goal attainment.

## Experimental Framework

```mermaid
flowchart TD
    A[Scenario Configuration] --> B[Gazebo Simulation]
    B --> C[ROS 2 / Nav2]
    C --> D[Navigation Controller]
    D --> E[Optional Collision Monitor]
    E --> F[Mobile Robot]
    B --> G[Ground Truth and Contact Logging]
    C --> H[Localization and Navigation Feedback]
    E --> I[Velocity Command Logging]
    G --> J[Data Analysis]
    H --> J
    I --> J
    J --> K[Plots and Offline Replay]
```

## Implemented Features

- Automated headless simulation experiments
- Custom static and dynamic environments
- Force-limited moving obstacle model
- Ground-truth trajectory recording
- Physical contact detection
- Localization error analysis
- Velocity command monitoring
- Collision Monitor integration
- Offline GIF and trajectory generation
- Comparative performance evaluation

## Evaluation Metrics

| Category | Metrics |
|---|---|
| Navigation | Mission completion, timeout, recovery events |
| Safety | Physical contact episodes, collision-free completion |
| Efficiency | Mission duration, path length |
| Localization | Position error, localization RMSE |
| Control | Linear and angular velocity commands |
| Dynamic obstacles | Measured obstacle trajectory |

## Technology Stack

- ROS 2 Humble
- Nav2
- Gazebo Classic 11
- TurtleBot3 Burger
- Python and C++
- NumPy, Matplotlib, and Pillow
- Linux / Ubuntu 22.04

## Development Roadmap

- [x] Establish the simulation framework
- [x] Integrate DWB and MPPI controllers
- [x] Implement ground-truth and contact logging
- [x] Develop dynamic obstacle scenarios
- [x] Integrate Collision Monitor
- [x] Implement offline experimental visualization
- [ ] Explore predictive obstacle avoidance
- [ ] Evaluate more challenging navigation scenarios
- [ ] Investigate additional navigation algorithms
- [ ] Extend systematic benchmarking
- [ ] Conduct physical robot experiments

## Project Status

NavFailureLab is under active development. Experiments, configurations, and technical documentation will be expanded as the project progresses.

## Acknowledgments

This project builds upon the ROS 2, Nav2, Gazebo, and TurtleBot3 ecosystems.

- [ROS 2](https://docs.ros.org/en/humble/)
- [Navigation2](https://github.com/ros-navigation/navigation2)
- [Gazebo](https://gazebosim.org/)
- [TurtleBot3](https://github.com/ROBOTIS-GIT/turtlebot3)

## Author

**Amir Hossein Alishahnejad**

[GitHub](https://github.com/AmirAlishahnejad)

## Current Development Notes

The current implementation is an experimental development
snapshot tested on Ubuntu 22.04 with ROS 2 Humble and
Gazebo Classic 11 under WSL2.

Some simulation assets currently use machine-specific
plugin paths. Portable setup instructions and environment
configuration will be improved in future updates.

## Third-Party Software

See [Third-Party Notices](THIRD_PARTY_NOTICES.md)
for source attribution and license information.
