# ROS 2 Introduction Workshop

Welcome to the **ROS 2 Introduction Workshop**! This repository provides a practical, hands-on introduction to ROS 2 with progressive lessons you can follow at your own pace.

> **Note:** The `main` branch always contains the **latest task** (currently: Task 06 — URDF & RViz). To start from the beginning, checkout the earliest task branch.

---

## Workshop Objectives

By the end of this workshop, you will:
- Understand what ROS 2 is and why it's used in robotics
- Master core concepts: nodes, topics, parameters, services, and URDF
- Create and run your own ROS 2 nodes in Python
- Build workspaces and launch multi-node systems
- Describe and visualize a robot in RViz

---

## Prerequisites

- **OS:** Ubuntu 22.04 or 24.04
- **ROS 2:** Humble or Jazzy (LTS releases)
- **Skills:** Basic terminal usage and Python fundamentals

### Installation

Follow the official guide: https://docs.ros.org/en/jazzy/Installation.html

After installing, source ROS 2:
```bash
source /opt/ros/jazzy/setup.bash
```

---

## Workshop Structure

This workshop is organized as **progressive task branches**. Each branch builds on the previous one:

| Branch | Topic | What You'll Learn |
|--------|-------|-------------------|
| `task/02-publisher-subscriber` | Communication | Create pub/sub nodes in Python |
| `task/03-parameters` | Runtime Config | Use ROS 2 parameters for dynamic behavior |
| `task/04-launch-files` | System Startup | Launch multiple nodes together |
| `task/05-services` | Request/Response | Synchronous communication pattern |
| `task/06-urdf` | Robot Description | URDF, RViz visualization, TF frames |

> **`main` always tracks the latest task branch.** Checkout an earlier branch to start from a specific step.

### How to Navigate

```bash
# Clone and start from the beginning
git clone <repo-url>
cd ros2_ws/src
git checkout task/02-publisher-subscriber   # Start here

# Or stay on main for the latest content
git checkout main
```

---

## Workspace Layout

```
ros2_ws/
├── src/
│   ├── core/                       # Core ROS 2 example packages
│   │   └── py_example/             # Python pub/sub, params, services
│   └── robots/                     # Robot description packages
│       └── my_robot_description/   # URDF, meshes, RViz config
├── build/                          # Build artifacts (auto-generated)
├── install/                        # Installed packages (auto-generated)
└── log/                            # Log files
```

---

## Quick Reference

### Build & Run

```bash
# Build workspace
cd ~/ros2_ws && colcon build
source install/setup.bash

# Run nodes
ros2 run py_example talker          # Publisher
ros2 run py_example listener        # Subscriber
ros2 run py_example talker_params   # Publisher with parameters

# Launch files
ros2 launch py_example example.launch.py     # Publisher + Subscriber
ros2 launch py_example services.launch.py    # Service server + client
ros2 launch my_robot_description view_robot.launch.py  # RViz visualization
```

### Explore the System

```bash
ros2 node list
ros2 topic list
ros2 topic echo <topic_name>
ros2 service list
ros2 param dump <node_name>
```

---

## Current Task: 06 — URDF & RViz

The latest content on `main` covers **Robot Description with URDF**:
- Creating a robot description package
- Defining links and joints in URDF
- Visualizing a differential drive robot in RViz
- Understanding TF coordinate frames

See `robots/my_robot_description/` for the full implementation.

---

## Resources

- **Official Docs:** https://docs.ros.org/
- **ROS 2 Tutorials:** https://docs.ros.org/en/jazzy/Tutorials.html
- **Discourse Forum:** https://discourse.ros.org/
- **ROS 2 on GitHub:** https://github.com/ros2/ros2

---

## License

This material is provided under the Apache 2.0 License. Feel free to use, modify, and share for your learning and teaching purposes.
