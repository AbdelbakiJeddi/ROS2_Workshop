# ROS 2 Jazzy Workshop

A hands-on, step-by-step introduction to ROS 2 for beginners.

- **Duration:** ~2.5 hours
- **Target:** ROS 2 Jazzy on Ubuntu 24.04
- **Language:** Python

## What This Workshop Covers

Each step of the workshop is available on its own git branch, so you can follow
the progression one concept at a time — no spoilers.

| Branch | Step | Topic |
|--------|------|-------|
| `task/01-setup` | 0 | Workspace setup |
| `task/02-publisher-subscriber` | 1 | Nodes & Topics |
| `task/03-parameters` | 2 | Parameters |
| `task/04-launch-files` | 3 | Launch Files |
| `task/05-services` | 4 | Services |
| `task/06-custom-interfaces` | 5 | Custom Interfaces |
| `task/07-actions` | 6 | Actions |
| `task/08-urdf` | 7 | URDF & RViz |
| `task/09-nav2` | 8 | Navigation (Nav2) |

> **`main` is the final state** — it contains all packages from every step and is
> kept as a reference for the complete workshop.

## Who Is It For

- Students and developers new to robotics or ROS
- Anyone who wants a practical, hands-on introduction to ROS 2
- Basic terminal and Python skills are helpful, but not required

## Getting Started

1. Install ROS 2 Jazzy: <https://docs.ros.org/en/jazzy/Installation.html>
2. Clone the repository as your `src/` workspace:

   ```bash
   mkdir -p ~/ros2_ws
   git clone https://github.com/AbdelbakiJeddi/ROS2_Workshop.git ~/ros2_ws/src
   cd ~/ros2_ws
   ```

3. Check out the step you want to follow:

   ```bash
   git checkout task/02-publisher-subscriber   # e.g. start with topics
   ```

4. Build and source:

   ```bash
   colcon build
   source install/setup.bash
   ```

Each branch's README contains the step-by-step instructions for that step.

## Repository Layout

```
ROS2_Workshop/                    # your ros2_ws/src/
├── core/
│   ├── py_example/               # Steps 1-4: topics, params, launch, services
│   ├── robot_interfaces/         # Step 5: custom msg/srv/action types
│   └── py_actions/               # Step 6: action server + client
└── robots/
    ├── my_robot_description/     # Step 7: URDF + RViz
    └── my_robot_nav/             # Step 8: Nav2 config + launch + map
```

## Resources

- Official docs: <https://docs.ros.org/>
- ROS 2 tutorials: <https://docs.ros.org/en/jazzy/Tutorials.html>
- ROS 2 forum: <https://discourse.ros.org/>
- Nav2: <https://docs.nav2.org/>

## License

Apache 2.0. Free to use, modify, and share for learning and teaching.