# ROS 2 Jazzy Workshop

A hands-on, step-by-step introduction to ROS 2 for beginners.

**Duration:** ~2.5 hours · **Target:** ROS 2 Jazzy on Ubuntu 24.04 · **Language:** Python

---

## What You'll Learn

| Concept | Step | What you'll be able to do |
|---------|------|---------------------------|
| Nodes & Topics | 1 | Publish and subscribe to data between programs |
| Parameters | 2 | Configure a node's behavior at runtime |
| Launch Files | 3 | Start a system of nodes with one command |
| Services | 4 | Request/response communication |
| Custom Interfaces | 5 | Define your own message, service, and action types |
| Actions | 6 | Request long-running tasks with feedback |
| URDF & RViz | 7 | Describe and visualize a robot |
| Navigation (Nav2) | 8 | See how robots plan and follow paths |

Programs in this workshop are written in **Python**, the fastest way to prototype ROS 2 robot behavior.

---

## Step 0 — Setup the Workspace (15 min)

### 0.1 Install ROS 2 Jazzy

If not already installed, follow the official guide:
<https://docs.ros.org/en/jazzy/Installation.html>

Verify your installation:

```bash
source /opt/ros/jazzy/setup.bash
ros2 doctor
```

### 0.2 Clone this repository as your workspace

ROS 2 splits your workspace into **folders that change** (`build/`, `install/`, `log/`)
and **folders you write** (`src/`). This repo is your `src/`.

```bash
mkdir -p ~/ros2_ws
git clone https://github.com/AbdelbakiJeddi/ROS2_Workshop.git ~/ros2_ws/src
cd ~/ros2_ws
```

### 0.3 Build the workspace

```bash
colcon build
source install/setup.bash
```

> **Every new terminal** needs `source /opt/ros/jazzy/setup.bash` and
> `source ~/ros2_ws/install/setup.bash`. Add both to your `~/.bashrc` to skip this.

### Checkpoint

```bash
ros2 pkg list | grep -E "py_example|robot_interfaces|py_actions|my_robot"
```

You should see 5 packages. Continue when you do.

---

## Step 1 — Nodes & Topics (20 min)

**Goal:** Run two programs that communicate over a topic.

### 1.1 Run the publisher

In terminal 1:

```bash
ros2 run py_example talker
```

You'll see it publish `Hello ROS 2! 0`, then `1`, then `2`... every second.

**A publisher** is the *sender*. It writes data to a named channel called a **topic**.

### 1.2 Run the subscriber

In terminal 2:

```bash
ros2 run py_example listener
```

**A subscriber** is the *receiver*. It reads data from the topic. The two programs
never talk to each other directly — they only share the `chatter` topic.

### 1.3 Explore the live system

While both run, in terminal 3:

```bash
ros2 node list                # What nodes are running?
ros2 topic list               # What topics exist?
ros2 topic info /chatter      # Who publishes? Who subscribes?
ros2 topic echo /chatter      # Watch messages flow in real time
```

### 1.4 Try it yourself

Look at the source: `core/py_example/py_example/simple_publisher.py`.

1. Change the publish rate (the `1.0` next to `create_timer`).
2. Rebuild (`colcon build --packages-select py_example && source install/setup.bash`)
   and rerun. What changed?

### Checkpoint

You can explain: *What is a node? What is a topic? Who publishes and who subscribes?*

---

## Step 2 — Parameters (15 min)

**Goal:** Change a node's behavior without editing code.

### 2.1 Run the parameterized publisher

```bash
ros2 run py_example talker_params
```

The node uses a **parameter** `message` (default `'Hello ROS 2!'`) as the
prefix of each message.

### 2.2 Change the parameter at runtime

In a second terminal:

```bash
# See the current value
ros2 param list /parameterized_publisher
ros2 param get /parameterized_publisher message

# Change it while the node is RUNNING
ros2 param set /parameterized_publisher message "Ros is fun"

# Dump all parameters to a file
ros2 param dump /parameterized_publisher
```

Watch terminal 1 — the published messages change immediately. **No restart needed.**

### Checkpoint

You can explain: *What is a parameter? What's the difference between topics and parameters?*

---

## Step 3 — Launch Files (15 min)

**Goal:** Start a system of nodes with one command.

### 3.1 Stop both nodes and run the launch file

In terminal 1:

```bash
ros2 launch py_example example.launch.py
```

This single command starts **two nodes at once** — a parameterized publisher and a
listener. Look at `core/py_example/launch/example.launch.py`:

- Each `Node(...)` describes a program to start
- `parameters` injects values at startup (note: different from runtime `param set`)
- `name` **remaps** the node name

### 3.2 Explore

```bash
ros2 node list                    # Both nodes are running
ros2 param get /talker_node message   # Value was set by the launch file
```

### Checkpoint

You can explain: *Why use a launch file instead of opening four terminals?*

---

## Step 4 — Services (15 min)

**Goal:** Request/response communication — ask a question, get an answer.

### 4.1 Run the service demo

```bash
ros2 launch py_example services.launch.py
```

Two processes start. The **client** asks `what is 5 + 3?` and the **server**
answers. The client prints the result and exits; the server keeps running.

### 4.2 Explain the pattern

- **Service** = one-shot request/response ("give me the sum").
- **Action** (Step 6) = long-running task with progress ("drive to the kitchen").

### 4.3 Call the service yourself from the CLI

```bash
ros2 service list
ros2 service type /add_two_ints
ros2 service call /add_two_ints example_interfaces/srv/AddTwoInts "{a: 7, b: 9}"
```

### Checkpoint

You can explain: *How is a service different from a topic?*

---

## Step 5 — Custom Interfaces (20 min)

**Goal:** Define your own message, service, and action types.

So far you used ROS-provided types (`std_msgs/String`, `AddTwoInts`). Real robots
need custom types. This repo includes `core/robot_interfaces`, which defines:

| File | Kind | Purpose |
|------|------|---------|
| `msg/RobotState.msg` | Topic message | Robot position + battery level |
| `srv/SetTarget.srv` | Service | Ask the robot to go to a position |
| `action/ReachGoal.action` | Action | Navigate to a position with feedback |

### 5.1 Inspect the definitions

```bash
ros2 interface show robot_interfaces/msg/RobotState
ros2 interface show robot_interfaces/srv/SetTarget
ros2 interface show robot_interfaces/action/ReachGoal
```

### 5.2 Understand the syntax

- **Message** (`RobotState.msg`) — a list of typed fields. Published on topics.
- **Service** (`SetTarget.srv`) — `request fields --- response fields`.
- **Action** (`ReachGoal.action`) — `goal fields --- feedback fields --- result fields`.

```
# msg/RobotState.msg
float64 x          # position along X [m]
float64 y          # position along Y [m]
float32 battery_level  # remaining battery [0.0 .. 1.0]
```

### 5.3 Try it: build and verify

```bash
# Rebuild (interface packages are C++; they must be built before Python code that uses them)
colcon build --packages-select robot_interfaces
source install/setup.bash

# List the interfaces you defined
ros2 interface list | grep RobotState
ros2 interface list | grep SetTarget
ros2 interface list | grep ReachGoal
```

### Checkpoint

You can explain: *What is the difference between a message, a service, and an action interface?*

> **Why does this matter?** The `ReachGoal` action you just inspected is used by
> Step 6, and the position fields could be published by the robot you describe in Step 7.

---

## Step 6 — Actions (20 min)

**Goal:** Request a long-running task and watch it complete with feedback.

You'll use your own `ReachGoal` action from Step 5.

### 6.1 Run the action demo

```bash
ros2 launch py_actions actions.launch.py
```

Three things happen as the robot "moves" toward `(5.0, 3.0)`:

1. **Goal** — the client requests a target position.
2. **Feedback** — the server reports position and progress every 0.5 s.
3. **Result** — the server reports the final position and success.

Look at the code while it runs:
- Server: `core/py_actions/py_actions/action_server.py`
- Client: `core/py_actions/py_actions/action_client.py`

### 6.2 Explore the action from the CLI

While the server is running (`ros2 run py_actions reach_goal_server`):

```bash
ros2 action list
ros2 action info /reach_goal
ros2 action send_goal /reach_goal robot_interfaces/action/ReachGoal "{target_x: 3.0, target_y: 4.0}"
```

### Checkpoint

You can explain: *What three parts does an action lifecycle have? How is feedback different from a result?*

---

## Step 7 — URDF & RViz (20 min)

**Goal:** Describe a robot and visualize it.

A **URDF** file is an XML description of a robot: links (rigid bodies) connected by
joints (how they move). This repo describes a small differential-drive robot.

### 7.1 Inspect the URDF

`robots/my_robot_description/urdf/my_robot.urdf`:

| Element | Meaning |
|---------|---------|
| `<link name="base_link">` | The robot body — a blue box |
| `<link name="wheel_left_link">` | A wheel — a gray cylinder |
| `<joint type="continuous">` | A wheel that can spin forever |

Origin offsets (`<origin xyz="0 0.15 0.05">`) position each wheel relative to the base.

### 7.2 Visualize it in RViz

```bash
ros2 launch my_robot_description view_robot.launch.py
```

RViz opens showing the robot. You should see:

- A blue box (the base) with two gray wheels
- A **TF** display showing coordinate frames for each link
- `base_link` fixed to the world

### 7.3 Watch the transforms

```bash
ros2 run tf2_ros tf2_echo base_link wheel_left_link
```

This prints where the left wheel is relative to the base — the transform the
`joint` element defines.

### Try it yourself

Edit `my_robot.urdf`:

1. Give the base a different color (change the `rgba`).
2. Move the wheels further apart (edit `xyz` in the joints).
3. Rebuild and rerun. What changes in RViz?

### Checkpoint

You can explain: *What is a link? What is a joint? What does TF tell you?*

---

## Step 8 — Navigation with Nav2 (15 min)

**Goal:** Understand how robots plan and follow paths.

Nav2 is the standard ROS 2 navigation stack. It answers two questions:

- **Am I here?** → `amcl` matches sensor data to a map (localization).
- **How do I get there?** → planner + controller find and follow a path.

### 8.1 Explore the Nav2 package

`robots/my_robot_nav/` contains:

| Asset | Purpose |
|-------|---------|
| `config/nav2_params.yaml` | Tuning for the controller, planner, costmaps |
| `map/map.yaml` + `map.pgm` | A small map of a room |
| `launch/nav2.launch.py` | Starts the full stack |

### 8.2 Launch the stack

> **Requires sim time.** Nav2 expects odometry and laser scans. In a real robot or
> simulation (e.g. Gazebo), the packaged launch starts localization + navigation
> together. Try it on your robot or in Gazebo:

```bash
ros2 launch my_robot_nav nav2.launch.py
```

### 8.3 The Nav2 dashboard

Hotkeys in RViz: set an **initial pose** (2D Pose Estimate) near the robot, then
send a **goal** (Nav2 Goal). The robot plans a path and follows it while replanning
around obstacles.

### 8.4 Watch the pieces

```bash
ros2 node list                 # amcl, planner_server, controller_server, bt_navigator...
ros2 topic list | grep -E "plan|costmap"
ros2 action list               # navigate_to_pose, follow_path, ...
```

### Checkpoint

You can explain: *What does localization do? What does the planner do? What does the controller do?*

---

## Reference — Cheat Sheet

### Build & Source

```bash
colcon build                                   # all packages
colcon build --packages-select py_example      # one package
source install/setup.bash                      # make built packages available
```

### CLI Quick Reference

```bash
ros2 node list                 # running nodes
ros2 node info /node_name     # node details
ros2 topic list                # available topics
ros2 topic echo /topic        # print messages
ros2 topic info /topic        # pub/sub counts
ros2 param list /node_name    # parameters of a node
ros2 param get /node_name param
ros2 param set /node_name param value
ros2 service list             # available services
ros2 service call /srv type "{...}"
ros2 action list              # available actions
ros2 interface list | grep Foo
ros2 launch <pkg> <file.launch.py>
ros2 run <pkg> <executable>
```

### Glossary

| Term | Definition |
|------|-----------|
| **Node** | A running program that communicates over the ROS 2 graph |
| **Topic** | A named, typed channel for continuous data (pub/sub) |
| **Parameter** | Per-node config value, changeable at runtime |
| **Service** | One-shot request/response call |
| **Action** | Long-running task: goal → feedback → result |
| **Interface** | The message/service/action type definitions |
| **Launch file** | Declaratively starts a set of nodes |
| **URDF** | XML robot description: links + joints |
| **TF** | Coordinate frame transforms between links |
| **Nav2** | Navigation stack: localization + planning + control |

---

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
- ROS 2 humbles: <https://discourse.ros.org/>
- Nav2: <https://docs.nav2.org/>

## License

Apache 2.0. Free to use, modify, and share for learning and teaching.
