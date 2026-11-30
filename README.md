# Crazyflie 2.1 Brushless Autonomous Workspace

This is our teams ROS 2 workspace for the Crazyflie 2.1 Brushless autonomous drone.

## How This Workspace Works
We keep the project modular by splitting features into separate ROS 2 packages as we build them, so everyone can work in parallel without breaking each others code.

- **`cf_bringup`**: Connects to the drone. Holds our config (`crazyflies.yaml`), launch file, and basic flight tests (`teleop`, `hover_test`). **Only launch this once.**
- **Feature packages** *(added as we go)*: Nodes for obstacle avoidance, vision and mission logic live in their own packages inside `src/`.
- **Crazyswarm2**: Installed system wide via `apt` as the official ROS 2 Crazyflie driver.

All nodes communicate over ROS 2 topics and services you never need to copy `crazyflies.yaml` into other packages.

```text
crazyflie_project/src/
└── cf_bringup/                # Drone config, launch file and basic flight tests
```
*(New packages created by the team go inside `src/` alongside `cf_bringup`.)*

---

## First-Time Setup

1. **Clone this repository:**
   ```bash
   git clone https://github.com/AmarDemiri03/Crazyflie_Project.git
   cd Crazyflie_Project
   ```

2. **Install Crazyflie ROS 2 packages and Python dependencies:**
   ```bash
   sudo apt update
   sudo apt install -y 'ros-jazzy-crazyflie*'
   pip3 install rowan --user --break-system-packages
   ```

3. **Build and source:**
   ```bash
   colcon build --symlink-install
   source install/setup.bash
   ```

---

## Running the Drone

**Terminal 1 - Start the drone driver:**
```bash
cd ~/crazyflie_project
source install/setup.bash
ros2 launch cf_bringup launch.py
```

**Terminal 2 - Run a flight test or your own node:**
```bash
source ~/crazyflie_project/install/setup.bash

# Keyboard control (WASD):
ros2 run cf_bringup teleop

# Simple takeoff, hover, and land test:
ros2 run cf_bringup hover_test
```

---

## How to Add Your Own Package

1. **Create the package inside `src/`** (use lowercase and underscores; `--node-name` generates a starter file and registers the entry point automatically):
   ```bash
   cd ~/crazyflie_project/src

   # For a Python package:
   ros2 pkg create --build-type ament_python --license Apache-2.0 --node-name <node_name> <package_name> --dependencies rclpy

   # Or for a C++ package:
   ros2 pkg create --build-type ament_cmake --license Apache-2.0 --node-name <node_name> <package_name> --dependencies rclcpp
   ```
   *(Add `crazyflie_interfaces` or `crazyflie_py` to `--dependencies` if your node controls the drone directly.)*

2. **Write your node logic:**
   Edit the generated file at `src/<package_name>/<package_name>/<node_name>.py` (or `src/<package_name>/src/<node_name>.cpp` for C++).

3. **Build and run just your package:**
   ```bash
   cd ~/crazyflie_project
   colcon build --packages-select <package_name> --symlink-install
   source install/setup.bash
   ros2 run <package_name> <node_name>
   ```

---

## Daily Git Commands (Team Workflow)

### 1. Before you start coding (get the latest code)
```bash
cd ~/crazyflie_project
git pull
```

### 2. Upload your changes to GitHub
```bash
cd ~/crazyflie_project
git status                                 # Check which files you changed
git add .                                  # Stage your changes
git commit -m "Describe what you changed"  # Save a snapshot
git push                                   # Upload to GitHub
```

### Quick Rules
- **Always test `colcon build`** before you `git push` so you do not break the workspace for others.
- **Keep drone hardware settings inside `cf_bringup`** (`crazyflies.yaml` only needs to be loaded by the server node).