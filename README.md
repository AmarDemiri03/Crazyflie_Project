# Crazyflie 2.1 Brushless Autonomous Workspace

This is our teams ROS 2 workspace for the Crazyflie 2.1 Brushless autonomous drone.

## How This Workspace Works
We split the project into small, separate ROS 2 packages so everyone can work at the same time without breaking each others code.

* **`cf_bringup`**: Connects to the drone. Holds our config (`crazyflies.yaml`), launch file, and basic flight tests (`teleop`, `hover_test`). **Only launch this once.**
* **`cf_obstacle_avoidance`**: Reads the Multi-ranger sensor to avoid walls and obstacles.
* **`cf_apriltag_vision`**: Detects AprilTags using the camera.
* **`cf_mission_control`**: The main brain that decides where the drone flies.
* **`crazyswarm2`**: The official drone driver. It is **not** stored in our GitHub repo, you download it once during setup using `vcstool`.

All packages talk to each other automatically using ROS 2 topics. You never need to copy `crazyflies.yaml` or edit `crazyswarm2`.

```text
crazyflie_project/src/
├── crazyswarm2/               # Official driver (ignored by Git)
├── cf_bringup/                # Drone config, launch file, and teleop
├── cf_obstacle_avoidance/     # Obstacle avoidance node(s)
├── cf_apriltag_vision/        # AprilTag detection node(s)
└── cf_mission_control/        # Autonomous mission logic
```

---

## First-Time Setup

1. **Clone this repository:**
   ```bash
   git clone [https://github.com/AmarDemiri03/Crazyflie_Project.git](https://github.com/AmarDemiri03/Crazyflie_Project.git) ~/crazyflie_project
   cd ~/crazyflie_project
   ```


2. **Pull external dependencies (`crazyswarm2`):**
   ```bash
   sudo apt install -y python3-vcstool
   vcs import --recursive src < dependencies.repos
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

1. **Create the package inside `src/`** (use lowercase and underscores):
   ```bash
   cd ~/crazyflie_project/src
   ros2 pkg create --build-type ament_python --license MIT <package_name> --dependencies rclpy
   ```
   *(Add `crazyflie_interfaces` or `crazyflie_py` to `--dependencies` if your code controls the drone.)*

2. **Write your Python script:**
   Create a file at `src/<package_name>/<package_name>/<node_name>.py` with a `main()` function.

3. **Register your script in `setup.py`:**
   Open `src/<package_name>/setup.py` and add it under `entry_points`:
   ```python
   entry_points={
       'console_scripts': [
           '<node_name> = <package_name>.<node_name>:main',
       ],
   },
   ```

4. **Build and run just your package:**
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
* **Do not edit files inside `src/crazyswarm2/`**  Git ignores that folder.
* **Always test `colcon build`** before you `git push` so you do not break the workspace for others.
