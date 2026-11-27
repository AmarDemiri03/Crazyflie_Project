# Crazyflie 2.1 Brushless Autonomous Workspace

## First-Time Setup
1. Clone this repository:
   git clone https://github.com/AmarDemiri03/Crazyflie_Project.git ~/crazyflie_project
   cd ~/crazyflie_project
2. Pull external dependencies (crazyswarm2):
   sudo apt install -y python3-vcstool
   vcs import --recursive src < dependencies.repos
3. Build and source:
   colcon build --symlink-install
   source install/setup.bash