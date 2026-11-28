# AgileX Product Gazebo Harmonic Simulate
This repository holds packages to simulate AgileX Scout Mini and Bunker robots in ROS2 Jazzy and Gazebo Harmonic.

## Quickstart

### Install and build (common to all robots)

Clone into your workspace and install all dependencies (Gazebo bridge, teleop...):
```bash
cd ~/ros2_ws/src
git clone -b jazzy-harmonic https://github.com/mattiadutto/ugv_gazebo_sim.git
rosdep install --from-paths src/ugv_gazebo_sim --ignore-src -y
```

Install dependancies and build:
```bash
cd ~/ros2_ws
colcon build
source ~/ros2_ws/install/setup.bash
```

### Launch Scout Mini teleoperation

```bash
# Terminal 1: start the simulation (Gazebo + RViz)
ros2 launch scout_gazebo_sim scout_mini_empty_world.launch.py

# Terminal 2: drive the robot with the keyboard
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/scout_mini/cmd_vel
```

### Launch Bunker teleoperation

```bash
# Terminal 1: start the simulation (Gazebo + RViz)
ros2 launch bunker_gazebo_sim bunker_empty_world.launch.py

# Terminal 2: drive the robot with the keyboard
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/bunker/cmd_vel
```

## Install the Gazebo software

Gazebo is  a simulator. Gazebo simulates multiple robots in a 3D environment, with extensive dynamic interaction between objects.

[Gazebo Harmonic installation guide](https://gazebosim.org/docs/harmonic/install/).

Download and install gazebo you can go to the website :https://gazebosim.org/docs/harmonic/install/

------

## Current support Gazebo simulation product list

| Product name     | support status |
| :--------------- | -------------- |
| BUNKER           | √              |
| HUNTER 1.0       |                |
| HUNTER 2.0       |                |
| HUNTER SE        |                |
| LIMO             |                |
| RANGER MINI      |                |
| SCOUT 1.0        |                |
| SCOUT 2.0        |                |
| SCOUT MINI       | √              |
| SCOUT MINI(OMNI) |                |
| TRACER           |                |


------
A few notes:
> The idea is to extend this repository to support the Bunker robot in simulation, and later, when I will move to a newer version of ROS2 and Gazebo update for the already supported robot.

> Feel free to write to me or to open a pull request if you want to expand the support. 
