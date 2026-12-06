# MBot Localization and Mapping

ROS 2 packages for MBot mapping, Monte Carlo localization, SLAM, path planning, autonomous exploration, and motion control.

This repository contains two ROS 2 packages:

| Package | Purpose |
| --- | --- |
| [`mbot_slam`](mbot_slam/) | Odometry-based occupancy-grid mapping, particle-filter localization, and particle-filter SLAM |
| [`mbot_nav`](mbot_nav/) | A*, Theta*, example path planning, RTR/pure-pursuit controllers, and frontier exploration |

## Requirements

- ROS 2 Jazzy on Ubuntu 24.04
- A C++17-compatible compiler
- Colcon and the ROS 2 development tools
- `mbot_interfaces`
- Nav2 map server and lifecycle manager packages
- For real-robot operation, `mbot_bringup`

The navigation and SLAM nodes expect an MBot-compatible ROS 2 system with `/scan`, `/odom`, TF, and velocity command topics.

## Workspace setup

Place this repository in the `src` directory of a ROS 2 workspace:

```bash
mkdir -p ~/mbot_ws/src
cd ~/mbot_ws/src
git clone <repository-url> mbot_localization_and_mapping
cd ~/mbot_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Adjust the workspace path if your repository is already inside a different workspace.

## Package overview

### SLAM

The `mbot_slam` package provides three executable nodes:

- `mapping_node`: builds an occupancy grid using odometry and laser scans
- `localization_node`: runs particle-filter localization against a saved map
- `slam_node`: combines motion and laser observations to estimate pose and build a map

Launch odometry mapping:

```bash
ros2 launch mbot_slam mapping.launch.py
```

Run localization:

```bash
ros2 run mbot_slam localization_node --ros-args -p publish_tf:=true
```

Run full SLAM:

```bash
ros2 run mbot_slam slam_node
```

To visualize a ROS 2 system, open the supplied RViz configurations from the package directories:

```bash
ros2 run rviz2 rviz2 -d <workspace>/src/mbot_localization_and_mapping/mbot_slam/rviz/mapping.rviz
ros2 run rviz2 rviz2 -d <workspace>/src/mbot_localization_and_mapping/mbot_slam/rviz/localization.rviz
ros2 run rviz2 rviz2 -d <workspace>/src/mbot_localization_and_mapping/mbot_slam/rviz/slam.rviz
```

To view a previously saved map:

```bash
ros2 launch mbot_slam view_map.launch.py map_name:=<map-name>
```

### Navigation

The `mbot_nav` package provides these executables:

- `navigation_node`: converts a goal and map into a planned path
- `controller_node`: follows a waypoint path and publishes `cmd_vel`
- `exploration_node`: sends frontier goals to `navigation_node`
- `square_publisher`: publishes a square waypoint trajectory for controller testing

Run controller-only testing:

```bash
ros2 run mbot_nav controller_node
ros2 run mbot_nav square_publisher
```

Plan on a saved map without moving the robot:

```bash
ros2 launch mbot_nav path_planning.launch.py \
  map_name:=maze1 pose_source:=manual
```

Open RViz and use **2D Goal Pose** to select a destination:

```bash
ros2 run rviz2 rviz2 -d \
  <workspace>/src/mbot_localization_and_mapping/mbot_nav/rviz/path_planning.rviz
```

Run navigation with a saved map and particle-filter localization:

```bash
ros2 launch mbot_nav navigation.launch.py map_name:=<map-name>
```

In RViz, set **2D Pose Estimate** before sending a **2D Goal Pose**.

Run autonomous mapping and exploration:

```bash
ros2 launch mbot_nav exploration.launch.py
```

## Real-robot workflow

Start the MBot hardware bringup in one terminal:

```bash
ros2 launch mbot_bringup mbot_bringup.launch.py
```

For navigation, start the robot, then launch the saved-map navigation stack:

```bash
source ~/mbot_ws/install/setup.bash
ros2 launch mbot_nav navigation.launch.py map_name:=<map-name>
```

For exploration:

```bash
source ~/mbot_ws/install/setup.bash
ros2 launch mbot_nav exploration.launch.py
```

You can use `teleop_twist_keyboard` if manual control is needed:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## Bag-file testing

ROS 2 bag files for the maze and SLAM test are stored in [`mbot_rosbags`](mbot_rosbags/). These bags contain topic history and saved `.pgm`/`.yaml` map examples.

From the root of this repository:

```bash
ros2 bag play mbot_rosbags/maze1
```

For odometry mapping or SLAM:

```bash
ros2 bag play mbot_rosbags/slam_test
```

Disconnect the robot's USB cable from the Pico to the Pi before using bags if a live hardware publisher could conflict with the recorded data.

## Saving a map

While the mapping or SLAM node is running, save its `/map` topic from `mbot_slam/maps`:

```bash
cd <workspace>/src/mbot_localization_and_mapping/mbot_slam/maps
ros2 run nav2_map_server map_saver_cli -f <map-name>
```

To use a saved map with the navigation package, place or copy the resulting `.pgm` and `.yaml` files in [`mbot_nav/maps`](mbot_nav/maps/) and pass the base name to a launch file:

```bash
ros2 launch mbot_nav navigation.launch.py map_name:=<map-name>
```

The navigation package uses `<map-name>.yaml` resolved relative to `mbot_nav/maps`.

## Selecting implementations

Several files select implementations at compile time.

### Planner

Edit `using Planner` in [`mbot_nav/src/navigation_node.cpp`](mbot_nav/src/navigation_node.cpp) to choose `AStarPlanner`, `ThetaStarPlanner`, or `ExamplePlanner`.

### Controller

Edit `using Controller` in [`mbot_nav/src/controller_node.cpp`](mbot_nav/src/controller_node.cpp) to choose `RTRController`, `PurePursuitController`, or `ExampleController`.

Rebuild after changing either implementation:

```bash
cd ~/mbot_ws
colcon build --packages-select mbot_nav mbot_slam --symlink-install
source install/setup.bash
```

## Repository layout

```text
mbot_localization_and_mapping/
├── mbot_slam/
│   ├── include/common/       Shared mapping and particle-filter algorithms
│   ├── src/common/           Shared C++ implementations
│   ├── src/                  Mapping, localization, and SLAM nodes
│   ├── launch/               Mapping and map-view launch files
│   ├── rviz/                 RViz configurations
│   └── maps/                 Saved map output
├── mbot_nav/
│   ├── include/planners/     Planner interfaces and implementations
│   ├── include/controllers/  Controller interfaces and implementations
│   ├── src/                  Navigation, exploration, and controller nodes
│   ├── launch/               Navigation and exploration launch files
│   ├── rviz/                 RViz configuration
│   └── maps/                 Maps used by navigation
└── mbot_rosbags/             Recorded SLAM and localization data
```
