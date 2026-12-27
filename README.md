<div align="center">

# Duct Robot

**Autonomous navigation for a small robot inside a building's ventilation ducts, built with ROS 2.**

![ROS 2](https://img.shields.io/badge/ROS_2-22314E?logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white)
![Open3D](https://img.shields.io/badge/Open3D-point_clouds-338ced)

<img src="docs/media/mission.gif" alt="The robot driving through the duct network and reaching 15 targets" width="800">

<sub>The navigation controller driving the full mission in a kinematic simulation (ideal motion, no physics).</sub>

</div>

> 🚧 The simulation world, robot model and photos are still being added.

## What it does

- **Maps the ducts from CAD:** turns the 3D duct mesh into a 5 cm occupancy grid.
- **Plans the whole mission:** A* visits every target, nearest first, and stays near the duct centreline. The planner also supports several floors linked by vertical shafts.
- **Sees the walls:** depth-camera clouds are merged into a rolling 3D map and the duct walls are extracted, on the GPU when CUDA is available.
- **Avoids them:** waypoints that would bring the robot too close to a wall are shifted to a safer spot.
- **Gets out of dead ends:** in ducts too narrow to turn around in, the robot reverses out.

## The mission

A 255 m route through 15 targets:

<img src="docs/images/route_map.png" alt="Map of the duct network with the route and the 15 numbered targets">

## How it works

```mermaid
flowchart LR
    subgraph offline [Offline]
        mesh[Duct mesh] --> map[Occupancy grid] --> astar[A* route planner]
        mission[mission.yaml] --> astar
    end
    subgraph online [navigator node]
        controller[Waypoint controller]
        mapper[Wall mapper] --> local[Local planner]
        local -- shifted waypoints --> controller
    end
    astar -- route --> controller
    odom([/odom]) --> controller
    odom --> mapper
    camera([depth camera]) --> mapper
    controller --> cmd([/cmd_vel])
```

| Module | Role |
|---|---|
| [`duct_map.py`](src/duct_robot/duct_robot/duct_map.py) | Mesh to occupancy grid, centreline and duct width |
| [`route_planner.py`](src/duct_robot/duct_robot/route_planner.py) | Multi-floor, multi-target A* |
| [`wall_mapper.py`](src/duct_robot/duct_robot/wall_mapper.py) | Point cloud filtering, stitching and wall extraction |
| [`local_planner.py`](src/duct_robot/duct_robot/local_planner.py) | Shifts waypoints away from walls |
| [`waypoint_controller.py`](src/duct_robot/duct_robot/waypoint_controller.py) | Turn-then-drive control and dead-end reversing |
| [`navigator.py`](src/duct_robot/duct_robot/navigator.py) | ROS 2 node that ties it together |
| [`odom_tf_broadcaster.py`](src/duct_robot/duct_robot/odom_tf_broadcaster.py) | Publishes `odom` → `base_link` |

## Getting started

From the repository root, with ROS 2 installed and sourced:

```bash
rosdep install --from-paths src --ignore-src -r -y
pip install -r requirements.txt
colcon build --symlink-install
source install/setup.bash
```

Start navigation, with a simulator or robot providing the input topics below:

```bash
ros2 launch duct_robot_bringup navigation.launch.py
```

Add `use_sim_time:=false` on a real robot. Speeds and tolerances are in [`navigator.yaml`](src/duct_robot_bringup/config/navigator.yaml).

### Topics

| Topic | Type | Direction |
|---|---|---|
| `/odom` | `nav_msgs/Odometry` | in |
| `/camera/depth_camera_sensor/points` | `sensor_msgs/PointCloud2` | in |
| `/cmd_vel` | `geometry_msgs/Twist` | out |
| `/planned_path` | `nav_msgs/Path` | out |
| `/clean_point_cloud`, `/stitched_point_cloud`, `/wall_point_cloud` | `sensor_msgs/PointCloud2` | out |
| `/robot_pose_marker`, `/better_targets_markers` | `visualization_msgs/MarkerArray` | out |

### Plan a new route

Edit the start and targets in [`mission.yaml`](src/duct_robot_bringup/config/mission.yaml), then:

```bash
ros2 run duct_robot plan_route src/duct_robot_bringup/config/mission.yaml \
    --map src/duct_robot_bringup/maps/cleanduct3.npz \
    --route src/duct_robot_bringup/maps/cleanduct3_route.npz
```

Add `--mesh <file.stl>` to rebuild the map from a duct mesh first.

### Tests

```bash
python3 -m pytest src/duct_robot/test
```

## Repository structure

```text
├── docs/                        # Images and demo GIFs
└── src/
    ├── duct_robot/              # Navigation code and tests
    ├── duct_robot_bringup/      # Launch file, parameters, map and route
    └── duct_robot_description/  # Duct model, and later the robot model
```
