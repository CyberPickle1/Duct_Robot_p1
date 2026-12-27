<div align="center">

# Duct Robot

**A robot that drives itself through a building's HVAC ducts, simulated with ROS 2 and Gazebo.**

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)
![Gazebo Classic 11](https://img.shields.io/badge/Gazebo-Classic_11-e76624)
![Python](https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white)
![Open3D](https://img.shields.io/badge/Open3D-point_clouds-338ced)

<img src="docs/media/mission.gif" alt="The robot driving through the duct network and reaching 15 targets" width="800">

<sub>The navigation controller driving the full mission in a kinematic simulation (ideal motion, no physics).</sub>

</div>

Ducts collect dust, mould and allergens, and inspecting them by hand is slow and often means closing the area. This project explores a robot that visits every branch of a duct network on its own, as a base for carrying air-quality sensors. It was developed by Joseph Frangieh during a 2025 internship at SensorFusion Innovations (Metz, France).

| | |
|---|---|
| ![The duct network in Gazebo](docs/images/gazebo_duct.png) | ![The robot in the duct, with its depth camera view](docs/images/gazebo_robot.png) |
| The duct network, modelled in Revit from a real HVAC layout | The robot in the duct (wireframe) and its depth camera view |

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

### Getting the point cloud straight

Each cloud is placed in the world using the robot's odometry and the camera's position on the robot. The camera sits 5 cm to the *right* of `base_link`, which is −5 cm in ROS, where y points left. With the sign flipped, each wall shifts by a different amount depending on the robot's heading, so the map smears in every bend:

![Stitched walls in the S-bend with the wrong and the right camera offset](docs/images/skew_fix.png)

Both halves use the same camera data, recorded in Gazebo.

### Avoiding walls

<img src="docs/images/reachable_region.png" alt="Probability region clipped by two walls" width="480" align="right">

The local planner predicts where the robot is likely to end up around the next waypoint: a Gaussian over distance and heading, clipped to what the camera can see. If the robot's footprint would touch a wall there, it tries nearby positions and picks the cheapest:

```text
cost = (1.2·turn + 3.0·risk + 1.0·shift) · (1 − p)
```

where `risk` grows as walls get closer and `p` is the probability of ending up at that point. When a shift is expensive, the next waypoints that collide are moved along with it.

<br clear="right">

## Getting started

You need Ubuntu 22.04 with ROS 2 Humble and Gazebo Classic 11. From the repository root:

```bash
rosdep install --from-paths src --ignore-src -r -y
pip install -r requirements.txt
colcon build --symlink-install
source install/setup.bash
```

Start Gazebo, RViz and the full mission:

```bash
ros2 launch duct_robot_bringup simulation.launch.py
```

| Argument | Default | |
|---|---|---|
| `gui` | `true` | Gazebo window |
| `rviz` | `true` | RViz with the route, map and walls |
| `navigate` | `true` | start the mission; `false` leaves the robot waiting for `/cmd_vel` |

![RViz during the mission](docs/images/rviz.png)

RViz shows the route (blue), the stitched map (grey), the detected walls (orange) and the robot (red).

`navigation.launch.py` starts only the navigator, for use with another simulator or a real robot. Speeds and tolerances are in [`navigator.yaml`](src/duct_robot_bringup/config/navigator.yaml).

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

## Known limitations

- The included duct mesh is a coarse one, made of 10 cm blocks. Six of the 15 targets are in branches that come out only about 10 cm wide, too narrow for the 16 cm wide robot, so the full mission cannot be completed with it yet.
- In Gazebo, the robot can get stuck turning into branches about 20 cm wide, and can tip over if a wheel is pressed against a wall.

## Repository structure

```text
├── docs/                        # Images and demo GIFs
└── src/
    ├── duct_robot/              # Navigation code and tests
    ├── duct_robot_bringup/      # Launch files, parameters, map and route
    └── duct_robot_description/  # Robot, duct model, Gazebo world, RViz view
```

## Credits

- Robot model based on [four_wheeled_robot](https://github.com/MickySukmana/four_wheeled_robot) by Micky Sukmana (BSD), with a heavier chassis, corrected wheel directions and an added depth camera.
