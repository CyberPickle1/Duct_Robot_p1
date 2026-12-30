<div align="center">

# Duct Robot

**An autonomous robot that inspects a building's ventilation ducts, simulated in ROS 2 and Gazebo.**

[![Build and test](https://github.com/CyberPickle1/Duct_Robot_p1/actions/workflows/build.yml/badge.svg)](https://github.com/CyberPickle1/Duct_Robot_p1/actions/workflows/build.yml)
![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)
![Gazebo Classic 11](https://img.shields.io/badge/Gazebo-Classic_11-e76624)
![Python](https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white)
[![MIT license](https://img.shields.io/badge/license-MIT-338ced)](LICENSE)

<img src="docs/media/mission.gif" alt="The robot driving through the duct network and reaching its targets" width="900">

<sub>The full mission, recorded in Gazebo with physics: 15 targets, 248 m driven in 11 minutes. Shown at about 50× speed. The animations were recorded before the sensor noise and the Kalman filter were added.</sub>

</div>

Ducts collect dust, mould and allergens, and inspecting them by hand is slow and often means closing the area. This robot starts from a 3D model of the duct network, plans a route to 15 targets across its branches, and drives it using a depth camera to keep clear of the walls. It is meant as a base for carrying air-quality sensors.

I designed it during a 2025 internship at SensorFusion Innovations in Metz, France: the duct model, route planning, wall mapping, local planner and dead-end handling. I later reworked it with AI assistance: restructured code, a new line-following controller, planner and camera-offset fixes, robot physics, sensor noise and an extended Kalman filter, tests, CI, this README and its animations. The results below are from the reworked version, in simulation.

## Highlights

- **CAD to route:** turns the duct mesh into a 2.5 cm occupancy grid, then plans a 255 m route through 15 targets with A*.
- **3D wall mapping:** stitches depth-camera clouds into a rolling 3D map and extracts the walls, on the GPU when CUDA is available.
- **Localization:** an extended Kalman filter fuses noisy wheel speeds, a noisy IMU and the duct walls, so the robot never uses the simulator's true position.
- **Collision avoidance:** checks the robot's footprint against the walls it sees and moves waypoints it could not reach without touching one.
- **Dead ends:** many branches are 25 cm wide and the robot is 16 × 22 cm, so it cannot turn around. It detects this from the map and drives in reverse instead.

<img src="docs/media/dead_end.gif" alt="The robot driving through a bend, reaching the end of a narrow branch and reversing out" width="900">

<sub>Through the S-bend and into the first branch, 25 cm wide, where the robot reverses out. Orange: walls seen by the depth camera. Blue: the path driven. Rendered from data recorded in Gazebo, shown at 3× speed.</sub>

## Results

Three full missions in Gazebo, with physics, noisy wheels and IMU, and the robot steered only by its own position estimate. The errors are measured against the simulator's true position:

| | |
|---|---|
| Targets reached | **15 of 15** in all three runs |
| Distance driven | **248 m** in 11 min 16 s to 11 min 32 s |
| Position error | median **0.6 to 0.9 cm**; 95% of the time below 3.2 to 4.1 cm; largest 21 cm |
| Heading error | median below 0.1°, largest 1.6° |
| Wall points seen by the camera | 95% within **1.7 to 2.2 cm** of the duct model |
| Slopes climbed | up to 23° |

## How it works

```mermaid
flowchart LR
    subgraph offline [Before the mission]
        mesh[Duct mesh] --> map[Occupancy grid] --> astar[A* route planner]
        mission[Targets] --> astar
    end
    subgraph online [During the mission]
        ekf[EKF localization]
        controller[Waypoint controller]
        mapper[Wall mapper] --> local[Local planner]
        local -- shifted waypoints --> controller
    end
    astar -- route --> controller
    wheels([Wheel speeds]) --> ekf
    imu([IMU]) --> ekf
    camera([Depth camera]) --> ekf
    ekf -- pose --> controller
    ekf -- pose --> mapper
    camera --> mapper
    controller --> cmd([Wheel commands])
```

### 1. Planning the route

<img src="docs/images/route_map.png" alt="Map of the duct network with the route and the 15 numbered targets" width="900">

The mesh is projected onto a grid and reduced to its centreline. A* gives centreline cells a lower cost, so the route stays at least 10 cm from the walls almost everywhere, and targets are visited nearest first. The planner also supports several floors connected by shafts. → [`duct_map.py`](src/duct_robot/duct_robot/duct_map.py), [`route_planner.py`](src/duct_robot/duct_robot/route_planner.py)

### 2. Knowing where it is

The robot works out its position from noisy sensors with an extended Kalman filter:

- **Wheels:** the speed of each wheel, with 2 cm/s of Gaussian noise. They give the distance driven. In turns the tyres skid and the wheels report almost twice the real turn rate, so they only correct the gyro when driving nearly straight.
- **IMU:** the gyro gives the heading and tilt, and the accelerometer the direction of gravity. Both have Gaussian noise and a slowly drifting bias, which the filter estimates while the robot waits for two seconds at the start.
- **Walls:** wheels and IMU alone drift. Ten times a second at most, the filter compares wall points from the depth camera with the duct model and corrects the position, heading and tilt.

<img src="docs/images/localization_error.png" alt="Position error over the mission with wheels only, with wheels and IMU, and with the walls added" width="900">

<sub>One full mission in Gazebo, replayed through the filter with three sets of sensors. Each point is the largest error within half a metre of driving. With the walls, the median error is 0.5 cm and the peak 24 cm.</sub>

A straight duct looks the same everywhere, so the walls cannot show how far along it the robot is. That error usually grows by a few centimetres, and at worst reached about 20 cm, until the next bend or junction corrects it. Sideways, which is what keeps the robot off the walls, the median error is 0.1 to 0.2 cm and the largest was 14 cm. → [`ekf.py`](src/duct_robot/duct_robot/ekf.py), [`localization.py`](src/duct_robot/duct_robot/localization.py), [`wall_map.py`](src/duct_robot/duct_robot/wall_map.py)

### 3. Seeing the walls

Each depth cloud is placed in the world using the estimated pose and the camera's position on the robot, then merged and filtered with Open3D. This only works if the geometry is exact. The camera sits 5 cm to the right of the robot's origin, and flipping the sign of that offset puts wall points up to 10 cm off and smears them in every bend. With the right offset and exact odometry, 95% of them are within 0.6 cm of the real duct:

<img src="docs/images/skew_fix.png" alt="Stitched walls in the S-bend with the wrong and the right camera offset" width="900">

<sub>Same recorded camera data, before and after correcting the offset. Grey: the duct walls.</sub>

→ [`wall_mapper.py`](src/duct_robot/duct_robot/wall_mapper.py)

### 4. Avoiding them

<img src="docs/images/reachable_region.png" alt="Region where the robot is likely to end up, coloured by probability and clipped by two walls" width="430" align="right">

The local planner models where the robot is likely to end up around the next waypoint as a Gaussian over distance and heading, clipped to what the camera can see. The figure shows this region in an early test from the internship, with a wide angle and a sloping wall. The planner scores shifts around those positions and picks the cheapest one that is clear of the walls:

```text
cost = (1.2·turn + 3.0·risk + 1.0·shift) · (1 − p)
```

`risk` grows as walls get closer, and `p` is the probability of ending up at that point. If the robot would touch a wall at the planned waypoint, the waypoint moves sideways, by at most 5 cm. This works in both driving directions. The planned route is already centred, so on this map it is a safety net.

→ [`local_planner.py`](src/duct_robot/duct_robot/local_planner.py)

<br clear="right">

### 5. Driving

The controller follows the line between waypoints, correcting small errors while driving and turning on the spot for sharp corners. Where the duct is too narrow to turn around, it drives with whichever end already faces the route, so it backs out of dead ends. → [`waypoint_controller.py`](src/duct_robot/duct_robot/waypoint_controller.py), [`navigator.py`](src/duct_robot/duct_robot/navigator.py)

## The simulation

| | |
|---|---|
| ![The duct network in Gazebo](docs/images/gazebo_duct.png) | ![The robot in the duct, with its depth camera view](docs/images/gazebo_robot.png) |
| The duct network in Gazebo, modelled in Revit from a real HVAC layout and prepared in Blender | The robot in the duct (wireframe) with its depth camera view |

<p align="center">
  <img src="docs/media/gazebo_reversing.gif" width="420" alt="Gazebo recording of the robot reaching the end of a branch and reversing out">
  <br>
  <sub>Original Gazebo recording from the internship, sped up: into a branch, then out in reverse.</sub>
</p>

## Run it

You need Ubuntu 22.04 with ROS 2 Humble. From the repository root:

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

Add `gui:=false` to run without the Gazebo window, `rviz:=false` without RViz, `use_walls:=false` to see the position drift without the wall corrections, or `navigate:=false` to drive the robot yourself through `/cmd_vel`. Speeds and tolerances are in [`navigator.yaml`](src/duct_robot_bringup/config/navigator.yaml), the wheel noise and filter settings in [`localization.yaml`](src/duct_robot_bringup/config/localization.yaml), and the IMU noise in [`gazebo.xacro`](src/duct_robot_description/urdf/gazebo.xacro).

<details>
<summary><b>Plan a new route</b></summary>

<br>

Edit the start and targets in [`mission.yaml`](src/duct_robot_bringup/config/mission.yaml), then:

```bash
ros2 run duct_robot plan_route src/duct_robot_bringup/config/mission.yaml \
    --map src/duct_robot_bringup/maps/cleanduct3.npz \
    --route src/duct_robot_bringup/maps/cleanduct3_route.npz
```

Add `--mesh <file.stl>` to rebuild the map from a duct mesh first, and then rebuild the walls used for localization with `ros2 run duct_robot build_wall_map <file.stl> --map <map.npz> --output <walls.npz>`. If you change the start, launch the simulation with its position in metres, for example `x:=7.8 y:=-1.03`.

</details>

<details>
<summary><b>ROS topics</b></summary>

<br>

| Topic | Type | Use |
|---|---|---|
| `/wheel/odom` | `nav_msgs/Odometry` | noisy wheel odometry, read by the filter |
| `/imu` | `sensor_msgs/Imu` | read by the filter |
| `/camera/depth_camera_sensor/points` | `sensor_msgs/PointCloud2` | read by the filter and the navigator |
| `/odom` | `nav_msgs/Odometry` | estimated pose, written by the filter and read by the navigator |
| `/ground_truth/odom` | `nav_msgs/Odometry` | true pose, only for measuring the error |
| `/cmd_vel` | `geometry_msgs/Twist` | written by the navigator |
| `/planned_path` | `nav_msgs/Path` | written by the navigator |
| `/clean_point_cloud`, `/stitched_point_cloud`, `/wall_point_cloud` | `sensor_msgs/PointCloud2` | written by the navigator |
| `/robot_pose_marker`, `/better_targets_markers` | `visualization_msgs/MarkerArray` | written by the navigator |

</details>

<details>
<summary><b>Repository structure</b></summary>

<br>

```text
├── docs/                        # Images and animations
└── src/
    ├── duct_robot/              # Navigation code and tests
    ├── duct_robot_bringup/      # Launch files, parameters, map and route
    └── duct_robot_description/  # Robot, duct model, Gazebo world, RViz view
```

Run the tests with `python3 -m pytest src/duct_robot/test`.

</details>

## Limitations and next steps

- The wheels and the IMU are noisy, but the simulated depth camera is not. A real one would be, above all on shiny sheet metal.
- The filter needs the start position and an accurate duct model. If the wheels spin while the robot is stuck, it can lose its position.
- Nothing measures the height, so the estimated height drifts, by 30 to 77 cm in the three runs. Navigation only uses heights relative to the robot.
- The route assumes the duct model is accurate; the camera corrects for walls, not for a changed layout.
- In the narrowest branches there are only 4 cm on each side, and the robot occasionally brushes a wall. Before the filter was added, it clipped the same corner in reverse in two of three full runs and tipped onto two wheels for half a second. With a first, less accurate version of the filter it once flipped over in a narrow branch. It did not tip in the three runs above, but three runs do not prove that it cannot.
- Next: carry air-quality sensors and turn the readings into a report per branch.

## Credits and license

By Joseph Frangieh, under the [MIT license](LICENSE). The robot model is adapted from [four_wheeled_robot](https://github.com/MickySukmana/four_wheeled_robot) by Micky Sukmana under its own BSD license ([notice](src/duct_robot_description/NOTICE.md)).
