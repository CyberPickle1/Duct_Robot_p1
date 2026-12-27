# Duct Robot

A ROS 2 duct robot, developed as an internship project.

> 🚧 **Work in progress:** the workspace structure is in place and the code is being added.

## Repository structure

```text
Duct_Robot_p1/
├── docs/
│   ├── images/                  # Photos, screenshots and diagrams
│   └── media/                   # Demo GIFs
└── src/
    ├── duct_robot/              # Python nodes
    ├── duct_robot_bringup/      # Launch files and parameters
    └── duct_robot_description/  # URDF, meshes and RViz config
```

## Build

With ROS 2 installed and sourced, run from the repository root:

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```
