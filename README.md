# APEX MoMa — Autonomous Mobile Manipulator Virtual Twin
An industrial-grade ROS 2 Jazzy + Gazebo Harmonic virtual twin of an autonomous mobile manipulator (differential-drive AMR + 6-DOF robotic arm) for dynamic factory kitting and machine tending.
## Tech Stack
- **OS & Middleware:** Ubuntu 24.04 LTS • ROS 2 Jazzy • `ros2_control`
- **Simulation & Visualization:** Gazebo Harmonic • RViz2 • Foxglove Studio
- **Autonomy:** Custom C++ EKF, A\*, DWA, FK/IK/RRT\* + Nav2, MoveIt 2, BehaviorTree.CPP
- **Quality & Benchmarking:** `clang-format`, `ruff`, `pre-commit`, headless sim benchmarks & Streamlit dashboard
## Build
```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
```
