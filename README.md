# APEX MoMa — Autonomous Mobile Manipulator Virtual Twin

An industrial-grade **ROS 2 Jazzy + Gazebo Harmonic** virtual twin of an **Autonomous Mobile Manipulator** (differential-drive AMR + 6-DOF UR5e-class arm + eye-in-hand RGB-D camera + parallel-jaw gripper) designed for dynamic factory kitting, vision-guided grasping, and fault-tolerant whole-body autonomy.

Every core robotics algorithm is implemented **from scratch in pure, ROS-independent C++20** (tested with GoogleTest & Google Benchmark via **Bazel 8**), then wrapped cleanly into thin **ROS 2 Jazzy** packages (Nav2 `pluginlib`, MoveIt 2, `ros2_control`, `robot_localization`, and `BehaviorTree.CPP v4`).

---

## System Architecture

```mermaid
flowchart TB
    subgraph CORE["Pure C++20 Robotics Core (Bazel + CMake — Zero ROS Dependencies)"]
        MATH["//core/math\nSE(2), SE(3), Quaternions"]
        CTRL["//core/control\nPID, Pure Pursuit"]
        EST["//core/estimation\n3-State EKF2D"]
        PLAN["//core/planning\nOccupancyGrid2D, A*, DWA, RRT*"]
        KIN["//core/kinematics\n3D FK, Geometric Jacobian,\nDLS IK, Quintic Splines"]
        PERC["//core/perception\nPinhole Camera, RANSAC,\n3D Euclidean Clustering"]
        AUTO["//core/autonomy\nCoordinated Docking,\nGrasp & Battery Monitors"]
    end

    subgraph ROS["ROS 2 Jazzy + Gazebo Harmonic Virtual Twin (Colcon / ament_cmake)"]
        BT["apex_autonomy\nBehaviorTree.CPP v4 Executive\n+ Fault Injection Services"]
        NAV["apex_navigation\nNav2 Stack + Custom C++20\nAStarNav2Planner pluginlib"]
        MAN["apex_manipulation\nMoveIt 2 (OMPL/KDL/SRDF)\n+ Custom DLS IK Node"]
        VIS["apex_perception\nLive 5 Hz RGB-D Tabletop\nDetector & Top-Down Grasp"]
        LOC["apex_localization\nEKF + slam_toolbox + AMCL"]
        SIM["apex_description / apex_control / apex_simulation\nModular Xacro + Gazebo Harmonic + ros2_control (50 Hz)"]
    end

    PLAN --> NAV
    KIN --> MAN
    KIN --> VIS
    PERC --> VIS
    AUTO --> BT
    BT --> NAV
    BT --> VIS
    BT --> MAN
    NAV --> SIM
    MAN --> SIM
    VIS --> SIM
    LOC --> NAV
    SIM --> LOC
```

---

## Measured Benchmark KPIs (`bazel run -c opt //core/benchmarks:kpi_suite_runner`)

All numbers below are real measured results from the compiled C++20 libraries in `//core/*`:

| Subsystem | Benchmark Scenario | Key Metric | Latency (Median) |
| :--- | :--- | :--- | :---: |
| **Estimation (`Ekf2D`)** | 30 randomized 30 s factory loops (gyro bias + slip) | **0.027 m RMSE** vs. 2.101 m odom (**98.7% reduction**) | `< 1 µs / step` |
| **Global Planning (`A*`)** | 30 randomized routes on `280×200` factory costmap | **100% (30/30)** success, centerline-biased | **0.42 ms** |
| **Local Planning (`DWA`)** | 25 randomized obstacle corridors (`r = 0.35 m`) | **0 collisions** (`0.36 m` min clearance) | **23 µs / tick** |
| **6-DOF IK (`DlsIkSolver`)** | 35 randomized 6-DOF targets ($\lambda = 0.05$) | **100% (35/35)** convergence (`< 0.1 mm`) | **4 µs / solve** |
| **6-DOF Planning (`RRT*`)** | 20 obstacle-avoidance trials vs. plain RRT | **2.43 rad** shortcut vs. 2.89 rad RRT (**16% shorter**) | `~25 ms` |
| **3D Perception (`RANSAC`)** | Tabletop + clustering at $\sigma_z = 2\text{ mm}$ depth noise | **0.55 mm** mean 3D centroid error | **0.18 ms / frame** |
| **Whole-Body Autonomy** | 40 Monte Carlo kitting missions (w/ drop & battery faults) | **100% (40/40)** nominal & fault-recovered | End-to-end BT |

---

## Repository Structure

```text
apex_moma/
├── MODULE.bazel                     # Bazel 8 Bzlmod (GoogleTest, Eigen 3.4, Google Benchmark)
├── core/                            # Pure C++20 algorithms (single source of truth for Bazel & CMake)
│   ├── CMakeLists.txt               # Bridges pure C++20 static libs (-fPIC) directly into Colcon
│   ├── math/                        # angles, Pose2D, Transform2D, Vec3D, Quaternion, Transform3D
│   ├── control/                     # PidController (anti-windup), PurePursuitController
│   ├── estimation/                  # Ekf2D (Joseph-form covariance, angle-wrapped innovation)
│   ├── planning/                    # OccupancyGrid2D, A* (Octile), DWA, N-DOF RRT*
│   ├── kinematics/                  # KinematicChain (FK + Jacobian), DlsIkSolver, QuinticTrajectory
│   ├── perception/                  # PinholeCamera, VoxelGrid, RANSAC Plane, Euclidean Clustering
│   ├── autonomy/                    # Coordinated SE(2) Docking, Grasp & Battery Hysteresis Monitors
│   └── benchmarks/                  # Multi-scenario KPI JSON runner & Google Benchmark suite
├── src/                             # Thin ROS 2 Jazzy packages (built with colcon --base-paths src)
│   ├── apex_description/            # Modular Xacro (mobile base, 6-DOF arm, parallel gripper, sensors)
│   ├── apex_control/                # ros2_control (diff_drive, arm & gripper trajectory controllers)
│   ├── apex_simulation/             # Gazebo Harmonic factory.sdf world, gz_bridge, RViz2 configs
│   ├── apex_localization/           # robot_localization EKF, slam_toolbox, AMCL + saved factory map
│   ├── apex_navigation/             # Nav2 stack + custom C++20 AStarNav2Planner pluginlib plugin
│   ├── apex_manipulation/           # MoveIt 2 (SRDF, OMPL, KDL, TOTG) + custom DLS IK demo node
│   ├── apex_perception/             # Live RGB-D tabletop detector + top-down vision grasp executive
│   ├── apex_autonomy/               # BehaviorTree.CPP v4 kitting executive + fault injection services
│   └── apex_benchmarks/             # 6-tab Streamlit + Plotly interactive KPI Dashboard
└── .github/workflows/ci.yml         # Automated Bazel tests, benchmark build, clang-format & ruff CI
```

---

## Quickstart

### 1. Build & Test Pure C++20 Core (Bazel)
```bash
bazel test //core/... --test_output=errors
```

### 2. Build All ROS 2 Jazzy Packages (Colcon)
```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

### 3. Run the Full Autonomous Factory Kitting Mission (3 Terminals + Live Fault Injection)
```bash
# Terminal 1 — Gazebo Harmonic (headless) + 8-DOF Mobile Manipulator + Eye-in-Hand RGB-D + RViz2
ros2 launch apex_simulation sim.launch.py headless:=true enable_camera:=true

# Terminal 2 — AMCL Localization + Nav2 (with custom C++20 AStarNav2Planner plugin)
ros2 launch apex_navigation navigation.launch.py

# Terminal 3 — BehaviorTree.CPP v4 Mission Executive + 3D Perception + Fault Injector
ros2 launch apex_autonomy autonomy.launch.py mission_mode:=full_kitting

# Terminal 4 (Optional) — Inject Live Faults Mid-Mission to Watch Autonomous Recovery!
ros2 service call /fault_injector/drain_battery std_srvs/srv/Trigger {}
ros2 service call /fault_injector/simulate_drop std_srvs/srv/Trigger {}
```

### 4. Standalone Subsystem Demos
```bash
# Interactive MoveIt 2 3D Motion Planning
ros2 launch apex_manipulation moveit.launch.py

# Custom C++20 DLS IK + Quintic Trajectory Pick-and-Place
ros2 run apex_manipulation ik_pick_demo_node --ros-args -p use_sim_time:=true

# Run C++20 Multi-Scenario Benchmarks & Launch the 6-Tab Streamlit KPI Dashboard (http://localhost:8501)
./src/apex_benchmarks/run_benchmarks.sh
```
