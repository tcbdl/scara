# scara_ros2_sim

SCARA RRP robot dynamics simulation package for ROS 2. This package provides a C++ simulation node, URDF model generation, RViz visualization launch files, and a Python result plotting tool.

The simulator models a three-joint SCARA robot:

- `joint1`: revolute joint around the Z axis
- `joint2`: revolute joint around the Z axis
- `joint3`: prismatic joint along the negative Z axis

The joint vector is defined as:

```text
q = [q1, q2, q3]
```

where `q1` and `q2` are in radians, and `q3` is in meters. In the simulator, positive `q3` moves the end effector downward along `-Z`.

## Features

- SCARA forward kinematics and linear Jacobian
- Joint-space dynamics model with inertia, Coriolis/centrifugal, and gravity terms
- Cubic polynomial trajectory generation
- Three controller modes:
  - `pd`
  - `computed_torque`
  - `impedance`
- ROS 2 topic publication for actual state, desired state, error, torque, and end-effector state
- URDF generation script
- RViz launch for manual joint control
- RViz launch for controller simulation visualization
- Result plotting script for joint position, velocity, acceleration, and control torque/force

## Package Structure

```text
scara_ros2_sim/
├── CMakeLists.txt
├── package.xml
├── config/
│   └── scara_assignment_parameters.yaml
├── include/scara_ros2_sim/
│   └── scara_sim_node.hpp
├── launch/
│   ├── scara_joint_gui.launch.py
│   └── scara_sim_rviz.launch.py
├── rviz/
│   └── scara.rviz
├── src/
│   ├── main.cpp
│   ├── scara_controllers.cpp
│   ├── scara_dynamics.cpp
│   ├── scara_kinematics.cpp
│   ├── scara_parameters.cpp
│   ├── scara_publish.cpp
│   ├── scara_sim_node_constructor.cpp
│   ├── scara_simulation.cpp
│   └── scara_trajectory.cpp
├── tools/
│   ├── generate_scara_urdf.py
│   └── plot_scara_results.py
└── urdf/
    └── scara.urdf
```

## Dependencies

This package is intended for ROS 2 Jazzy or a compatible ROS 2 distribution.

Required ROS 2 packages:

- `rclcpp`
- `rclpy`
- `sensor_msgs`
- `std_msgs`
- `robot_state_publisher`
- `joint_state_publisher`
- `joint_state_publisher_gui`
- `rviz2`
- `urdf`
- `xacro`

Required system/Python packages:

- Eigen3
- Matplotlib

On Ubuntu, install the common dependencies with:

```bash
sudo apt update
sudo apt install \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-rviz2 \
  ros-jazzy-xacro \
  libeigen3-dev \
  python3-matplotlib
```

If you use a ROS 2 distribution other than Jazzy, replace `jazzy` with your distribution name.

## Build

From the ROS 2 workspace root:

```bash
cd ~/ros2_ws
colcon build --packages-select scara_ros2_sim
source install/setup.bash
```

## Generate URDF

The repository already contains `urdf/scara.urdf`. To regenerate it:

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 run scara_ros2_sim generate_scara_urdf.py
```

Generate a URDF with custom dimensions:

```bash
ros2 run scara_ros2_sim generate_scara_urdf.py \
  --output ~/ros2_ws/src/scara_ros2_sim/urdf/scara.urdf \
  --l1 0.25 \
  --l2 0.25 \
  --l3 0.245
```

## Launch RViz with Manual Joint Control

Use this launch file to inspect the URDF model and manually move the joints with GUI sliders:

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch scara_ros2_sim scara_joint_gui.launch.py
```

This starts:

- `robot_state_publisher`
- `joint_state_publisher_gui`
- `rviz2`

The sliders are provided by `joint_state_publisher_gui`. RViz displays the robot model and TF tree.

## Launch Controller Simulation in RViz

Use this launch file to run the dynamics simulator and visualize the simulated robot motion:

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch scara_ros2_sim scara_sim_rviz.launch.py
```

This starts:

- `scara_sim_node`
- `robot_state_publisher`
- `rviz2`

The simulator publishes `/joint_states`, and `robot_state_publisher` converts those joint states into TF frames for RViz.

## Plot Simulation Results

Start the simulation first:

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch scara_ros2_sim scara_sim_rviz.launch.py
```

Then open a second terminal and record/plot the results:

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 run scara_ros2_sim plot_scara_results.py
```

By default, the script:

- records one sample every 10 `/scara/actual` messages
- records for 10.6 seconds
- writes output to `scara_results/`

Generated files:

```text
scara_results/scara_results.csv
scara_results/scara_results.png
```

Custom example:

```bash
ros2 run scara_ros2_sim plot_scara_results.py \
  --sample-stride 10 \
  --duration 10.6 \
  --output-dir /tmp/scara_results
```

The plot contains:

- joint position
- joint velocity
- joint acceleration
- control torque/force

## Parameters

Simulation parameters are stored in:

```text
config/scara_assignment_parameters.yaml
```

Important parameters:

| Parameter | Description |
| --- | --- |
| `controller_type` | Controller mode. Options: `pd`, `computed_torque`, `impedance` |
| `dt` | Simulation time step in seconds |
| `tm` | Middle trajectory time |
| `tf` | Final trajectory time |
| `q0` | Initial joint position |
| `qmid` | Middle joint position |
| `qf` | Final joint position |
| `kp` | Joint-space proportional gains |
| `kd` | Joint-space derivative gains |
| `kx` | Cartesian impedance stiffness diagonal |
| `bx` | Cartesian impedance damping diagonal |
| `mx` | Cartesian impedance virtual mass diagonal |
| `impedance_qd` | Target joint configuration used to derive the impedance target position |
| `external_task_force` | External Cartesian force used by the impedance controller |
| `external_tau` | External generalized force applied during the configured time window |
| `external_start_time` | External force start time |
| `external_end_time` | External force end time |

Example controller switch:

```yaml
controller_type: "computed_torque"
```

Valid values:

```text
pd
computed_torque
impedance
```

## Published Topics

| Topic | Type | Data |
| --- | --- | --- |
| `/joint_states` | `sensor_msgs/msg/JointState` | Joint positions, velocities, and control efforts |
| `/scara/desired` | `std_msgs/msg/Float64MultiArray` | `[q_des(3), dq_des(3), ddq_des(3)]` |
| `/scara/actual` | `std_msgs/msg/Float64MultiArray` | `[q(3), dq(3), ddq(3)]` |
| `/scara/torque` | `std_msgs/msg/Float64MultiArray` | `[tau(3), tau_ext(3)]` |
| `/scara/end_effector` | `std_msgs/msg/Float64MultiArray` | `[x(3), dx(3)]` |
| `/scara/error` | `std_msgs/msg/Float64MultiArray` | `[q_error(3), dq_error(3)]` |

## Source File Roles

| File | Role |
| --- | --- |
| `src/main.cpp` | ROS 2 node entry point |
| `src/scara_sim_node_constructor.cpp` | Node construction, publishers, timer, main simulation loop |
| `src/scara_parameters.cpp` | Parameter declaration, loading, and validation |
| `src/scara_kinematics.cpp` | Forward kinematics, end-effector position, Jacobian, Jacobian derivative |
| `src/scara_dynamics.cpp` | Inertia matrix, Coriolis/centrifugal terms, gravity vector |
| `src/scara_controllers.cpp` | PD, computed-torque, and impedance controllers |
| `src/scara_trajectory.cpp` | Cubic polynomial trajectory generation |
| `src/scara_simulation.cpp` | External force, acceleration computation, integration, saturation |
| `src/scara_publish.cpp` | ROS 2 topic publication helpers |

## Notes

- The current URDF is intended for visualization in RViz. The C++ simulator contains the dynamics model.
- The `Float64MultiArray` topics use fixed element ordering documented above.
- If RViz opens with no robot visible, check that `Fixed Frame` is set to `base_link`.
- If `ros2 launch` cannot find the package, rebuild and source the workspace:

```bash
cd ~/ros2_ws
colcon build --packages-select scara_ros2_sim
source install/setup.bash
```

## License

Apache-2.0
