# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is a reinforcement learning deployment system for the Unitree Go2 quadruped robot. This is the **ROS 2** branch: the repository root is an ament_cmake package (`go2_deploy_ros2`) that talks to the robot through `unitree_ros2` messages instead of `unitree_sdk2`. Control logic, config and models are the same as the `cpp` (SDK2) branch; the Python implementation lives on the `python` branch.

It loads ONNX RL policies (encoder + policy models) and runs CPU inference with ONNX Runtime to control the robot's 12 joint motors.

## Common Commands

### Build (colcon)
Requires ROS 2 (Foxy/Humble) and `unitree_ros2/cyclonedds_ws` built and sourced (provides `unitree_go`, `unitree_api`).
```bash
mkdir -p ~/go2_ws/src && ln -s /path/to/deploy_go2 ~/go2_ws/src/
cd ~/go2_ws
source /opt/ros/humble/setup.bash
source ~/unitree_ros2/cyclonedds_ws/install/setup.bash
colcon build --packages-select go2_deploy_ros2   # --cmake-args -DORT_DIR=...
```

### Run
```bash
source ~/go2_ws/install/setup.bash
ros2 launch go2_deploy_ros2 go2_deploy.launch.py            # installed config
ros2 launch go2_deploy_ros2 go2_deploy.launch.py config:=/path/to/go2.yaml
```
The launch file reads `real_robot` from the config and sets `RMW_IMPLEMENTATION`, `ROS_DOMAIN_ID` and `CYCLONEDDS_URI` for the node. `ros2 run go2_deploy_ros2 go2_deploy_ros2 --ros-args -p config_path:=...` also works, but then the DDS environment must be set by hand (e.g. unitree_ros2 `setup.sh` / `setup_local.sh` + `ROS_DOMAIN_ID`). Relative model paths in the config are resolved against the config file's directory. Without `--symlink-install`, edits to `config/` need a rebuild unless `config:=` points at the source file.

### Configuration
Edit `config/go2.yaml` to modify:
- Deployment target: `real_robot` (true: real Go2, DDS domain 0 on `network_interface`; false: unitree_mujoco, DDS domain `sim_domain_id` on `lo`)
- `dryrun`: publish lowcmd to `<lowcmd_topic>_dryrun_<rand>` and skip StandDown/ReleaseMode, so the whole pipeline runs on the real robot without commanding the motors (idea from instinct_onboard)
- Model paths (`policy_path`, `encoder_path`), ROS topic names (`lowcmd_topic`, `lowstate_topic`, `joystick_topic`)
- Motor indices (`leg_joint2motor_idx`)
- PID gains (`kps`, `kds`)
- Default joint angles (`default_angles`)
- Observation/action scaling factors

## Architecture

### C++ (`src/`, `inc/`)
- `Controller` class (`rclcpp::Node`): Main controller in `controller.cpp`. The SDK2 recurrent threads are wall timers on a 3-thread `MultiThreadedExecutor`: LowCmd writer 2 ms (own callback group), FSM 10 ms + policy 20 ms (shared mutually exclusive group), subscriptions (own group)
- `ApiClient` (`api_client.cpp`): request/response over `/api/<service>/request|response` (sport StandDown, motion_switcher CheckMode/ReleaseMode) on the real robot
- `main.cpp`: replaces rclcpp's SIGINT handler so `Controller::Stop()` can still publish 3 s of damping before `rclcpp::shutdown()`
- `GetCrc()` (`unilities.cpp`): packs the ROS `LowCmd` into the raw Go2 struct before the CRC (ROS message layout differs)
- `Model` class: ONNX Runtime model loading/inference, single-threaded CPU (`model.cpp`)
- `obs_buf.cpp`: Observation history buffer for encoder
- Headers in `inc/` directory

### Components
- `config/go2.yaml`: Robot and policy configuration
- `model/`: ONNX policy (`policy.onnx`) and encoder (`encoder.onnx`) models
- `launch/`: `go2_deploy.launch.py`
- `package.xml`, `CMakeLists.txt`: ament_cmake package `go2_deploy_ros2`

### Robot Control Flow
1. Receive LowState (motor positions, velocities, IMU data)
2. Compute observation (normalized joint angles, velocities, angular velocity, gravity vector)
3. Pass observation + command through encoder to get latent
4. Pass observation + command + latent through policy to get action
5. Convert action to target joint positions
6. Send LowCmd with target positions and PD gains

## Key Files
- `src/controller.cpp`: `Controller::Forward()` (observation -> encoder -> policy -> LowCmd)
- `launch/go2_deploy.launch.py`: real robot / sim selection
- `config/go2.yaml`: All tunable parameters

## Dependencies
- ROS 2 + `rmw_cyclonedds_cpp`, `unitree_ros2` (`unitree_go`, `unitree_api`), ONNX Runtime (prebuilt package in `library/thirdparty/onnxruntime` or `-DORT_DIR=...`; aarch64 build on Jetson; the .so is installed into `install/go2_deploy_ros2/lib`), `yaml-cpp`, `nlohmann-json3-dev`
