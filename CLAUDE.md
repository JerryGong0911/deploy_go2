# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is a reinforcement learning deployment system for the Unitree Go2 quadruped robot. This is the **ROS 2** branch: the repository is a colcon source tree laid out like rm_vision (a functional package + a `*_bringup` package) and talks to the robot through `unitree_ros2` messages instead of `unitree_sdk2`. Control logic and models are the same as the `cpp` (SDK2) branch, but the config is ROS 2 parameters instead of the shared `go2.yaml`; the Python implementation lives on the `python` branch.

- `go2_deploy/`: ament_cmake_auto package, executable `go2_deploy_node` (node name `go2_deploy`)
- `go2_depth_camera/`: **Python** (ament_python) perception package: RealSense depth node `realsense_depth_node` (pyrealsense2) publishing the preprocessed policy depth input at 10 Hz. Split: control stays in C++, perception / vision inference is Python
- `go2_deploy_bringup/`: `launch/` + `config/` only (installed to share)

It loads ONNX RL policies (encoder + policy models) and runs CPU inference with ONNX Runtime to control the robot's 12 joint motors.

## Common Commands

### Build (colcon)
Requires ROS 2 (Foxy/Humble) and `unitree_ros2/cyclonedds_ws` built and sourced (provides `unitree_go`, `unitree_api`). ONNX Runtime goes in `go2_deploy/library/thirdparty/onnxruntime` (gitignored) or is passed with `-DORT_DIR=...`.
```bash
mkdir -p ~/go2_ws/src && ln -s /path/to/deploy_go2 ~/go2_ws/src/
cd ~/go2_ws
source /opt/ros/humble/setup.bash
source ~/unitree_ros2/cyclonedds_ws/install/setup.bash
colcon build --symlink-install --packages-up-to go2_deploy_bringup   # --cmake-args -DORT_DIR=...
colcon test --packages-select go2_depth_camera                       # preprocessing pytest
```

### Run
```bash
source ~/go2_ws/install/setup.bash
ros2 launch go2_deploy_bringup go2_bringup.launch.py
```
The launch file reads `config/launch_params.yaml` and sets `RMW_IMPLEMENTATION`, `ROS_DOMAIN_ID` and `CYCLONEDDS_URI` for the node, then passes `real_robot` / `dryrun` as parameters on top of `config/node_params.yaml`. With `ros2 run go2_deploy go2_deploy_node --ros-args --params-file <node_params.yaml> -p real_robot:=false -p dryrun:=false` the DDS environment must be set by hand (e.g. unitree_ros2 `setup.sh` / `setup_local.sh` + `ROS_DOMAIN_ID`). With `--symlink-install` config edits take effect without a rebuild.

### Configuration (`go2_deploy_bringup/config/`)
- `launch_params.yaml` (read by the launch file):
  - `real_robot` (true: real Go2, DDS domain 0 on `network_interface`; false: unitree_mujoco, DDS domain `sim_domain_id` on `lo`)
  - `dryrun`: publish lowcmd to `<lowcmd_topic>_dryrun_<rand>` and skip StandDown/ReleaseMode, so the whole pipeline runs on the real robot without commanding the motors (idea from instinct_onboard)
  - `depth_camera`: start the RealSense depth node (real robot only; the MuJoCo depth camera is not implemented yet, it will live in unitree_mujoco)
  - `deploy_log_level`, `depth_log_level`
- `node_params.yaml` (`/go2_deploy: ros__parameters:`). Every parameter is required — the node throws at startup if one is missing, has the wrong type or the wrong length. Floats must be written as floats (`20.0`, not `20`).
  - Model paths (`policy_path`, `encoder_path`): `package://<pkg>/<path>` or a filesystem path
  - ROS topic names (`lowcmd_topic`, `lowstate_topic`, `joystick_topic`)
  - Motor indices (`leg_joint2motor_idx`), PD gains (`kps`, `kds`), default joint angles (`default_angles`)
  - Observation/action scaling factors, command limits, heading hold
- `node_params.yaml` `/realsense_depth`: stream mode, librealsense filters, preprocessing (crop, out size, interpolation, near/far clip, normalize — currently placeholders, must match training), `depth_topic`, `publish_rate` (10 Hz)

## Architecture

### C++ (`go2_deploy/src/`, `go2_deploy/include/go2_deploy/`)
- `Controller` class (`rclcpp::Node`): Main controller in `controller.cpp`. The SDK2 recurrent threads are wall timers on a 3-thread `MultiThreadedExecutor`: LowCmd writer 2 ms (own callback group), FSM 10 ms + policy 20 ms (shared mutually exclusive group), subscriptions (own group)
- `ApiClient` (`api_client.cpp`): request/response over `/api/<service>/request|response` (sport StandDown, motion_switcher CheckMode/ReleaseMode) on the real robot
- `main.cpp`: plain executable, deliberately not an rclcpp component; replaces rclcpp's SIGINT handler so `Controller::Stop()` can still publish 3 s of damping before `rclcpp::shutdown()`
- `GetCrc()` (`unilities.cpp`): packs the ROS `LowCmd` into the raw Go2 struct before the CRC (ROS message layout differs)
- `Model` class: ONNX Runtime model loading/inference, single-threaded CPU (`model.cpp`)
- `obs_buf.cpp`: Observation history buffer for encoder

### Depth (`go2_depth_camera/`, Python)
- `depth_preprocess.py`: `DepthPreprocessConfig` (field names = ROS parameter names) + `preprocess_depth()`: crop -> invalid (<=0/NaN) = far_clip -> clip -> `cv2.resize` (INTER_AREA / INTER_NEAREST) -> normalize to [0, 1]. numpy + cv2 only, no ROS, so the future MuJoCo camera (in unitree_mujoco) imports the same function.
- `realsense_depth_node.py`: pyrealsense2 pipeline; a capture thread pulls every frame (filters need consecutive frames; pyrealsense2 releases the GIL while waiting/filtering), a 10 Hz timer processes the newest one and publishes `sensor_msgs/Image` 32FC1 on `/camera/depth/processed` (never the same frame twice). Without a camera `pipeline.start()` waits ~15 s, then the node fails. Nothing consumes the depth yet (`num_obs: 42`); a future depth encoder goes here too (Python) and would publish a latent for the C++ controller.
- pyrealsense2 has no rosdep key: on Jetson build librealsense with `-DBUILD_PYTHON_BINDINGS=ON`.

### Components
- `go2_deploy/model/`: ONNX policy (`policy.onnx`) and encoder (`encoder.onnx`), installed to share
- `go2_deploy_bringup/launch/`: `common.py` (launch_params, node_params path, DDS env) + `go2_bringup.launch.py`
- `go2_deploy_bringup/config/`: `launch_params.yaml`, `node_params.yaml`

### Robot Control Flow
1. Receive LowState (motor positions, velocities, IMU data)
2. Compute observation (normalized joint angles, velocities, angular velocity, gravity vector)
3. Pass observation + command through encoder to get latent
4. Pass observation + command + latent through policy to get action
5. Convert action to target joint positions
6. Send LowCmd with target positions and PD gains

## Key Files
- `go2_deploy/src/controller.cpp`: `Controller::Forward()` (observation -> encoder -> policy -> LowCmd)
- `go2_deploy_bringup/launch/go2_bringup.launch.py`: real robot / sim selection
- `go2_deploy_bringup/config/node_params.yaml`: All tunable node parameters

## Dependencies
- ROS 2 + `rmw_cyclonedds_cpp`, `pyrealsense2` + `python3-opencv` + `python3-numpy` (depth), `unitree_ros2` (`unitree_go`, `unitree_api`), ONNX Runtime (prebuilt package in `go2_deploy/library/thirdparty/onnxruntime` or `-DORT_DIR=...`; aarch64 build on Jetson; the .so is installed into `install/go2_deploy/lib`), `nlohmann-json3-dev`
