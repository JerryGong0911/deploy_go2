# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is a reinforcement learning deployment system for the Unitree Go2 quadruped robot. This is the **C++** branch: the implementation lives at the repository root, split into `inference/` (controller + ONNX inference) and `perception/` (depth image processing + the RealSense publisher), built by one top-level `CMakeLists.txt`. (The Python implementation lives on the `python` branch.)

It loads ONNX RL policies (encoder + policy models) and runs CPU inference with ONNX Runtime to control the robot's 12 joint motors.

## Common Commands

### C++ Build
```bash
mkdir -p build && cd build
cmake ..
make -j$(nproc)
```

The C++ binary will be at `build/go2_deploy_cpp`. Run it from `build/`: config and model paths are relative to that directory (`../config/go2.yaml`, `../inference/model/`).

With `depth.enable: true`, the depth input arrives already processed on `depth.topic`; the image is processed where it is produced:
- Real robot: `build/go2_depth_pub_real` (built if librealsense2 is installed), started alongside `go2_deploy_cpp` from `build/`; waits for the camera and reconnects after unplugging
- Simulation: unitree_mujoco (`simulate_python/depth_publisher.py`, enabled by `DEPTH_PUBLISH` in its `config.py`) processes its own depth render and publishes it. It is configured independently (`DEPTH_TOPIC`, `DEPTH_OUT_HEIGHT/WIDTH`, `DEPTH_HFOV`, `DEPTH_NEAR/FAR_CLIP`, `DEPTH_BLUR_SIGMA` in its `config.py`; render size `DEPTH_WIDTH/HEIGHT` 640x480 and the camera `fovy` in `go2.xml`), which must match `depth.topic/height/width/hfov/near_clip/far_clip/blur_sigma` here; its numpy `DepthProcessor` must stay bit-identical to the sim path of `perception/DepthProcessor` (same float32 op order) -- change both together

### Configuration
Edit `config/go2.yaml` to modify:
- Deployment target: `real_robot` (true: real Go2, DDS domain 0 on `network_interface`; false: unitree_mujoco, DDS domain `sim_domain_id` on `lo`)
- Model paths (`policy_path`, `encoder_path`)
- Motor indices (`leg_joint2motor_idx`)
- PID gains (`kps`, `kds`)
- Default joint angles (`default_angles`)
- Observation/action scaling factors
- `depth`: depth input (enable, topic, which network takes it, shared preprocessing) with `depth.real` settings for the RealSense publisher (hole fill / denoise, camera: 640x480, 4:3); simulation depth settings live in unitree_mujoco. Real robot waits for the first frame; simulation feeds zeros until one arrives
- `safety`: watchdog timeouts (`state_timeout`: LowState age, `cmd_timeout`: control-loop command age) that switch to damping latched like R2 (recover with L2, then L1+A), and `exit_damp_time` of damping on Ctrl+C / SIGTERM
- `obs_history_len`: observation frames stacked as encoder input (5 for the MLP encoder, typically 1 for a GRU encoder); checked against the encoder input size at startup

## Architecture

### Inference (`inference/{src,inc}`) -> `go2_deploy_cpp`
- `Controller` (`controller.cpp`): orchestration only -- DDS lowcmd / lowstate / joystick, threads (low_cmd_write 500 Hz: resend + command watchdog; low_ctrl 50 Hz: gamepad state machine, LowState watchdog, velocity command with heading hold / lateral lock, `PolicyRunner` every step in shadow mode, command of the active mode; status 5 Hz: every 5 s loop period / step time and depth capture -> network age (from the message stamp), plus the velocity command line with `print_cmd`); threads are stopped and joined in the destructor
- `PolicyRunner` (`policy_runner.cpp`): the networks in action space -- observation, history (`obs_buf.cpp`), encoder, policy, last-action feedback; checks model inputs against the config at startup
- `DepthInput` (`depth_input.cpp`): subscribes to `depth.topic` and only checks the size of the already processed depth (no image processing in this process; does not link `go2_perception`); warns if the message `frame_id` (`sim` / `real`) does not match `real_robot`; holds the input refreshed every `depth.update_interval` steps
- `LegCmd` (`leg_cmd.cpp`): joint space -- leg joint <-> motor slot mapping, action <-> joint target, and the stand / damp / move-to-default (2 s interpolation) commands
- `MotionService` (`motion_service.cpp`): real robot only, releases the built-in sport / motion-switcher controller at startup
- Uses Unitree SDK2 with C++ bindings
- `Model` class: ONNX Runtime model loading/inference, single-threaded CPU (`model.cpp`). Signature is M data inputs + S state inputs -> 1 + S outputs (S = #outputs - 1), e.g. MLP `(obs)->(out)`, GRU `(obs, h_in)->(out, h_out)`, depth+GRU `(obs, depth, h_in)->(out, h_out)`; states are kept inside `Model`, zero-initialised, and reset with `ResetStates()`

### Perception (`perception/{src,inc,tools}`) -> `go2_perception` + `go2_depth_pub_real`
- `DepthProcessor` (`depth_processor.cpp`): depth image -> network input: nearest-neighbour sample at the training camera rays (only sampled pixels are scaled to meters; the real publisher passes raw Z16 + the librealsense depth units) -> [filter] -> clip -> normalize -> 3x3 Gaussian blur (`depth.blur_sigma`, reflect-101, as training's `gaussian_blur3x3`). The training camera (`learn/legged_gym` warp camera, `cfg.sensor`) is a pinhole with square pixels and horizontal FOV `depth.hfov`; with the source intrinsics (`SetCamera`, from librealsense on the robot) each output pixel takes the source pixel nearest to its ray, so FOV and principal point match training (the source FOV must cover it, else error). `depth_scale` comes from `depth.real`; hfov/clip/size/blur must match training
- `DepthFilter` (`depth_filter.cpp`): real robot only, RealSense cleanup on the sampled image (hole fill, median, optional temporal EMA)
- `depth_publisher.cpp` (`depth_pub::Publisher`): process + publish, reports rate / processing time / capture -> publish latency every 5 s; message is `unitree_go::msg::dds_::HeightMap_` used as a 2D float grid (`depth.width` x `depth.height`, normalized [0, 1], `frame_id` = `sim` | `real`)
- `tools/depth_pub_real.cpp`: RealSense publisher main; stamp = frame capture time on the host clock (librealsense global / system time domain)

### Components
- `config/go2.yaml`: Robot and policy configuration
- `inference/model/`: ONNX policy (`policy.onnx`) and encoder (`encoder.onnx`) models, exported from the TorchScript `.pt` files

### Robot Control Flow
1. Receive LowState (motor positions, velocities, IMU data)
2. Compute observation (normalized joint angles, velocities, angular velocity, gravity vector)
3. Pass observation history (+ depth if `depth.target: encoder`) through encoder to get latent
4. Pass observation + command + latent (+ depth if `depth.target: policy`) through policy to get action
5. Convert action to target joint positions
6. Send LowCmd with target positions and PD gains

## Key Files
- `inference/src/controller.cpp`: `Controller::LowCtrlHandler()` / `Forward()` control step
- `inference/src/policy_runner.cpp`: observation layout and network inputs
- `config/go2.yaml`: All tunable parameters

## Dependencies
- C++: `unitree_sdk2`, ONNX Runtime 1.22.0 (prebuilt packages in `library/thirdparty/onnxruntime/{x86_64,aarch64}`, chosen by CMake from `CMAKE_SYSTEM_PROCESSOR`; override with `-DORT_DIR=...`), `yaml-cpp`, `iceoryx`, `ddscxx`
