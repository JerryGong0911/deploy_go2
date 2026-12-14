# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is a reinforcement learning deployment system for the Unitree Go2 quadruped robot. This is the **C++** branch: the implementation lives at the repository root, split into `inference/` (controller + ONNX inference), `perception/` (depth image processing + the RealSense publisher) and `debug/` (Foxglove bridge); each has its own `config/` with the YAML of its executable (self-contained; values shared between them must be kept equal by hand). The top-level `CMakeLists.txt` holds the shared settings / dependencies and adds one `CMakeLists.txt` per directory; prebuilt packages from `library/thirdparty` are found by `cmake/onnxruntime.cmake` / `cmake/foxglove.cmake` (architecture from `cmake/thirdparty.cmake`) where they are used. All executables are written to `build/`. (The Python implementation lives on the `python` branch.)

It loads ONNX RL policies (encoder + policy models) and runs CPU inference with ONNX Runtime to control the robot's 12 joint motors.

## Common Commands

### C++ Build
```bash
mkdir -p build && cd build
cmake ..
make -j$(nproc)
```

Release by default (`cmake .. -DCMAKE_BUILD_TYPE=Debug` for debugging). The C++ binary will be at `build/go2_deploy_cpp`. Run it from `build/`: config and model paths are relative to that directory (`../inference/config/go2.yaml`, `../inference/model/`).

With `depth.enable: true`, the depth input arrives already processed on `depth.topic`; the image is processed where it is produced:
- Real robot: `build/go2_depth_pub_real` (built if OpenCV and librealsense2 are installed), started alongside `go2_deploy_cpp` from `build/`, configured by `perception/config/depth_config.yaml`; waits for the camera and reconnects after unplugging
- Simulation: unitree_mujoco (`simulate_python/depth/depth_publisher.py`, enabled by `DEPTH_PUBLISH` in `simulate_python/depth/config.py`) processes its own depth render and publishes it. It is configured independently (`DEPTH_TOPIC`, `DEPTH_OUT_HEIGHT/WIDTH`, `DEPTH_HFOV`, `DEPTH_NEAR/FAR_CLIP`, `DEPTH_BLUR_SIGMA` in `simulate_python/depth/config.py`; render size `DEPTH_WIDTH/HEIGHT` 848x480 there and the camera `fovy` in `go2.xml`), which must match `depth.topic/height/width/hfov/near_clip/far_clip/blur_sigma` in `perception/config/depth_config.yaml` (and `depth.topic/height/width` in `inference/config/go2.yaml`); its numpy `DepthProcessor` (crop + `cv2.resize`) must stay bit-identical to the sim path of `perception/DepthProcessor` (same crop, same float32 op order) -- change both together

Debugging: `build/go2_foxglove_bridge [config]` (built like `go2_depth_pub_real`: when the Foxglove SDK package is found, else skipped; `-DBUILD_DEBUG_TOOLS=OFF` turns it off; default config `../debug/config/foxglove_config.yaml`) forwards DDS topics to Foxglove (app: Open connection -> Foxglove WebSocket -> `ws://<host>:8765`) and / or records MCAP. Subscribe only, so it can run next to `go2_deploy_cpp` on the robot or on a machine wired to it.

### Configuration
Edit `inference/config/go2.yaml` (`go2_deploy_cpp`) to modify:
- Deployment target: `real_robot` (true: real Go2, DDS domain 0 on `network_interface`; false: unitree_mujoco, DDS domain `sim_domain_id` on `lo`)
- Model paths (`policy_path`, `encoder_path`)
- Motor indices (`leg_joint2motor_idx`)
- PID gains (`kps`, `kds`)
- Default joint angles (`default_angles`)
- Observation/action scaling factors
- `depth`: depth input (enable, topic, which network takes it, update interval, timeout, zero input, size). Real robot waits for the first frame; simulation feeds zeros until one arrives. A blind camera is handled by `go2_depth_pub_real` (`depth.real.blind`), not here
- `safety`: watchdog timeouts (`state_timeout`: LowState age, `cmd_timeout`: control-loop command age) that switch to damping latched like R2 (recover with L2, then L1+A), and `exit_damp_time` of damping on Ctrl+C / SIGTERM
- `obs_history_len`: observation frames stacked as encoder input (5 for the MLP encoder, typically 1 for a GRU encoder); checked against the encoder input size at startup

Edit `perception/config/depth_config.yaml` for `go2_depth_pub_real` (its own `real_robot` / `network_interface` / `sim_domain_id`, same selection as `go2.yaml`, so it can be tested on its own): `depth` with the shared preprocessing (topic, size, hfov, clip, blur; must match training, unitree_mujoco's `DEPTH_*` and `go2.yaml` `depth.topic/height/width`) plus `depth.real` (`blind`: raw-image blind check, `enable` / `enter_ratio` / `exit_ratio` / `enter_time` / `exit_time`; `rs_filters`: librealsense disparity / spatial / temporal / hole filling on the full image before sampling, realsense-ros order; camera: 848x480; the training FOV is cropped from the full image, so `depth.hfov` must fit, about 72.5 deg max; optional sensor options `visual_preset` / `emitter_enabled` / `laser_power`, written at every camera start, null = leave the camera as it is; `topic_prefix` of the pipeline topics (default `rt/depth`, must match the bridge's `depth_prefix`); `debug`: `enable` / `hz` / `preview_width` of the debug node); simulation depth settings live in unitree_mujoco. All parameters are read once at startup, never changed at runtime (tuning = edit the YAML + restart)

Edit `debug/config/foxglove_config.yaml` for `go2_foxglove_bridge` (keys mirror unitree_mujoco's `visualize_debug/config.py` `FOXGLOVE_*`): its own `real_robot` / `network_interface` / `sim_domain_id` (set independently of `go2.yaml`, the bridge may run on another machine), the DDS topic names, `host` / `port` (default `127.0.0.1:8765`; this bridge serves the simulation too, so unitree_mujoco's own bridge, `USE_FOXGLOVE`, stays off: it would take the same port), `state_hz`, `mcap_path` ("" = off, strftime), `lowcmd` / `lowcmd_hz`, `joystick`, `depth_processed` / `depth_frame_id`, `depth_prefix` / `depth_info` / `depth_debug` (go2_depth_pub_real pipeline topics; subscribing the debug images wakes its debug node)

## Architecture

### Inference (`inference/{src,inc}`) -> `go2_deploy_cpp`
- `Controller` (`controller.cpp`): orchestration only -- DDS lowcmd / lowstate / joystick, threads (low_cmd_write 500 Hz: resend + command watchdog; low_ctrl 50 Hz: gamepad state machine, LowState watchdog, velocity command with vx / vy dead zone (`cmd_dead_zone`), heading hold / lateral lock, `PolicyRunner` every step in shadow mode, command of the active mode; status 5 Hz: every 5 s loop period / step time and depth capture -> network age (from the message stamp), plus the velocity command line with `print_cmd`); threads are stopped and joined in the destructor
- `PolicyRunner` (`policy_runner.cpp`): the networks in action space -- observation, history (`obs_buf.cpp`), encoder, policy, last-action feedback; checks model inputs against the config at startup
- `DepthInput` (`depth_input.cpp`): subscribes to `depth.topic` and only checks the size of the already processed depth (no image processing in this process; shares no code with `perception/`); warns if the message `frame_id` (`sim` / `real`) does not match `real_robot`; holds the input refreshed every `depth.update_interval` steps
- `LegCmd` (`leg_cmd.cpp`): joint space -- leg joint <-> motor slot mapping, action <-> joint target, and the stand / damp / move-to-default (2 s interpolation) commands
- `MotionService` (`motion_service.cpp`): real robot only, releases the built-in sport / motion-switcher controller at startup
- Uses Unitree SDK2 with C++ bindings
- `Model` class: ONNX Runtime model loading/inference, single-threaded CPU (`model.cpp`). Signature is M data inputs + S state inputs -> 1 + S outputs (S = #outputs - 1), e.g. MLP `(obs)->(out)`, GRU `(obs, h_in)->(out, h_out)`, depth+GRU `(obs, depth, h_in)->(out, h_out)`; states are kept inside `Model`, zero-initialised, and reset with `ResetStates()`

### Perception (`perception/`) -> `go2_depth_pub_real`
One directory per sub-node, each with `inc/` + `src/` and built as a static library (`perception_<dir>`): `common/` (shared: `DepthConfig`, `DepthProcessor`, `runtime`, `node.hpp`, `frames.hpp`, `topic_writer.hpp`, `grid_writer.hpp`, `stats.hpp`), `camera/` (`CameraNode`), `process/` (`ProcessNode`, `ProcessStats`, `BlindDetector`, `RsFilterChain`), `debug/` (`DebugNode`); `main.cpp` is the container. A node library links only `perception_common`, so the nodes never include each other: the data between them (`RawFrame`, `DebugFrame` = `RawFrame` + filtered frame) and the `DebugSink` interface (`active()` / `Push()`, implemented by `DebugNode`, used by `ProcessNode`) live in `common/inc/frames.hpp`, and only `main.cpp` knows the concrete nodes. Layers: config (`LoadDepthConfig`, the only YAML reader) -> algorithms with plain `Params` (`DepthProcessor`, `BlindDetector`, `RsFilterChain`; no YAML / DDS / nodes) -> nodes (take `const DepthConfig&`, compose algorithms + writers) -> `main.cpp`
- `depth_config.cpp` (`common/`, `DepthConfig` / `LoadDepthConfig`): parses `perception/config/depth_config.yaml` once into plain structs (`DdsParams`, `DepthProcessor::Params`, `CameraParams`, `RsFilterParams`, `BlindParams`, `DebugParams`), with all range checks and the removed-key errors, before any node starts; `DepthProcessor` checks its own params in its constructor
- `DepthProcessor` (`common/`, `depth_processor.cpp`): depth image -> network input: crop the training FOV + `cv::resize` INTER_NEAREST (only the resized pixels are scaled to meters; the real publisher passes raw Z16 + the librealsense depth units) -> invalid (no return: <= 0 / NaN / inf) -> 0 (`cv::patchNaNs`, `cv::compare` + `setTo`) -> clip (`cv::max` / `cv::min`; invalid and readings closer than near_clip -> near_clip) -> normalize (`cv::subtract` / `cv::divide`) -> `cv::GaussianBlur` 3x3 (`depth.blur_sigma`, reflect-101, as training's `gaussian_blur3x3`); all OpenCV calls, unitree_mujoco makes the same cv2 calls. The training camera (`learn/legged_gym` warp camera, `cfg.sensor`) is a pinhole with square pixels and horizontal FOV `depth.hfov`; with the source intrinsics (`SetCamera`, from librealsense on the robot) the crop is, per axis, start = source pixel hit by the ray of output pixel 0, size = n output pixels in source pixels, so INTER_NEAREST takes the source pixel at each training ray (within rounding) and FOV and principal point match training (the source FOV must cover it, else error). `depth_scale` comes from `depth.real`; hfov/clip/size/blur (`perception/config/depth_config.yaml`) must match training
- `grid_writer.hpp` (`common/`, `GridWriter`): publishes a 2D float image as `unitree_go::msg::dds_::HeightMap_` used as a grid (width x height, row-major, fixed `frame_id`, stamp = capture time); the network input on `depth.topic` (`depth.width` x `depth.height`, normalized [0, 1], `frame_id` `real`; unitree_mujoco sends `sim`) and the debug images
- `stats.hpp` (`common/`): `Stat` (count / mean / max) and `ReportTimer` (5 s period) for the nodes' stdout reports; `process_stats.cpp` (`process/`, `ProcessStats`): the `[process]` report (rate, filter / process ms, capture -> publish latency, blind fraction / all-zero frames)
- `runtime.cpp` (`common/`, `depth_pub::`): process-wide helpers -- `kConfigPath`, `stop_signal` / `InstallSignalHandlers` (read only by `main.cpp`), `InitDds(DdsParams)`, `WallTimeSec`, `Log` (one whole line per object under a process-wide mutex, so node threads never interleave)
- `main.cpp`: RealSense publisher main = container (like a ROS 2 component container): `LoadDepthConfig`, `InitDds` once, runs three sub-nodes (`node.hpp` `Node`: one thread each, stops only on `Stop()`; an exception out of `Run()` sets `failed()`, which `main.cpp` polls next to the signal and then shuts everything down with exit code 1) connected by latest-only `Mailbox`es in memory (`rs2::frame`, no copy, no DDS; a slow node skips frames, never queues them); stops the producer first. Pipeline topics under `depth.real.topic_prefix` (`topic_writer.hpp`: `TopicWriter` = DDS writer + matched-reader count; `InfoJson` for the std_msgs `String_` JSON info topics)
  - `CameraNode` (`camera/`, before processing): waits for / reconnects the camera, sets the configured depth sensor options (preset, then emitter, then laser power; range-checked, config errors fatal) and prints the sensor state at every camera start; stamp = frame capture time on the host clock (librealsense global / system time domain); `RawFrame` (frame, camera session, intrinsics, depth units) -> ProcessNode; per frame `<prefix>/raw/info` (frame number, dropped, interval, capture -> received, skipped by processing, exposure / gain / laser metadata); `[camera]` 5 s report
  - `ProcessNode` (`process/`, after processing): new camera session -> `SetCamera` (fatal if the FOV does not fit), new filter chain, blind reset; per frame: `CheckBlind` on the raw frame (`BlindDetector`; `Update()` returns the state change, logged with `DescribeChange()`; blind -> `PublishZeros`, filters / processing skipped, filter chain rebuilt when usable again: only temporal keeps history), else `FilterAndPublish`: full-image librealsense filters, then `DepthProcessor` (crop + resize) -> `GridWriter` on `depth.topic`; per frame `<prefix>/processed/info` (blind, raw / filtered invalid fraction, wait / filter / process ms, capture -> publish latency); `[process]` 5 s report (`ProcessStats`)
  - `DebugNode` (`debug/`, `depth.real.debug`): asleep until its topics have a matched DDS reader (checked every 0.5 s; i.e. `go2_foxglove_bridge` with `depth_debug: true`), only then does the ProcessNode hand it raw + filtered frames; at most `debug.hz`: `<prefix>/raw` / `<prefix>/filtered` (training crop in meters, INTER_NEAREST to `preview_width`), `<prefix>/unfiltered` (network input without the librealsense filters); `<prefix>/camera_info` (JSON, at camera start + 1 Hz: pinhole intrinsics of source / network / preview, derived from the librealsense intrinsics and the actual crop: f' = f * n / crop size, c' = (pp - crop start) * n / crop size; network ~= training camera within rounding)
- `rs_filter_chain.cpp` (`process/`, `RsFilterChain`, `depth.real.rs_filters`; the only librealsense code besides the nodes, `DepthProcessor` / `BlindDetector` take plain buffers): librealsense filters with default options on the full camera image before sampling, in realsense-ros order (`setupFilters`, decimation off), each stage optional: [depth -> disparity] -> spatial -> temporal -> hole filling -> [disparity -> depth] (in the disparity domain hole filling `farthest` takes the largest disparity = nearest depth, as in realsense-ros); no decimation, so the intrinsics stay valid; rebuilt on every camera start (temporal history)
- `blind_detector.cpp` (`process/`, `BlindDetector`, `depth.real.blind`): invalid fraction of the raw Z16 frame inside the training crop (`DepthProcessor::crop()`; invalid = 0 / closer than near_clip), before the filters so hole filling cannot hide it; hysteresis in fraction and time (blind after >= `enter_ratio` for `enter_time`, usable after <= `exit_ratio` for `exit_time`); transitions logged, the 5 s report adds raw invalid mean / max and all-zero frames. While blind the published depth is all zero; a real obstacle closer than near_clip looks the same

### Debug (`debug/{src,inc}`) -> `go2_foxglove_bridge`
- `foxglove_bridge.cpp` (`foxglove_bridge::Bridge`): unitree_sdk2 subscribers -> Foxglove channels on the default context (WebSocket server, optional MCAP writer); creates no DDS publisher. Mirrors unitree_mujoco's bridge so one Foxglove layout fits both: `/motors` (per joint name FR_hip ... RL_calf = motor slots 0..11: q, dq, tau_est, temp, plus the latest rt/lowcmd targets q_des, dq_des, kp, kd, tau_ff, q_err), `/lowcmd` (`motor_cmd[12]`), `/imu` (quat wxyz, rpy roll/pitch/yaw, gyro, acc) and `/depth/processed` (32FC1, frame `depth_front_optical`) use the simulator's names and layout; robot only: `/lowstate` (tick, foot_force, power), `/joystick` (sticks, named buttons as `inference/inc/joystick.hpp`), `/bridge_stats` (DDS rates, lowcmd / depth age), go2_depth_pub_real `<depth_prefix>/...` -> `/depth/raw/info`, `/depth/processed/info` (JSON as published), `/depth/raw`, `/depth/filtered` (32FC1 meters), `/depth/unfiltered` (32FC1 [0, 1]), `/depth/processed/camera_info` (network) / `/depth/raw/camera_info` (preview) as CameraCalibration from its camera_info JSON (parsed with yaml-cpp; frame `depth_frame_id`, no distortion); its subscription to the debug images is what wakes the depth debug node. JSON channels carry a JSON schema. lowstate-derived topics and /joystick are limited to `state_hz`; the main loop publishes `/bridge_stats` at `state_hz` and prints the DDS rates every `report_interval`
- `json_writer.hpp`: minimal JSON builder (JSON channels and their schemas)

### Components
- `inference/config/go2.yaml`: Robot and policy configuration (`go2_deploy_cpp`)
- `perception/config/depth_config.yaml`: `go2_depth_pub_real` configuration
- `debug/config/foxglove_config.yaml`: `go2_foxglove_bridge` configuration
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
- `inference/config/go2.yaml`: All tunable controller / policy parameters

## Dependencies
- CMake >= 3.17 (the Foxglove package config needs it; Ubuntu 20.04 ships 3.16)
- `library/` is not tracked in git (`.gitignore`): unpack the prebuilt packages below into `library/thirdparty/<package>/{x86_64,aarch64}` yourself
- C++: `unitree_sdk2` (found with `find_package`; its bundled CycloneDDS 0.10.2 comes as the `ddsc` / `ddscxx` targets), ONNX Runtime 1.22.0 (prebuilt packages in `library/thirdparty/onnxruntime/{x86_64,aarch64}`, chosen by CMake from `CMAKE_SYSTEM_PROCESSOR`; override with `-DORT_DIR=...`), `yaml-cpp`
- Optional: OpenCV 4 (core, imgproc; system install, e.g. `libopencv-dev`; needed by `DepthProcessor`), librealsense2 (system install, e.g. the RealSense apt repo); `perception/` (`go2_depth_pub_real`) is built only if both are found, else skipped, Foxglove SDK v0.30.2 (builds `go2_foxglove_bridge`; prebuilt packages in `library/thirdparty/foxglove/{x86_64,aarch64}`, override with `-DFOXGLOVE_DIR=...`; target `foxglove_cpp` = static C++ wrapper over `libfoxglove.a`, remote access off, also links on glibc < 2.34)
