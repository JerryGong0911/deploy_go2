# Repository Guidelines

## Project Structure & Module Organization
This repository deploys RL locomotion policies for Unitree Go2. This is the ROS 2 branch, built on `unitree_ros2` and laid out like rm_vision (the SDK2 C++ version lives on `cpp`, Python on `python`):

- `go2_deploy/`: ament_cmake_auto package with the controller node `go2_deploy_node` (`src/`, `include/go2_deploy/`, `model/` with `policy.onnx` / `encoder.onnx`).
- `go2_depth_camera/`: Python (ament_python) perception: RealSense depth node (`realsense_depth_node`), 10 Hz preprocessed depth (`depth_preprocess.py`, pytest in `test/`). Control stays C++, perception / vision inference is Python.
- `go2_deploy_bringup/launch/`: `go2_bringup.launch.py` (+ `common.py`) selects real robot / sim (ROS_DOMAIN_ID, CYCLONEDDS_URI).
- `go2_deploy_bringup/config/`: `launch_params.yaml` (real_robot, dryrun, interface, log level) and `node_params.yaml` (ROS parameters: model paths, gains, scaling, topics).
- `CLAUDE.md`: architecture and quick build/run notes for contributors.

The config format (ROS parameters) differs from the `go2.yaml` used on `cpp` / `python`. When control logic changes here, consider whether the `cpp` and `python` branches need the same change.

## Build, Test, and Development Commands
- In a colcon workspace with this repo under `src/` and `unitree_ros2/cyclonedds_ws` sourced: `colcon build --symlink-install --packages-up-to go2_deploy_bringup`.
- `ros2 launch go2_deploy_bringup go2_bringup.launch.py`: run the controller.

When changing configuration-sensitive logic, validate with the `go2_deploy_bringup/config/*.yaml` values used in your run.

## Coding Style & Naming Conventions
- Python follows PEP 8 and must stay Python 3.8 compatible (Foxy on the Jetson).
- C++ style follows `.clang-format` (`BasedOnStyle: Chromium`); format C++ changes before review.
- Class names use `PascalCase` (for example, `Controller`, `Model`).
- Keep file/module names lowercase with underscores (`obs_buf.cpp`, `data_buffer.hpp`).

## Testing Guidelines
Only `go2_depth_camera` has unit tests (`colcon test --packages-select go2_depth_camera`). Otherwise use targeted smoke tests:

1. Build cleanly with colcon.
2. Launch against unitree_mujoco (`real_robot: false` in `launch_params.yaml`) and verify model load + LowState reception.
3. Verify control-loop safety paths (stop/default posture) before motion commands.

For logic-heavy changes, add small deterministic checks where possible and document manual validation steps in your PR.

## Commit & Pull Request Guidelines
Recent history uses Conventional Commit-style prefixes: `feat:`, `fix:`, `docs:`, `refactor:`. Follow `type: short imperative summary`.

PRs should include:
- what changed and why,
- affected paths (for example, `go2_deploy/src/controller.cpp`, `go2_deploy_bringup/config/node_params.yaml`),
- runtime impact (control behavior, gains, model/config compatibility),
- brief validation evidence (build/run commands executed, environment/interface used).
