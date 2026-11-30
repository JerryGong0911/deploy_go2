# Repository Guidelines

## Project Structure & Module Organization
This repository deploys RL locomotion policies for Unitree Go2. This is the ROS 2 branch: the repository root is the ament_cmake package `go2_deploy_ros2` built on `unitree_ros2` (the SDK2 C++ version lives on `cpp`, Python on `python`).

- `src/`, `inc/`, `CMakeLists.txt`, `package.xml`: ROS 2 node producing `go2_deploy_ros2`.
- `launch/go2_deploy.launch.py`: selects real robot / sim from the config (ROS_DOMAIN_ID, CYCLONEDDS_URI).
- `config/go2.yaml`: shared runtime configuration (model paths, gains, scaling, topics).
- `model/`: ONNX models used at runtime (`policy.onnx`, `encoder.onnx`).
- `CLAUDE.md`: architecture and quick build/run notes for contributors.

When control logic changes here, consider whether the `cpp` and `python` branches need the same change.

## Build, Test, and Development Commands
- In a colcon workspace with this repo under `src/` and `unitree_ros2/cyclonedds_ws` sourced: `colcon build --packages-select go2_deploy_ros2`.
- `ros2 launch go2_deploy_ros2 go2_deploy.launch.py [config:=/path/go2.yaml]`: run the controller.

When changing configuration-sensitive logic, validate with `config/go2.yaml` values used in your run.

## Coding Style & Naming Conventions
- C++ style follows `.clang-format` (`BasedOnStyle: Chromium`); format C++ changes before review.
- Class names use `PascalCase` (for example, `Controller`, `Model`).
- Keep file/module names lowercase with underscores (`obs_buf.cpp`, `data_buffer.hpp`).

## Testing Guidelines
There is no automated test suite configured yet (`ctest` not present). Use targeted smoke tests:

1. Build cleanly with colcon.
2. Launch against unitree_mujoco (`real_robot: false`) and verify model load + LowState reception.
3. Verify control-loop safety paths (stop/default posture) before motion commands.

For logic-heavy changes, add small deterministic checks where possible and document manual validation steps in your PR.

## Commit & Pull Request Guidelines
Recent history uses Conventional Commit-style prefixes: `feat:`, `fix:`, `docs:`, `refactor:`. Follow `type: short imperative summary`.

PRs should include:
- what changed and why,
- affected paths (for example, `src/controller.cpp`, `config/go2.yaml`),
- runtime impact (control behavior, gains, model/config compatibility),
- brief validation evidence (build/run commands executed, environment/interface used).
