# Repository Guidelines

## Project Structure & Module Organization
This repository deploys RL locomotion policies for Unitree Go2 with a C++ implementation (the Python implementation lives on the `python` branch).

- `inference/{src,inc}`: controller + ONNX inference, producing `go2_deploy_cpp`.
- `perception/{common,camera,process,debug}/{inc,src}` + `perception/main.cpp`: depth processing and the RealSense publisher `go2_depth_pub_real` (librealsense filters on the full image in `rs_filter_chain.cpp`, then crop to the training FOV + `cv::resize` INTER_NEAREST); in simulation unitree_mujoco publishes the processed depth itself (numpy copy of the sim path, keep in sync). `go2_deploy_cpp` only receives the processed input.
- `debug/{src,inc}`: Foxglove bridge `go2_foxglove_bridge` (DDS -> Foxglove WebSocket / MCAP, subscribe only), built when the Foxglove SDK package is found (like `go2_depth_pub_real` with librealsense2); `-DBUILD_DEBUG_TOOLS=OFF` turns it off.
- `CMakeLists.txt`: top-level build (shared settings and dependencies), with one `CMakeLists.txt` per directory (`inference/`, `perception/`, `debug/`) and the prebuilt package lookups in `cmake/` (`onnxruntime.cmake`, `foxglove.cmake`, `thirdparty.cmake`). All executables are written to `build/`.
- `inference/config/go2.yaml`: `go2_deploy_cpp` runtime configuration (model paths, gains, scaling, depth input).
- `perception/config/depth_config.yaml`: `go2_depth_pub_real` configuration (DDS target, depth preprocessing, RealSense).
- `debug/config/foxglove_config.yaml`: `go2_foxglove_bridge` configuration.
- `inference/model/`: ONNX models used at runtime (`policy.onnx`, `encoder.onnx`), exported from the TorchScript `.pt` files.
- `CLAUDE.md`: architecture and quick build/run notes for contributors.

When control logic changes here, consider whether the `python` branch needs the same change.

## Build, Test, and Development Commands
- `mkdir -p build && cd build && cmake .. && make -j$(nproc)`: configure and build C++ binary.
- `cd build && ./go2_deploy_cpp`: run the C++ deployment executable.

When changing configuration-sensitive logic, validate with the `<subdir>/config/*.yaml` values used in your run.

## Coding Style & Naming Conventions
- C++ style follows `.clang-format` (`BasedOnStyle: Chromium`); format C++ changes before review.
- Class names use `PascalCase` (for example, `Controller`, `Model`).
- Keep file/module names lowercase with underscores (`obs_buf.cpp`, `data_buffer.hpp`).

## Testing Guidelines
There is no automated test suite configured yet (`ctest` not present). Use targeted smoke tests:

1. Build C++ cleanly in `build/`.
2. Run `go2_deploy_cpp` and verify model load + DDS initialization.
3. Verify control-loop safety paths (stop/default posture) before motion commands.

For logic-heavy changes, add small deterministic checks where possible and document manual validation steps in your PR.

## Commit & Pull Request Guidelines
Recent history uses Conventional Commit-style prefixes: `feat:`, `fix:`, `docs:`, `refactor:`. Follow `type: short imperative summary`.

PRs should include:
- what changed and why,
- affected paths (for example, `inference/src/controller.cpp`, `inference/config/go2.yaml`),
- runtime impact (control behavior, gains, model/config compatibility),
- brief validation evidence (build/run commands executed, environment/interface used).
