// Real-robot depth publisher (go2_depth_pub_real): one process (the
// container) running three sub-nodes on their own threads, like a ROS 2
// component container:
//
//   CameraNode  (before processing, camera/): RealSense driver ->
//               newest raw frame; <topic_prefix>/raw/info
//   ProcessNode (after processing, process/): blind check ->
//               librealsense filters -> DepthProcessor -> depth.topic (the
//               network input); <topic_prefix>/processed/info
//   DebugNode   (depth.real.debug, debug/): debug images, asleep
//               until something subscribes to them (go2_foxglove_bridge with
//               depth_debug: true)
//
// Frames go CameraNode -> ProcessNode -> DebugNode through latest-only
// mailboxes in memory (no copy, no DDS): a slow node skips frames instead of
// falling behind. The nodes only know the shared types in common/ (frames.hpp:
// RawFrame, DebugFrame, DebugSink); this file is the only place that knows
// all of them and wires them up.
//
// Runs as its own process so camera I/O (USB stalls, driver hiccups, camera
// restarts) and the per-pixel filtering never touch the controller's 50 Hz
// loop. Reads ../perception/config/depth_config.yaml (run from build/, like
// go2_deploy_cpp) once at startup: DDS domain / interface (real_robot),
// depth.topic, the shared preprocessing and depth.real.

#include <unistd.h>
#include <exception>
#include <iostream>
#include <memory>
#include <vector>
#include "camera_node.hpp"
#include "debug_node.hpp"
#include "depth_config.hpp"
#include "node.hpp"
#include "process_node.hpp"
#include "runtime.hpp"

int main() {
  try {
    // All config errors here, before any thread starts.
    const DepthConfig cfg = LoadDepthConfig(depth_pub::kConfigPath);

    // Same DDS domain / interface selection as go2_deploy_cpp, so the
    // camera can also be tested on its own on a desk.
    depth_pub::InitDds(cfg.dds);

    // Consumers first; the mailbox outlives the nodes. The ProcessNode only
    // sees the DebugNode as a DebugSink.
    Mailbox<RawFrame> frames;
    std::unique_ptr<DebugNode> debug;
    if (cfg.debug.enable)
      debug.reset(new DebugNode(cfg));
    else
      depth_pub::Log() << "[debug] off (depth.real.debug.enable)";
    ProcessNode process(cfg, &frames, debug.get());
    CameraNode camera(cfg, &frames);
    std::vector<Node*> nodes = {&camera, &process};  // producer first
    if (debug)
      nodes.push_back(debug.get());

    depth_pub::InstallSignalHandlers();
    for (auto it = nodes.rbegin(); it != nodes.rend(); ++it)
      (*it)->Start();  // consumers first
    auto failed = [&nodes] {
      for (Node* n : nodes)
        if (n->failed())
          return true;
      return false;
    };
    while (!depth_pub::stop_signal && !failed())
      usleep(100000);

    // Producer first, then the consumers.
    for (Node* n : nodes) {
      n->Stop();
      n->Join();
    }
    const bool error = failed();
    depth_pub::Log() << "Depth publisher stopped.";
    return error ? 1 : 0;
  } catch (const std::exception& e) {
    depth_pub::Log(std::cerr) << "Fatal: " << e.what();
    return 1;
  }
}
