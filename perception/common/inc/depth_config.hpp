#ifndef PERCEPTION_COMMON_DEPTH_CONFIG_HPP_
#define PERCEPTION_COMMON_DEPTH_CONFIG_HPP_

#include <string>
#include "depth_processor.hpp"

// perception/config/depth_config.yaml as plain data. LoadDepthConfig() is
// the only code that reads YAML: it parses and range-checks everything once
// at startup (config errors throw before any node starts), the classes only
// get their own section. Parameters never change at runtime.

// DDS domain / interface, same selection as go2_deploy_cpp.
struct DdsParams {
  bool real_robot = false;        // true: domain 0 on network_interface
  std::string network_interface;  // real_robot only
  int sim_domain_id = 1;          // real_robot false: this domain on lo
};

// depth.real.camera: RealSense depth stream + sensor options written at
// every camera start (-1 / < 0 = leave the camera as it is).
struct CameraParams {
  std::string serial;  // empty = first camera found
  int width = 640, height = 480, fps = 30;
  int visual_preset = -1;     // RS2_OPTION_VISUAL_PRESET value
  int emitter_enabled = -1;   // RS2_OPTION_EMITTER_ENABLED value
  float laser_power = -1.0f;  // RS2_OPTION_LASER_POWER, mW
};

// depth.real.rs_filters: librealsense filters on the full image.
struct RsFilterParams {
  bool disparity = false, spatial = false, temporal = false;
  int hole_filling = -1;  // RS2_OPTION_HOLES_FILL mode, -1 = off
  std::string hole_filling_name = "none";
};

// depth.real.blind: blind camera check (see BlindDetector).
struct BlindParams {
  bool enable = false;
  float enter_ratio = 0.4f, exit_ratio = 0.2f;  // invalid fraction, [0, 1]
  float enter_time = 0.3f, exit_time = 1.0f;    // s
};

// depth.real.debug: debug images (see DebugNode).
struct DebugParams {
  bool enable = false;
  double hz = 10.0;        // max image rate while awake
  int preview_width = 160;  // px
};

struct DepthConfig {
  DdsParams dds;
  std::string topic;                  // depth.topic, the network input
  DepthProcessor::Params processing;  // shared depth block + depth_scale
  std::string topic_prefix = "rt/depth";  // pipeline / debug topics
  CameraParams camera;
  RsFilterParams rs_filters;
  BlindParams blind;
  DebugParams debug;
};

// Throws std::runtime_error (or a YAML exception) on a missing / invalid
// value.
DepthConfig LoadDepthConfig(const std::string& path);

#endif  // PERCEPTION_COMMON_DEPTH_CONFIG_HPP_
