#include "depth_config.hpp"
#include <yaml-cpp/yaml.h>
#include <librealsense2/rs.hpp>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {

bool IsSet(const YAML::Node& n) {
  return n && !n.IsNull();
}

// Value of a name from names; error lists the allowed names.
int ParseName(const std::string& v, const std::string& key,
              const std::vector<std::pair<std::string, int>>& names,
              const char* prefix_choices = "") {
  std::string all = prefix_choices;
  for (const auto& kv : names) {
    if (v == kv.first)
      return kv.second;
    all += (all.empty() ? "" : " | ") + kv.first;
  }
  throw std::runtime_error(key + " must be " + all + ", got '" + v + "'");
}

// Keys that moved / were removed: fail instead of silently ignoring them.
void CheckRemovedKeys(const YAML::Node& depth, const YAML::Node& real) {
  if (depth["depth_scale"])
    throw std::runtime_error("depth.depth_scale moved to depth.real");
  // The sampled-image cleanup (DepthFilter) was removed: the full image is
  // filtered by librealsense before sampling (depth.real.rs_filters).
  for (const char* key : {"hole_fill", "hole_fill_iters", "median_kernel",
                          "temporal_alpha", "temporal_delta"}) {
    if (real[key])
      throw std::runtime_error(
          std::string("depth.real.") + key +
          " was removed: use depth.real.rs_filters (full image)");
  }
  if (real["invalid_to_far"])
    throw std::runtime_error(
        "depth.real.invalid_to_far was removed: invalid pixels are clipped "
        "like any reading -> near_clip");
  // The FOV now comes from depth.hfov and the camera intrinsics.
  if (depth["crop"] || real["crop"])
    throw std::runtime_error(
        "depth crop was removed: the image is sampled to the training FOV "
        "(depth.hfov) using the camera intrinsics");
}

DepthProcessor::Params ParseProcessing(const YAML::Node& depth,
                                       const YAML::Node& real) {
  DepthProcessor::Params p;
  p.depth_scale = real["depth_scale"].as<float>(1.0f);
  p.hfov_deg = depth["hfov"].as<float>();
  p.near_clip = depth["near_clip"].as<float>();
  p.far_clip = depth["far_clip"].as<float>();
  p.blur_sigma = depth["blur_sigma"].as<float>(0.0f);
  p.out_width = depth["width"].as<int>();
  p.out_height = depth["height"].as<int>();
  // Range checks: DepthProcessor's constructor.
  return p;
}

CameraParams ParseCamera(const YAML::Node& cam) {
  if (!cam)
    throw std::runtime_error("no 'depth.real.camera' block in config");
  CameraParams p;
  p.serial = cam["serial"].as<std::string>("");
  p.width = cam["width"].as<int>(p.width);
  p.height = cam["height"].as<int>(p.height);
  p.fps = cam["fps"].as<int>(p.fps);
  if (p.width <= 0 || p.height <= 0 || p.fps <= 0)
    throw std::runtime_error(
        "depth.real.camera.width / height / fps must be > 0");

  // Unset (null / absent) = leave the camera as it is.
  if (IsSet(cam["visual_preset"]))
    p.visual_preset = ParseName(
        cam["visual_preset"].as<std::string>(), "depth.real.camera.visual_preset",
        {{"custom", RS2_RS400_VISUAL_PRESET_CUSTOM},
         {"default", RS2_RS400_VISUAL_PRESET_DEFAULT},
         {"hand", RS2_RS400_VISUAL_PRESET_HAND},
         {"high_accuracy", RS2_RS400_VISUAL_PRESET_HIGH_ACCURACY},
         {"high_density", RS2_RS400_VISUAL_PRESET_HIGH_DENSITY},
         {"medium_density", RS2_RS400_VISUAL_PRESET_MEDIUM_DENSITY}},
        "null");
  if (IsSet(cam["emitter_enabled"]))
    p.emitter_enabled =
        ParseName(cam["emitter_enabled"].as<std::string>(),
                  "depth.real.camera.emitter_enabled",
                  {{"off", 0}, {"laser", 1}, {"laser_auto", 2}}, "null");
  if (IsSet(cam["laser_power"])) {
    p.laser_power = cam["laser_power"].as<float>();
    if (!(p.laser_power >= 0.0f))
      throw std::runtime_error("depth.real.camera.laser_power must be >= 0");
  }
  return p;
}

RsFilterParams ParseRsFilters(const YAML::Node& n) {
  RsFilterParams p;
  if (!n)
    return p;  // all off
  p.disparity = n["disparity"].as<bool>(false);
  p.spatial = n["spatial"].as<bool>(false);
  p.temporal = n["temporal"].as<bool>(false);
  p.hole_filling_name = n["hole_filling"].as<std::string>("none");
  // librealsense hole_filling_filter modes (RS2_OPTION_HOLES_FILL).
  p.hole_filling = ParseName(p.hole_filling_name,
                             "depth.real.rs_filters.hole_filling",
                             {{"none", -1}, {"left", 0}, {"farthest", 1},
                              {"nearest", 2}});
  return p;
}

BlindParams ParseBlind(const YAML::Node& n) {
  BlindParams p;
  if (IsSet(n)) {
    p.enable = n["enable"].as<bool>(false);
    p.enter_ratio = n["enter_ratio"].as<float>(p.enter_ratio);
    p.exit_ratio = n["exit_ratio"].as<float>(p.exit_ratio);
    p.enter_time = n["enter_time"].as<float>(p.enter_time);
    p.exit_time = n["exit_time"].as<float>(p.exit_time);
  }
  if (!(p.enter_ratio > 0.0f && p.enter_ratio <= 1.0f))
    throw std::runtime_error("depth.real.blind.enter_ratio must be in (0, 1]");
  if (!(p.exit_ratio >= 0.0f && p.exit_ratio < p.enter_ratio))
    throw std::runtime_error(
        "depth.real.blind.exit_ratio must be in [0, enter_ratio)");
  if (!(p.enter_time >= 0.0f && p.exit_time >= 0.0f))
    throw std::runtime_error(
        "depth.real.blind.enter_time / exit_time must be >= 0");
  return p;
}

DebugParams ParseDebug(const YAML::Node& n) {
  DebugParams p;
  if (!n)
    return p;  // no block: off
  p.enable = n["enable"].as<bool>(true);
  p.hz = n["hz"].as<double>(p.hz);
  p.preview_width = n["preview_width"].as<int>(p.preview_width);
  if (!(p.hz > 0.0))
    throw std::runtime_error("depth.real.debug.hz must be > 0");
  if (p.preview_width <= 0)
    throw std::runtime_error("depth.real.debug.preview_width must be > 0");
  return p;
}

}  // namespace

DepthConfig LoadDepthConfig(const std::string& path) {
  const YAML::Node root = YAML::LoadFile(path);
  const YAML::Node depth = root["depth"];
  if (!depth || !depth["real"])
    throw std::runtime_error("no 'depth' / 'depth.real' block in " + path);
  const YAML::Node real = depth["real"];
  CheckRemovedKeys(depth, real);

  DepthConfig c;
  c.dds.real_robot = root["real_robot"].as<bool>();
  if (c.dds.real_robot)
    c.dds.network_interface = root["network_interface"].as<std::string>();
  else
    c.dds.sim_domain_id = root["sim_domain_id"].as<int>();
  c.topic = depth["topic"].as<std::string>();
  c.processing = ParseProcessing(depth, real);
  c.topic_prefix = real["topic_prefix"].as<std::string>(c.topic_prefix);
  c.camera = ParseCamera(real["camera"]);
  c.rs_filters = ParseRsFilters(real["rs_filters"]);
  c.blind = ParseBlind(real["blind"]);
  c.debug = ParseDebug(real["debug"]);
  return c;
}
