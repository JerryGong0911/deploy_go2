#include "blind_detector.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

void BlindDetector::Init(const YAML::Node& node) {
  Params p;
  if (node && !node.IsNull()) {
    p.enable = node["enable"].as<bool>(false);
    p.enter_ratio = node["enter_ratio"].as<float>(p.enter_ratio);
    p.exit_ratio = node["exit_ratio"].as<float>(p.exit_ratio);
    p.enter_time = node["enter_time"].as<float>(p.enter_time);
    p.exit_time = node["exit_time"].as<float>(p.exit_time);
  }
  if (!(p.enter_ratio > 0.0f && p.enter_ratio <= 1.0f))
    throw std::runtime_error("depth.real.blind.enter_ratio must be in (0, 1]");
  if (!(p.exit_ratio >= 0.0f && p.exit_ratio < p.enter_ratio))
    throw std::runtime_error(
        "depth.real.blind.exit_ratio must be in [0, enter_ratio)");
  if (!(p.enter_time >= 0.0f && p.exit_time >= 0.0f))
    throw std::runtime_error(
        "depth.real.blind.enter_time / exit_time must be >= 0");
  p_ = p;
  Reset();
}

void BlindDetector::Reset() {
  blind_ = false;
  pending_ = false;
}

float BlindDetector::InvalidFraction(const uint16_t* raw, int stride,
                                     const DepthProcessor::Crop& c,
                                     float meters_per_unit, float near_clip) {
  if (c.width <= 0 || c.height <= 0)
    return 0.0f;
  // raw * meters_per_unit < near_clip  <=>  raw < ceil(near_clip / unit)
  // for integer raw; at least 1, so 0 (no return) is always invalid.
  double lim = std::ceil((double)near_clip / meters_per_unit);
  lim = std::max(1.0, std::min(lim, 65536.0));
  const uint32_t min_valid = (uint32_t)lim;
  size_t n = 0;
  for (int y = c.y; y < c.y + c.height; ++y) {
    const uint16_t* row = raw + (size_t)y * stride + c.x;
    for (int x = 0; x < c.width; ++x)
      n += row[x] < min_valid;
  }
  return (float)((double)n / ((double)c.width * c.height));
}

bool BlindDetector::Update(float f, Clock::time_point now) {
  if (!p_.enable)
    return false;
  const bool toward = blind_ ? f <= p_.exit_ratio : f >= p_.enter_ratio;
  if (!toward) {
    pending_ = false;
    return blind_;
  }
  if (!pending_) {
    pending_ = true;
    since_ = now;
  }
  const float hold = blind_ ? p_.exit_time : p_.enter_time;
  if (std::chrono::duration<float>(now - since_).count() >= hold) {
    blind_ = !blind_;
    pending_ = false;
  }
  return blind_;
}
