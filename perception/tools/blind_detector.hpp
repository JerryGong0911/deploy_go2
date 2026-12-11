#ifndef PERCEPTION_TOOLS_BLIND_DETECTOR_HPP_
#define PERCEPTION_TOOLS_BLIND_DETECTOR_HPP_

#include <chrono>
#include <cstdint>
#include "depth_processor.hpp"

namespace YAML {
class Node;
}

// Blind camera on the raw image (go2_depth_pub_real, depth.real.blind):
// fraction of invalid pixels inside the training crop (the source rectangle
// the network input is sampled from) of the raw Z16 frame, before the
// librealsense filters (hole filling would hide the holes). Invalid = no
// return (0) or closer than near_clip, both near_clip (0 normalized) in the
// network input. A lens covered by a hand / dirt / a cap gives mostly that.
//
// Hysteresis in fraction and time: blind after
// the fraction stayed >= enter_ratio for enter_time, usable again after it
// stayed <= exit_ratio for exit_time. While blind the publisher sends
// all-zero depth and skips filtering / processing. A real obstacle closer
// than near_clip / the camera's minimum range looks the same.
class BlindDetector {
 public:
  using Clock = std::chrono::steady_clock;

  struct Params {
    bool enable = false;
    float enter_ratio = 0.4f, exit_ratio = 0.2f;  // invalid fraction, [0, 1]
    float enter_time = 0.3f, exit_time = 1.0f;    // s
  };

  // node: depth.real.blind; undefined = off. Throws on invalid values.
  void Init(const YAML::Node& node);
  const Params& params() const { return p_; }
  bool enabled() const { return p_.enable; }

  // Invalid fraction inside crop of a Z16 image (stride pixels per row);
  // meters = raw * meters_per_unit.
  static float InvalidFraction(const uint16_t* raw, int stride,
                               const DepthProcessor::Crop& crop,
                               float meters_per_unit, float near_clip);

  // New frame with invalid fraction f; returns blind(). Always false when
  // disabled.
  bool Update(float f, Clock::time_point now);
  bool blind() const { return blind_; }
  // Back to not blind (camera restart).
  void Reset();

 private:
  Params p_;
  bool blind_ = false;
  bool pending_ = false;  // fraction past the threshold to switch state
  Clock::time_point since_;
};

#endif  // PERCEPTION_TOOLS_BLIND_DETECTOR_HPP_
