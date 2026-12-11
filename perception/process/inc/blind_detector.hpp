#ifndef PERCEPTION_PROCESS_BLIND_DETECTOR_HPP_
#define PERCEPTION_PROCESS_BLIND_DETECTOR_HPP_

#include <chrono>
#include <cstdint>
#include <string>
#include "depth_config.hpp"
#include "depth_processor.hpp"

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

  using Params = BlindParams;
  // State change of one Update().
  enum class Change { kNone, kBlind, kUsable };

  explicit BlindDetector(const Params& params) : p_(params) {}
  const Params& params() const { return p_; }
  bool enabled() const { return p_.enable; }
  // One line: thresholds (or "off").
  std::string Describe() const;

  // Invalid fraction inside crop of a Z16 image (stride pixels per row);
  // meters = raw * meters_per_unit.
  static float InvalidFraction(const uint16_t* raw, int stride,
                               const DepthProcessor::Crop& crop,
                               float meters_per_unit, float near_clip);

  // New frame with invalid fraction f; returns the state change (never one
  // when disabled).
  Change Update(float f, Clock::time_point now);
  bool blind() const { return blind_; }
  // Log line of a state change with the fraction f that caused it.
  std::string DescribeChange(Change c, float f) const;
  // Back to not blind (camera restart).
  void Reset();

 private:
  Params p_;
  bool blind_ = false;
  bool pending_ = false;  // fraction past the threshold to switch state
  Clock::time_point since_;
};

#endif  // PERCEPTION_PROCESS_BLIND_DETECTOR_HPP_
