#include "blind_detector.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

std::string BlindDetector::Describe() const {
  if (!p_.enable)
    return "off";
  char buf[200];
  std::snprintf(buf, sizeof(buf),
                "raw invalid fraction in the training crop >= %g for %g s -> "
                "all-zero depth, <= %g for %g s -> usable again",
                p_.enter_ratio, p_.enter_time, p_.exit_ratio, p_.exit_time);
  return buf;
}

std::string BlindDetector::DescribeChange(Change c, float f) const {
  char buf[160];
  if (c == Change::kBlind)
    std::snprintf(buf, sizeof(buf),
                  "depth BLIND: raw invalid %.0f%% (>= %.0f%% for %.1f s) -> "
                  "publishing all-zero depth",
                  f * 100.0f, p_.enter_ratio * 100.0f, p_.enter_time);
  else if (c == Change::kUsable)
    std::snprintf(buf, sizeof(buf),
                  "depth usable again: raw invalid %.0f%% (<= %.0f%% for "
                  "%.1f s) -> processed depth",
                  f * 100.0f, p_.exit_ratio * 100.0f, p_.exit_time);
  else
    return "";
  return buf;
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

BlindDetector::Change BlindDetector::Update(float f, Clock::time_point now) {
  if (!p_.enable)
    return Change::kNone;
  const bool toward = blind_ ? f <= p_.exit_ratio : f >= p_.enter_ratio;
  if (!toward) {
    pending_ = false;
    return Change::kNone;
  }
  if (!pending_) {
    pending_ = true;
    since_ = now;
  }
  const float hold = blind_ ? p_.exit_time : p_.enter_time;
  if (std::chrono::duration<float>(now - since_).count() < hold)
    return Change::kNone;
  blind_ = !blind_;
  pending_ = false;
  return blind_ ? Change::kBlind : Change::kUsable;
}
