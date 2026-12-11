#ifndef PERCEPTION_PROCESS_PROCESS_STATS_HPP_
#define PERCEPTION_PROCESS_PROCESS_STATS_HPP_

#include <chrono>
#include <cstddef>
#include <string>
#include "stats.hpp"

// The ProcessNode's 5 s report on stdout ([process]): publish rate on
// depth.topic, full-image filter / DepthProcessor time, capture -> publish
// latency and, with the blind check on, the raw invalid fraction and the
// all-zero (blind) frames.
class ProcessStats {
 public:
  using Clock = std::chrono::steady_clock;
  explicit ProcessStats(std::string topic) : topic_(std::move(topic)) {}

  // One frame published: DepthProcessor time and capture -> publish (wall
  // clock), ms; latencies outside [0, 10 s) (clock jumps) are not averaged.
  void AddPublished(double process_ms, double latency_ms) {
    ++frames_;
    process_ms_.Add(process_ms);
    if (latency_ms >= 0.0 && latency_ms < 10e3)
      latency_ms_.Add(latency_ms);
  }
  void AddFilterMs(double ms) { filter_ms_.Add(ms); }
  void AddBlindFraction(double f) { blind_.Add(f); }
  void AddZeroed() { ++zeroed_; }
  // Prints and restarts the report once per period.
  void MaybeReport(Clock::time_point now);

 private:
  std::string topic_;
  ReportTimer timer_;
  size_t frames_ = 0;
  Stat filter_ms_;   // full-image librealsense filters per frame
  Stat process_ms_;  // DepthProcessor per frame
  Stat latency_ms_;  // capture -> publish, wall clock
  Stat blind_;       // raw invalid fraction per checked frame
  size_t zeroed_ = 0;  // all-zero frames (blind)
};

#endif  // PERCEPTION_PROCESS_PROCESS_STATS_HPP_
