#ifndef INFERENCE_INC_LOOP_STATS_HPP_
#define INFERENCE_INC_LOOP_STATS_HPP_

#include <algorithm>

// Count / mean / max of a value over one reporting window.
struct RunningStat {
  int n = 0;
  double sum = 0.0, max = 0.0;

  void Add(double v) {
    ++n;
    sum += v;
    max = n == 1 ? v : std::max(max, v);
  }
  double Mean() const { return n ? sum / n : 0.0; }
};

// Control loop timing over one window, filled by the low_ctrl thread and
// printed by the status thread.
struct LoopStats {
  double window_s = 0.0;
  RunningStat period_ms;     // between step starts (nominal 20 ms)
  RunningStat step_ms;       // compute time of one step
  int late = 0;              // periods > 1.5 x nominal
  RunningStat depth_age_ms;  // depth capture -> fed to the network
};

#endif  // INFERENCE_INC_LOOP_STATS_HPP_
