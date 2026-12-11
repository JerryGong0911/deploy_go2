#ifndef PERCEPTION_COMMON_STATS_HPP_
#define PERCEPTION_COMMON_STATS_HPP_

#include <chrono>

// Building blocks of the periodic stdout reports of the nodes.

// Count / mean / max of a value over one report period.
struct Stat {
  int n = 0;
  double sum = 0.0, max = 0.0;
  void Add(double v) {
    max = n++ == 0 || v > max ? v : max;
    sum += v;
  }
  double Mean() const { return n ? sum / n : 0.0; }
};

// Report period (default 5 s): Due() is true once per period and gives the
// time since the previous report (for rates).
class ReportTimer {
 public:
  using Clock = std::chrono::steady_clock;
  explicit ReportTimer(Clock::duration period = std::chrono::seconds(5))
      : period_(period), last_(Clock::now()) {}

  bool Due(Clock::time_point now, double* elapsed_sec) {
    if (now - last_ < period_)
      return false;
    *elapsed_sec = std::chrono::duration<double>(now - last_).count();
    last_ = now;
    return true;
  }
  void Restart(Clock::time_point now) { last_ = now; }

 private:
  Clock::duration period_;
  Clock::time_point last_;
};

#endif  // PERCEPTION_COMMON_STATS_HPP_
