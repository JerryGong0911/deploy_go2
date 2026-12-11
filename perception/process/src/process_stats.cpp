#include "process_stats.hpp"
#include <cstdio>
#include "runtime.hpp"

void ProcessStats::MaybeReport(Clock::time_point now) {
  double dt;
  if (!timer_.Due(now, &dt))
    return;
  char filter[64] = "";
  if (filter_ms_.n > 0)
    std::snprintf(filter, sizeof(filter),
                  "full-image filter mean %.2f max %.2f ms, ",
                  filter_ms_.Mean(), filter_ms_.max);
  char blind[96] = "";
  if (blind_.n > 0)
    std::snprintf(blind, sizeof(blind),
                  ", raw invalid mean %.0f%% max %.0f%%, all-zero %zu",
                  blind_.Mean() * 100.0, blind_.max * 100.0, zeroed_);
  char buf[400];
  std::snprintf(buf, sizeof(buf),
                "[process] %.1f Hz on %s, %sprocess mean %.2f max %.2f ms, "
                "capture -> publish mean %.1f max %.1f ms%s",
                frames_ / dt, topic_.c_str(), filter, process_ms_.Mean(),
                process_ms_.max, latency_ms_.Mean(), latency_ms_.max, blind);
  depth_pub::Log() << buf;
  *this = ProcessStats(std::move(topic_));
  timer_.Restart(now);
}
