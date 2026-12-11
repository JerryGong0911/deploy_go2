#ifndef PERCEPTION_COMMON_RUNTIME_HPP_
#define PERCEPTION_COMMON_RUNTIME_HPP_

#include <csignal>
#include <iostream>
#include <sstream>
#include "depth_config.hpp"

// Process-wide helpers of go2_depth_pub_real: config path, stop signal, DDS
// init, wall clock and the thread-safe line logger.
namespace depth_pub {

// Relative to build/, where the binaries are run from.
constexpr const char* kConfigPath = "../perception/config/depth_config.yaml";

// Set by SIGINT / SIGTERM after InstallSignalHandlers().
extern volatile sig_atomic_t stop_signal;
void InstallSignalHandlers();

// DDS domain / interface, same selection as go2_deploy_cpp: real_robot ->
// domain 0 on network_interface, else sim_domain_id on lo.
void InitDds(const DdsParams& dds);

double WallTimeSec();

// One whole line to stdout (or os) per Log object, under a process-wide
// mutex, so lines from the go2_depth_pub_real node threads never interleave:
//   depth_pub::Log() << "[camera] " << x;   // newline + flush at the end
class Log {
 public:
  explicit Log(std::ostream& os = std::cout) : os_(os) {}
  ~Log();
  Log(const Log&) = delete;
  Log& operator=(const Log&) = delete;
  template <typename T>
  Log& operator<<(const T& v) {
    ss_ << v;
    return *this;
  }

 private:
  std::ostream& os_;
  std::ostringstream ss_;
};

}  // namespace depth_pub

#endif  // PERCEPTION_COMMON_RUNTIME_HPP_
