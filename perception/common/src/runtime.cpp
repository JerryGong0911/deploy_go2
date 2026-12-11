#include "runtime.hpp"
#include <chrono>
#include <mutex>
#include <string>
#include <unitree/robot/channel/channel_factory.hpp>

namespace depth_pub {

volatile sig_atomic_t stop_signal = 0;

namespace {
void SignalHandler(int) {
  stop_signal = 1;
}
}  // namespace

void InstallSignalHandlers() {
  std::signal(SIGINT, SignalHandler);
  std::signal(SIGTERM, SignalHandler);
}

void InitDds(const DdsParams& dds) {
  if (dds.real_robot) {
    Log() << "DDS: REAL ROBOT (domain 0, interface " << dds.network_interface
          << ")";
    unitree::robot::ChannelFactory::Instance()->Init(0, dds.network_interface);
  } else {
    Log() << "DDS: SIMULATION (domain " << dds.sim_domain_id
          << ", interface lo)";
    unitree::robot::ChannelFactory::Instance()->Init(dds.sim_domain_id, "lo");
  }
}

Log::~Log() {
  static std::mutex mutex;
  std::lock_guard<std::mutex> lock(mutex);
  os_ << ss_.str() << std::endl;  // one line, flushed
}

double WallTimeSec() {
  return std::chrono::duration<double>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

}  // namespace depth_pub
