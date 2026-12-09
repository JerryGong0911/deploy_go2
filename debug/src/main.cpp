// go2_foxglove_bridge: DDS -> Foxglove (WebSocket / MCAP) for debugging, see
// foxglove_bridge.hpp and debug/config/foxglove_config.yaml. Subscribe only, so
// it can run next to go2_deploy_cpp on the robot or on a machine wired to it.
//
// Usage (from build/): ./go2_foxglove_bridge [config]
//   config defaults to ../debug/config/foxglove_config.yaml

#include <yaml-cpp/yaml.h>
#include <chrono>
#include <csignal>
#include <exception>
#include <iostream>
#include <string>
#include <thread>
#include "foxglove_bridge.hpp"

namespace {

volatile sig_atomic_t stop_signal = 0;
void SignalHandler(int) {
  stop_signal = 1;  // only async-signal-safe work here
}

}  // namespace

int main(int argc, char** argv) {
  const std::string config_path =
      argc > 1 ? argv[1] : foxglove_bridge::kConfigPath;
  try {
    const YAML::Node config = YAML::LoadFile(config_path);
    std::signal(SIGINT, SignalHandler);
    std::signal(SIGTERM, SignalHandler);

    foxglove_bridge::InitDds(config);
    foxglove_bridge::Bridge bridge(config);

    using Clock = std::chrono::steady_clock;
    const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / bridge.state_hz()));
    const double report_s = config["report_interval"].as<double>(5.0);
    const auto report_period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(report_s));
    auto next = Clock::now();
    auto next_report = next + report_period;
    while (!stop_signal) {
      bridge.PublishStats();  // /bridge_stats at state_hz
      if (report_s > 0.0 && Clock::now() >= next_report) {
        bridge.Report();
        next_report += report_period;
      }
      next += period;
      if (next < Clock::now())
        next = Clock::now();  // fell behind: don't burst
      std::this_thread::sleep_until(next);
    }
    std::cout << "\r\33[KShutting down..." << std::endl;
  } catch (const std::exception& e) {
    std::cerr << "Fatal: " << e.what() << std::endl;
    return 1;
  }
  std::cout << "Done" << std::endl;
  return 0;
}
