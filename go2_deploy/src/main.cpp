#include <chrono>
#include <csignal>
#include <exception>
#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <thread>
#include "go2_deploy/controller.hpp"

namespace {

volatile sig_atomic_t stop_signal = 0;
void SignalHandler(int) {
  stop_signal = 1;  // only async-signal-safe work here
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  // rclcpp's own handler shuts the context down on Ctrl+C, after which the
  // shutdown damping command could no longer be published. Handle the signal
  // here instead and shut rclcpp down only after Controller::Stop().
  rclcpp::uninstall_signal_handlers();
  std::signal(SIGINT, SignalHandler);
  std::signal(SIGTERM, SignalHandler);

  int ret = 0;
  try {
    auto controller = std::make_shared<Controller>();

    // writer timer, control timers and subscriptions run in parallel
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),
                                                      3);
    executor.add_node(controller);
    std::thread spin_thread([&executor] { executor.spin(); });

    try {
      // Ctrl+C before Start() returns (waiting for LowState / releasing
      // services) exits right away: no command has been sent yet.
      if (controller->Start([] { return stop_signal != 0; })) {
        while (!stop_signal && rclcpp::ok())
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
        std::cout << "Shutting down..." << std::endl;
        controller->Stop();
      }
    } catch (const std::exception& e) {
      std::cerr << "Fatal: " << e.what() << std::endl;
      ret = 1;
    }

    executor.cancel();
    spin_thread.join();
  } catch (const std::exception& e) {
    std::cerr << "Fatal: " << e.what() << std::endl;
    ret = 1;
  }

  rclcpp::shutdown();
  if (ret == 0)
    std::cout << "Done" << std::endl;
  return ret;
}
