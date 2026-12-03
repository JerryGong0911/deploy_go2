#include "motion_service.hpp"
#include <unistd.h>
#include <cstdint>
#include <iostream>
#include <string>

void MotionService::Init() {
  sc_.SetTimeout(10.0f);
  sc_.Init();
  msc_.SetTimeout(10.0f);
  msc_.Init();
}

void MotionService::Release() {
  while (IsActive()) {
    std::cout << "Try to deactivate the motion control-related service."
              << std::endl;
    sc_.StandDown();
    int32_t ret = msc_.ReleaseMode();
    if (ret == 0) {
      std::cout << "ReleaseMode succeeded." << std::endl;
    } else {
      std::cout << "ReleaseMode failed. Error code: " << ret << std::endl;
    }
    sleep(1);
  }
}

// True if the built-in motion control service is active.
bool MotionService::IsActive() {
  std::string robot_form, motion_name;
  int32_t ret = msc_.CheckMode(robot_form, motion_name);
  if (ret == 0) {
    std::cout << "CheckMode succeeded." << std::endl;
  } else {
    std::cout << "CheckMode failed. Error code: " << ret << std::endl;
  }
  if (motion_name.empty()) {
    std::cout << "The motion control-related service is deactivated."
              << std::endl;
    return false;
  }
  std::cout << "Service is activate" << std::endl;
  return true;
}
