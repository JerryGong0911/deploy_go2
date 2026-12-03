#ifndef INFERENCE_INC_MOTION_SERVICE_HPP_
#define INFERENCE_INC_MOTION_SERVICE_HPP_

#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <unitree/robot/go2/sport/sport_client.hpp>

// The robot's built-in sport / motion-switcher services (real robot only;
// they do not exist in simulation).
class MotionService {
 public:
  void Init();
  // Stand down and release the built-in locomotion controller so it does not
  // fight lowcmd. Retries every second until it is released.
  void Release();

 private:
  bool IsActive();

  unitree::robot::b2::MotionSwitcherClient msc_;
  unitree::robot::go2::SportClient sc_;
};

#endif  // INFERENCE_INC_MOTION_SERVICE_HPP_
