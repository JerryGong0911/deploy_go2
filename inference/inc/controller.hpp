#ifndef __CONTROLLER_HPP__
#define __CONTROLLER_HPP__

#include <array>
#include <atomic>
#include <string>
#include <unitree/idl/go2/LowCmd_.hpp>
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/idl/go2/WirelessController_.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <vector>
#include "data_buffer.hpp"
#include "depth_input.hpp"
#include "joystick.hpp"
#include "leg_cmd.hpp"
#include "motion_service.hpp"
#include "policy_runner.hpp"

// Ties the parts together: DDS I/O, gamepad state machine, and the control
// loop that runs PolicyRunner every step and sends the LowCmd of the active
// mode (built by LegCmd).
class Controller {
 public:
  explicit Controller(const std::string& config_path);
  ~Controller();

 private:
  void InitChannels();
  void StartThreads();

  // DDS callbacks.
  void LowStateMsgHandler(const void* message);
  void JoystickMsgHandler(const void* message);

  // Thread entry points.
  void LowCmdWriteHandler();  // low_cmd_write, 500 Hz
  void FSMHandler();          // fsm_handler, 100 Hz
  void LowCtrlHandler();      // low_ctrl, 50 Hz
  void PrintCmdHandler();     // print_cmd, 5 Hz

  // FSM thread.
  void JoystickUpdate();
  void UpdateMode();
  void UpdateLateralLock();

  // Control step (low_ctrl thread).
  LowCmdPtr Forward(const unitree_go::msg::dds_::LowState_& low_state);
  void ReadLowState(const unitree_go::msg::dds_::LowState_& low_state);
  std::array<float, 3> ComputeVelCmd();
  LowCmdPtr SelectTargetCmd(bool is_default, bool is_ready,
                            const LowCmdPtr& policy_cmd,
                            const unitree_go::msg::dds_::LowState_& low_state);

 private:
  PolicyRunner policy_;
  DepthInput depth_;
  LegCmd legs_;
  MotionService motion_;

  DataBuffer<unitree_go::msg::dds_::LowCmd_> low_cmd_;
  DataBuffer<unitree_go::msg::dds_::LowState_> low_state_;
  DataBuffer<unitree_go::msg::dds_::WirelessController_> joystick_;
  unitree::robot::ChannelPublisherPtr<unitree_go::msg::dds_::LowCmd_>
      lowcmd_publisher_;
  unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::LowState_>
      lowstate_subscriber_;
  unitree::robot::ChannelSubscriberPtr<
      unitree_go::msg::dds_::WirelessController_>
      joystick_subscriber_;
  unitree::common::ThreadPtr low_cmd_write_thread_ptr_, fsm_thread_ptr_,
      low_ctrl_thread_ptr_, print_thread_ptr_;

  bool real_robot_ = false;
  Gamepad gamepad_;
  std::vector<float> max_cmd_;  // stick full scale -> [vx, vy, wz]

  // Heading closed loop (heading_command in go2.yaml).
  bool heading_mode_ = false;  // true: hold heading when the stick is released
  // Lateral velocity: Y disables (vy = 0), R1+Y enables, in control mode.
  std::atomic<bool> lateral_enabled_{true};
  // print_cmd: velocity command [vx, vy, wz] in m/s, rad/s for the terminal.
  bool print_cmd_ = false;
  DataBuffer<std::array<float, 3>> vel_cmd_print_;

  // Mode flags, set by the FSM (ready_ also by MoveToDefault completion).
  bool move_ = false, ready_ = false, default_ = false;

  // Owned by the low_ctrl thread only.
  RobotState state_;              // raw state of the current step
  bool policy_active_ = false;    // policy output is sent this step
  float heading_target_ = 0.0f;   // heading mode: target yaw [rad]
};

#endif
