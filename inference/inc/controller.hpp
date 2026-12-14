#ifndef __CONTROLLER_HPP__
#define __CONTROLLER_HPP__

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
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
#include "loop_stats.hpp"
#include "motion_service.hpp"
#include "policy_runner.hpp"

// Mode selected with the gamepad (see Controller::UpdateMode).
struct ModeFlags {
  bool move = false;          // L1+A: policy control requested
  bool ready = false;         // default pose reached (MoveToDefault done)
  bool default_pose = false;  // L2: go to / hold the default pose
};

// Ties the parts together: DDS I/O, gamepad state machine, and the control
// loop that runs PolicyRunner every step and sends the LowCmd of the active
// mode (built by LegCmd).
//
// Safety ("safety" block in go2.yaml): a LowState older than state_timeout
// (low_ctrl) or a command older than cmd_timeout (low_cmd_write) switches to
// damping and latches it like R2 (recover with L2, then L1+A). On shutdown
// damping is sent for exit_damp_time before the threads stop.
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
  void LowCtrlHandler();      // low_ctrl, 50 Hz
  void StatusHandler();       // status, 5 Hz

  // Gamepad (low_ctrl thread).
  void JoystickUpdate();
  void UpdateMode();
  void UpdateLateralLock();

  // Control step (low_ctrl thread).
  void RunControlStep();
  void RecordTiming(int64_t start_ns);
  LowCmdPtr ControlStep(const unitree_go::msg::dds_::LowState_& low_state);
  bool StateTimedOut();
  void EnterDamping();
  LowCmdPtr Forward(const unitree_go::msg::dds_::LowState_& low_state);
  void ReadLowState(const unitree_go::msg::dds_::LowState_& low_state);
  std::array<float, 3> ComputeVelCmd();
  LowCmdPtr SelectTargetCmd(const ModeFlags& mode, const LowCmdPtr& policy_cmd,
                            const unitree_go::msg::dds_::LowState_& low_state);

  // Status thread.
  std::string FormatStats(const LoopStats& stats) const;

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

  // Config.
  bool real_robot_ = false;
  std::vector<float> max_cmd_;  // stick full scale -> [vx, vy, wz]
  std::array<float, 2> cmd_dead_zone_{0.0f, 0.0f};  // [vx, vy]: below -> 0
  bool heading_mode_ = false;   // heading_command: hold heading on release
  bool print_cmd_ = false;      // print the velocity command at 5 Hz

  // low_ctrl -> status thread: velocity command [vx, vy, wz] in m/s, rad/s
  // (print_cmd) and the finished loop timing window.
  DataBuffer<std::array<float, 3>> vel_cmd_print_;
  DataBuffer<LoopStats> stats_out_;

  // Safety watchdog. Stamps are steady_clock ns.
  float state_timeout_ = 0.1f;   // s
  float cmd_timeout_ = 0.1f;     // s
  float exit_damp_time_ = 1.0f;  // s
  std::atomic<int64_t> state_stamp_ns_{0};  // DDS -> low_ctrl
  std::atomic<int64_t> cmd_stamp_ns_{0};    // low_ctrl -> low_cmd_write
  std::atomic<bool> cmd_fault_{false};      // low_cmd_write -> low_ctrl
  std::atomic<bool> shutting_down_{false};  // destructor -> low_cmd_write
  LowCmdPtr damp_cmd_;  // low_cmd_write only: sent on fault / shutdown

  // Owned by the low_ctrl thread only.
  Gamepad gamepad_;
  ModeFlags mode_;
  bool lateral_enabled_ = true;   // Y: vy = 0, R1+Y: vy from the stick
  bool state_stale_ = false;      // LowState timed out (watchdog)
  RobotState state_;              // raw state of the current step
  bool policy_active_ = false;    // policy output is sent this step
  float heading_target_ = 0.0f;   // heading mode: target yaw [rad]
  LoopStats stats_;               // current timing window
  int64_t last_step_ns_ = 0, stats_start_ns_ = 0;

  // Stopped and joined in ~Controller (the SDK thread destructor alone only
  // requests cancellation). Last members, as a second line of defence.
  unitree::common::ThreadPtr low_cmd_write_thread_ptr_, low_ctrl_thread_ptr_,
      status_thread_ptr_;
};

#endif
