#ifndef __CONTROLLER_HPP__
#define __CONTROLLER_HPP__

#include <functional>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <unitree_go/msg/low_cmd.hpp>
#include <unitree_go/msg/low_state.hpp>
#include <unitree_go/msg/wireless_controller.hpp>
#include <vector>
#include "go2_deploy/api_client.hpp"
#include "go2_deploy/data_buffer.hpp"
#include "go2_deploy/joystick.hpp"
#include "go2_deploy/model.hpp"
#include "go2_deploy/obs_buf.hpp"
#include "go2_deploy/unlities.hpp"

constexpr double PosStopF = (2.146E+9f);
constexpr double VelStopF = (16000.0f);

template <typename T>
struct Obs {
  std::vector<T> gyro;
  std::vector<T> accel;
  std::vector<T> quat;
  std::vector<T> q;
  std::vector<T> dq;
  std::vector<T> actions;
};

using LowCmdPtr = std::shared_ptr<unitree_go::msg::LowCmd>;

// ROS 2 port of the SDK2 controller. The SDK2 recurrent threads become wall
// timers on a MultiThreadedExecutor:
//   cmd_group_  : LowCmd writer (2 ms)
//   ctrl_group_ : FSM (10 ms) + policy / low-level control (20 ms), mutually
//                 exclusive so they never run at the same time
//   sub_group_  : LowState / joystick subscriptions
class Controller : public rclcpp::Node {
 public:
  // Reads the (required) ROS parameters, see
  // go2_deploy_bringup/config/node_params.yaml; throws if one is missing or
  // invalid.
  Controller();
  ~Controller() override;

  // Waits for LowState, releases the built-in locomotion service (real robot
  // only) and starts the control timers. The node must already be spinning in
  // another thread. Returns false if stop_requested() became true first; no
  // command has been sent in that case.
  bool Start(const std::function<bool()>& stop_requested);

  // Stops the control timers, publishes a damping command for a few seconds
  // so the robot settles to the ground, then stops publishing. The node must
  // still be spinning.
  void Stop();

 private:
  void InitLowCmd();
  LowCmdPtr Damp();
  LowCmdPtr Forward();
  float HeadingCommand(float yaw_rate_setpoint, float yaw, float gyro_z);
  LowCmdPtr MoveToDefault();
  LowCmdPtr DefaultStand();
  void SetExecutedActions(const LowCmdPtr& cmd);
  void JoystickUpdate();
  void LowStateMsgHandler(unitree_go::msg::LowState::SharedPtr msg);
  void JoystickMsgHandler(unitree_go::msg::WirelessController::SharedPtr msg);
  void LowCmdWriteHandler();
  void FSMHandler();
  void LowCtrlHandler();
  int QueryMotionStatus();
  std::vector<float> ComputeObs();

 private:
  Model policy_, encoder_;
  DataBuffer<unitree_go::msg::LowCmd> low_cmd_;
  DataBuffer<unitree_go::msg::LowState> low_state_;
  DataBuffer<unitree_go::msg::WirelessController> joystick_;

  rclcpp::CallbackGroup::SharedPtr cmd_group_, ctrl_group_, sub_group_;
  rclcpp::Publisher<unitree_go::msg::LowCmd>::SharedPtr lowcmd_publisher_;
  rclcpp::Subscription<unitree_go::msg::LowState>::SharedPtr
      lowstate_subscriber_;
  rclcpp::Subscription<unitree_go::msg::WirelessController>::SharedPtr
      joystick_subscriber_;
  rclcpp::TimerBase::SharedPtr low_cmd_write_timer_, fsm_timer_,
      low_ctrl_timer_;
  std::unique_ptr<ApiClient> msc_;  // motion switcher, real robot only
  std::unique_ptr<ApiClient> sc_;   // sport, real robot only

  Obs<float> obs_;
  ObsBuf obs_history_buf_;
  Gamepad gamepad_;
  std::vector<int> motor_idx_;
  std::vector<float> kps_, kds_, init_pos_;
  std::vector<float> cmd_, obs_history_, max_cmd_, cmd_scale_;
  std::string policy_path_, encoder_path_;
  std::string lowcmd_topic_, lowstate_topic_, joystick_topic_;
  float ang_vel_scale_, dof_pos_scale_, dof_vel_scale_, action_scale_;
  float yaw_track_gain_;    // heading-hold gain [1/s], see HeadingCommand
  float yaw_cmd_deadband_;  // |w_set| above this [rad/s] = stick turning
  float yaw_lock_rate_;     // latch heading once |gyro_z| [rad/s] drops below
  int num_actions_, num_obs_;

  bool real_robot_ = false;
  bool dryrun_ = false;  // publish lowcmd to a dummy topic, keep sport mode
  bool move_ = false, ready_ = false, default_ = false;

  // Held by LowCtrlHandler; Stop() takes it so no control step can overwrite
  // the shutdown damping command.
  std::mutex ctrl_mutex_;
  bool stopping_ = false;  // guarded by ctrl_mutex_
  bool started_ = false;

  // Owned by the control callbacks only.
  int interp_step_ = 0;              // MoveToDefault progress, 0 = not started
  std::vector<float> interp_start_;  // joint positions when interpolation began
  float ref_yaw_ = 0.0f;             // held heading [rad], [-pi, pi]
  bool heading_locked_ = false;      // ref_yaw_ latched, heading hold active
};

#endif
