#ifndef __CONTROLLER_HPP__
#define __CONTROLLER_HPP__

#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <unitree/idl/go2/HeightMap_.hpp>
#include <unitree/idl/go2/LowCmd_.hpp>
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/idl/go2/WirelessController_.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/go2/sport/sport_client.hpp>
#include <vector>
#include "data_buffer.hpp"
#include "joystick.hpp"
#include "model.hpp"
#include "obs_buf.hpp"

namespace YAML {
class Node;
}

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

using LowCmdPtr = std::shared_ptr<unitree_go::msg::dds_::LowCmd_>;

// A depth network input as received from go2_depth_pub_real / unitree_mujoco.
struct DepthFrame {
  std::vector<float> data;
  std::chrono::steady_clock::time_point received;
};

class Controller {
 public:
  explicit Controller(const std::string& config_path);
  ~Controller();

 private:
  void InitLowCmd();
  LowCmdPtr Damp();
  LowCmdPtr Forward();
  LowCmdPtr MoveToDefault();
  LowCmdPtr DefaultStand();
  void SetExecutedActions(const LowCmdPtr& cmd);
  void JoystickUpdate();
  void LowStateMsgHandler(const void* message);
  void JoystickMsgHandler(const void* message);
  void InitDepth(const YAML::Node& node);
  void DepthMsgHandler(const void* message);
  void CheckModelInputs();
  void UpdateDepthInput();
  void LowCmdWriteHandler();
  void FSMHandler();
  void LowCtrlHandler();
  void PrintCmdHandler();
  int QueryMotionStatus();
  std::vector<float> ComputeObs();

 private:
  Model policy_, encoder_;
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
  unitree::robot::b2::MotionSwitcherClient msc_;
  unitree::robot::go2::SportClient sc_;

  Obs<float> obs_;
  ObsBuf obs_history_buf_;
  Gamepad gamepad_;
  std::vector<int> motor_idx_;
  std::vector<float> kps_, kds_, init_pos_;
  std::vector<float> cmd_, obs_history_, max_cmd_, cmd_scale_;
  std::string policy_path_, encoder_path_;
  float ang_vel_scale_, dof_pos_scale_, dof_vel_scale_, action_scale_;
  int num_actions_, num_obs_, obs_history_len_;

  // Heading closed loop (heading_command in go2.yaml).
  bool heading_mode_ = false;  // true: hold heading when the stick is released
  // Lateral velocity: Y disables (vy = 0), R1+Y enables, in control mode.
  std::atomic<bool> lateral_enabled_{true};
  // print_cmd: velocity command [vx, vy, wz] in m/s, rad/s for the terminal.
  bool print_cmd_ = false;
  DataBuffer<std::array<float, 3>> vel_cmd_print_;

  // Depth input (see the "depth" block in go2.yaml). Images arrive already
  // processed (go2_depth_pub_real on the robot, unitree_mujoco in sim).
  bool depth_enable_ = false;
  bool depth_to_encoder_ = false;  // false: depth is the policy's 2nd input
  std::string depth_topic_;
  int depth_width_ = 0, depth_height_ = 0;  // expected network input size
  int depth_update_interval_ = 1;  // control steps per depth refresh
  float depth_timeout_ = 0.5f;     // s without a new frame before warning
  bool depth_zero_ = false;  // zero_input: feed all-zero depth (blind test)
  DataBuffer<DepthFrame> depth_frame_;  // latest frame from the DDS thread
  unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::HeightMap_>
      depth_subscriber_;
  // DDS thread only.
  std::chrono::steady_clock::time_point depth_err_warn_;
  std::string depth_source_;  // frame_id of the last frame ("sim" / "real")

  bool real_robot_ = false;
  bool move_ = false, ready_ = false, default_ = false, stop_ = false;

  // Owned by the low_ctrl thread only.
  int interp_step_ = 0;              // MoveToDefault progress, 0 = not started
  bool policy_active_ = false;       // policy output is sent this step
  float heading_target_ = 0.0f;      // heading mode: target yaw [rad]
  std::vector<float> interp_start_;  // joint positions when interpolation began
  std::vector<float> depth_input_;   // held between refreshes, zeros until 1st
  int depth_step_ = 0;
  std::chrono::steady_clock::time_point depth_stale_warn_;
};

#endif