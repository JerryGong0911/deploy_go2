#include "controller.hpp"
#include <unistd.h>
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <cstdio>
#include <iostream>
#include "unlities.hpp"

#define TOPIC_LOWCMD "rt/lowcmd"
#define TOPIC_LOWSTATE "rt/lowstate"
#define TOPIC_JOYSTICK "rt/wirelesscontroller"

namespace {
// One complete line on stderr in a single write, so it is not interleaved
// with the print_cmd status line ("\r\33[K" clears that line first).
void LogLine(const std::string& text) {
  const std::string line = "\r\33[K" + text + "\n";
  std::fwrite(line.data(), 1, line.size(), stderr);
}
}  // namespace

// ===========================================================================
// Construction
// ===========================================================================

Controller::Controller(const std::string& config_path) {
  YAML::Node yaml_node = YAML::LoadFile(config_path);

  // --- Config -------------------------------------------------------------
  real_robot_ = yaml_node["real_robot"].as<bool>();
  max_cmd_ = yaml_node["max_cmd_slope"].as<std::vector<float>>();
  heading_mode_ = yaml_node["heading_command"].as<bool>(false);
  print_cmd_ = yaml_node["print_cmd"].as<bool>(false);
  std::cout << "Heading command: " << (heading_mode_ ? "on" : "off")
            << std::endl;

  // --- Parts --------------------------------------------------------------
  legs_.Init(yaml_node);
  low_cmd_.SetDataPtr(LegCmd::Stop());  // motors off until the loop writes

  depth_.Init(yaml_node["depth"], real_robot_);
  const DepthTarget depth_target = !depth_.Enabled()    ? DepthTarget::kNone
                                   : depth_.ToEncoder() ? DepthTarget::kEncoder
                                                        : DepthTarget::kPolicy;
  policy_.Init(yaml_node, depth_target, depth_.Input().size());

  // --- DDS channels and services -----------------------------------------
  InitChannels();
  depth_.Subscribe();
  if (real_robot_)
    motion_.Init();

  // --- Wait for inputs ----------------------------------------------------
  // LowState only; the joystick is optional (e.g. sim without pad).
  std::cout << "Waiting for LowState..." << std::endl;
  while (!low_state_.GetDataPtr()) {
    usleep(100000);
  }
  std::cout << "Get LowState Succeeded." << std::endl;

  // On the real robot never start without depth. In simulation nothing may
  // publish depth, so the network gets zeros until a frame arrives.
  depth_.WaitFirstFrame();

  // --- Release the built-in locomotion controller, then start the loops --
  if (real_robot_)
    motion_.Release();
  StartThreads();

  std::cout << "Controller initialized." << std::endl;
}

Controller::~Controller() {
  std::cout << "Controller Done" << std::endl;
}

void Controller::InitChannels() {
  lowcmd_publisher_.reset(
      new unitree::robot::ChannelPublisher<unitree_go::msg::dds_::LowCmd_>(
          TOPIC_LOWCMD));
  lowstate_subscriber_.reset(
      new unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::LowState_>(
          TOPIC_LOWSTATE));
  joystick_subscriber_.reset(
      new unitree::robot::ChannelSubscriber<
          unitree_go::msg::dds_::WirelessController_>(TOPIC_JOYSTICK));
  lowcmd_publisher_->InitChannel();
  lowstate_subscriber_->InitChannel(
      std::bind(&Controller::LowStateMsgHandler, this, std::placeholders::_1),
      1);
  joystick_subscriber_->InitChannel(
      std::bind(&Controller::JoystickMsgHandler, this, std::placeholders::_1),
      1);
}

// low_cmd_write 500 Hz, low_ctrl 50 Hz, print_cmd 5 Hz.
void Controller::StartThreads() {
  low_cmd_write_thread_ptr_ = unitree::common::CreateRecurrentThreadEx(
      "low_cmd_write", UT_CPU_ID_NONE, 2000, &Controller::LowCmdWriteHandler,
      this);
  low_ctrl_thread_ptr_ = unitree::common::CreateRecurrentThreadEx(
      "low_ctrl", UT_CPU_ID_NONE, 20000, &Controller::LowCtrlHandler, this);
  if (print_cmd_)
    print_thread_ptr_ = unitree::common::CreateRecurrentThreadEx(
        "print_cmd", UT_CPU_ID_NONE, 200000, &Controller::PrintCmdHandler,
        this);
}

// ===========================================================================
// DDS callbacks
// ===========================================================================

void Controller::LowStateMsgHandler(const void* message) {
  unitree_go::msg::dds_::LowState_* ptr =
      (unitree_go::msg::dds_::LowState_*)message;
  low_state_.SetData(*ptr);
}

void Controller::JoystickMsgHandler(const void* message) {
  unitree_go::msg::dds_::WirelessController_* ptr =
      (unitree_go::msg::dds_::WirelessController_*)message;
  joystick_.SetData(*ptr);
}

// ===========================================================================
// Thread entry points
// ===========================================================================

void Controller::LowCmdWriteHandler() {
  if (auto low_cmd_ptr = low_cmd_.GetDataPtr()) {
    low_cmd_ptr->head()[0] = 0xFE;
    low_cmd_ptr->head()[1] = 0xEF;
    low_cmd_ptr->level_flag() = 0xFF;
    low_cmd_ptr->gpio() = 0;

    for (auto& cmd : low_cmd_ptr->motor_cmd()) {
      cmd.mode() = 0x01;
    }

    low_cmd_ptr->crc() =
        crc32_core((uint32_t*)(low_cmd_ptr.get()),
                   (sizeof(unitree_go::msg::dds_::LowCmd_) >> 2) - 1);
    lowcmd_publisher_->Write(*low_cmd_ptr);
  }
}

void Controller::LowCtrlHandler() {
  // No state yet: keep publishing the current (initial) command.
  auto low_state = low_state_.GetDataPtr();
  if (!low_state)
    return;

  // Gamepad: mode (L2 / R2 / L1+A) and lateral lock (Y / R1+Y).
  JoystickUpdate();
  UpdateMode();
  UpdateLateralLock();

  low_cmd_.SetDataPtr(ControlStep(*low_state));
}

// print_cmd thread (5 Hz): refresh one terminal line with the velocity
// command, so console I/O never runs in the control loop.
void Controller::PrintCmdHandler() {
  auto v = vel_cmd_print_.GetDataPtr();
  if (!v)
    return;
  std::printf("\rcmd  vx %+5.2f m/s  vy %+5.2f m/s  wz %+5.2f rad/s\33[K",
              (*v)[0], (*v)[1], (*v)[2]);
  std::fflush(stdout);
}

// ===========================================================================
// Gamepad (low_ctrl thread)
// ===========================================================================

void Controller::JoystickUpdate() {
  auto joystick_ptr = joystick_.GetDataPtr();
  xRockerBtnDataStruct key_data;

  if (joystick_ptr == nullptr)
    return;

  key_data.lx = joystick_ptr->lx();
  key_data.rx = joystick_ptr->rx();
  key_data.ry = joystick_ptr->ry();
  key_data.ly = joystick_ptr->ly();
  key_data.btn.value = joystick_ptr->keys();
  gamepad_.update(key_data);
}

// L2: default pose, R2: damping, L1+A: policy control (once ready).
void Controller::UpdateMode() {
  if (gamepad_.L2.pressed) {
    mode_.default_pose = true;
  } else if (gamepad_.R2.pressed) {
    mode_.default_pose = false;
    mode_.ready = false;
  } else if (gamepad_.A.pressed && gamepad_.L1.pressed) {
    if (mode_.ready) {
      mode_.move = true;
      mode_.default_pose = false;
    }
  }
}

// In control mode: Y locks the lateral velocity (vy = 0), R1+Y unlocks it.
// Decided on the Y press edge, so hold R1 first, then press Y.
void Controller::UpdateLateralLock() {
  if (!(gamepad_.Y.on_press && mode_.move && mode_.ready &&
        !mode_.default_pose))
    return;
  const bool enable = gamepad_.R1.pressed;
  if (enable != lateral_enabled_) {
    lateral_enabled_ = enable;
    LogLine(std::string("Lateral velocity: ") + (enable ? "on" : "off"));
  }
}

// ===========================================================================
// Control step (low_ctrl thread)
// ===========================================================================

// Policy step (shadow mode) + the command of the current mode.
LowCmdPtr Controller::ControlStep(
    const unitree_go::msg::dds_::LowState_& low_state) {
  // Copy: SelectTargetCmd may set mode_.ready when MoveToDefault completes.
  const ModeFlags mode = mode_;

  // Run the policy every step (shadow mode) so the observation history,
  // latent and any recurrent (GRU) hidden state are current at hand-over.
  policy_active_ = !mode.default_pose && mode.move && mode.ready;
  LowCmdPtr policy_cmd = Forward(low_state);

  LowCmdPtr target_cmd = SelectTargetCmd(mode, policy_cmd, low_state);
  // Policy output not executed: feed back the action equivalent of the
  // command actually sent, so the history stays self-consistent.
  if (target_cmd != policy_cmd)
    policy_.SetLastAction(legs_.ToActions(*target_cmd));
  return target_cmd;
}

// One policy step: state + command (+ depth) -> action -> LowCmd.
LowCmdPtr Controller::Forward(
    const unitree_go::msg::dds_::LowState_& low_state) {
  ReadLowState(low_state);

  const std::array<float, 3> vel_cmd = ComputeVelCmd();
  if (print_cmd_)
    vel_cmd_print_.SetData(vel_cmd);

  depth_.Update();
  const auto& actions = policy_.Step(state_, vel_cmd, depth_.Input());
  return legs_.FromActions(actions);
}

void Controller::ReadLowState(
    const unitree_go::msg::dds_::LowState_& low_state) {
  legs_.ReadJoints(low_state, &state_.q, &state_.dq);
  const auto& imu = low_state.imu_state();
  state_.gyro.assign(imu.gyroscope().begin(), imu.gyroscope().end());
  state_.quat.assign(imu.quaternion().begin(), imu.quaternion().end());
}

// Velocity command in physical units: vx, vy [m/s], yaw rate [rad/s].
// Right stick x commands the yaw rate directly. With heading_command, once
// the stick is released the heading at release is held in closed loop
// (legged_gym: yaw rate = wrap_to_pi(target - heading)). While the stick is
// moved or the policy is not driving, the target follows the current yaw.
std::array<float, 3> Controller::ComputeVelCmd() {
  // Sticks are zero until the first joystick message.
  std::array<float, 3> vel_cmd{gamepad_.ly * max_cmd_[0],
                               -gamepad_.lx * max_cmd_[1],
                               -gamepad_.rx * max_cmd_[2]};
  if (heading_mode_) {
    const float yaw = GetYaw(state_.quat);
    if (!policy_active_ || std::fabs(gamepad_.rx) > gamepad_.dead_zone)
      heading_target_ = yaw;
    else
      vel_cmd[2] = WrapToPi(heading_target_ - yaw);
  }
  if (!lateral_enabled_)
    vel_cmd[1] = 0.0f;  // lateral velocity locked (Y / R1+Y)
  return vel_cmd;
}

// Command actually sent this step. MoveToDefault progress is reset whenever
// it is not running, so every new request starts from the current pose.
LowCmdPtr Controller::SelectTargetCmd(
    const ModeFlags& mode, const LowCmdPtr& policy_cmd,
    const unitree_go::msg::dds_::LowState_& low_state) {
  if (mode.default_pose && !mode.ready) {
    bool done = false;
    LowCmdPtr cmd = legs_.MoveToDefault(low_state, &done);
    if (done)
      mode_.ready = true;
    return cmd;
  }
  legs_.ResetMoveToDefault();
  if (mode.default_pose)
    return legs_.DefaultStand();
  if (policy_active_)
    return policy_cmd;
  return legs_.Damp();
}
