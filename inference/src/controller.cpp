#include "controller.hpp"
#include <unistd.h>
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <unitree/common/thread/recurrent_thread.hpp>
#include "utilities.hpp"

#define TOPIC_LOWCMD "rt/lowcmd"
#define TOPIC_LOWSTATE "rt/lowstate"
#define TOPIC_JOYSTICK "rt/wirelesscontroller"

namespace {
constexpr int kCtrlPeriodUs = 20000;  // low_ctrl, 50 Hz (training dt)
constexpr double kStatsWindowSec = 5.0;

int64_t NowNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
double AgeSec(int64_t stamp_ns) {
  return (NowNs() - stamp_ns) * 1e-9;
}
// Stops a recurrent thread after its current iteration and waits for it.
// Needed before Controller members go away: the SDK thread destructor only
// requests cancellation, so a handler could still be running on them.
void StopThread(unitree::common::ThreadPtr* thread) {
  if (!*thread)
    return;
  std::static_pointer_cast<unitree::common::RecurrentThread>(*thread)->Wait();
  thread->reset();
}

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
  max_cmd_ = yaml_node["max_cmd"].as<std::vector<float>>();
  if (const YAML::Node dz = yaml_node["cmd_dead_zone"]) {
    const auto v = dz.as<std::vector<float>>();
    if (v.size() != 2 || v[0] < 0.0f || v[1] < 0.0f)
      throw std::runtime_error("cmd_dead_zone: expected [vx, vy] >= 0");
    cmd_dead_zone_ = {v[0], v[1]};
  }
  std::cout << "Command dead zone: vx " << cmd_dead_zone_[0] << " m/s, vy "
            << cmd_dead_zone_[1] << " m/s" << std::endl;
  heading_mode_ = yaml_node["heading_command"].as<bool>(false);
  print_cmd_ = yaml_node["print_cmd"].as<bool>(false);
  std::cout << "Heading command: " << (heading_mode_ ? "on" : "off")
            << std::endl;
  if (const YAML::Node safety = yaml_node["safety"]) {
    state_timeout_ = safety["state_timeout"].as<float>(state_timeout_);
    cmd_timeout_ = safety["cmd_timeout"].as<float>(cmd_timeout_);
    exit_damp_time_ = safety["exit_damp_time"].as<float>(exit_damp_time_);
  }
  std::cout << "Safety: damping if LowState > " << state_timeout_
            << " s or command > " << cmd_timeout_ << " s old; "
            << exit_damp_time_ << " s damping on exit" << std::endl;

  // --- Parts --------------------------------------------------------------
  legs_.Init(yaml_node);
  low_cmd_.SetDataPtr(LegCmd::Stop());  // motors off until the loop writes
  damp_cmd_ = legs_.Damp();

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

// Damp before the threads stop, so the robot is not left on the last command
// (low_cmd_write sends damp_cmd_ from here on, whatever low_ctrl does), then
// stop and join every thread; low_cmd_write last, so damping is sent until
// the end.
Controller::~Controller() {
  if (low_cmd_write_thread_ptr_) {
    shutting_down_ = true;
    char msg[64];
    std::snprintf(msg, sizeof(msg), "Damping for %.1f s...", exit_damp_time_);
    LogLine(msg);
    usleep((useconds_t)(exit_damp_time_ * 1e6f));
  }
  StopThread(&status_thread_ptr_);
  StopThread(&low_ctrl_thread_ptr_);
  StopThread(&low_cmd_write_thread_ptr_);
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

// low_cmd_write 500 Hz, low_ctrl 50 Hz, status 5 Hz.
void Controller::StartThreads() {
  cmd_stamp_ns_ = NowNs();  // the initial command counts as fresh
  low_cmd_write_thread_ptr_ = unitree::common::CreateRecurrentThreadEx(
      "low_cmd_write", UT_CPU_ID_NONE, 2000, &Controller::LowCmdWriteHandler,
      this);
  low_ctrl_thread_ptr_ = unitree::common::CreateRecurrentThreadEx(
      "low_ctrl", UT_CPU_ID_NONE, kCtrlPeriodUs, &Controller::LowCtrlHandler,
      this);
  status_thread_ptr_ = unitree::common::CreateRecurrentThreadEx(
      "status", UT_CPU_ID_NONE, 200000, &Controller::StatusHandler, this);
}

// ===========================================================================
// DDS callbacks
// ===========================================================================

void Controller::LowStateMsgHandler(const void* message) {
  unitree_go::msg::dds_::LowState_* ptr =
      (unitree_go::msg::dds_::LowState_*)message;
  low_state_.SetData(*ptr);
  state_stamp_ns_ = NowNs();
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
  // Watchdog: low_ctrl stopped updating the command (stalled / crashed).
  const double cmd_age = AgeSec(cmd_stamp_ns_);
  if (cmd_age > cmd_timeout_ && !cmd_fault_.exchange(true))
    LogLine("WATCHDOG: no command from the control loop for " +
            std::to_string(cmd_age) + " s -> damping");

  // On fault / shutdown send damping directly, not low_ctrl's command.
  const bool damp = cmd_fault_ || shutting_down_;
  if (auto low_cmd_ptr = damp ? damp_cmd_ : low_cmd_.GetDataPtr()) {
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
  const int64_t start_ns = NowNs();
  RunControlStep();
  RecordTiming(start_ns);
}

void Controller::RunControlStep() {
  // No state yet: keep publishing the current (initial) command.
  auto low_state = low_state_.GetDataPtr();
  if (!low_state)
    return;

  // Gamepad: mode (L2 / R2 / L1+A) and lateral lock (Y / R1+Y).
  JoystickUpdate();
  UpdateMode();
  UpdateLateralLock();

  // Watchdog faults below override the gamepad mode of this step.
  // Command watchdog fired (this loop stalled): latch damping before
  // publishing again; low_cmd_write keeps damping until the flag is cleared.
  const bool cmd_fault = cmd_fault_;
  if (cmd_fault) {
    EnterDamping();
    LogLine("Control loop resumed: damping until L2 (stand), then L1+A");
  }

  // No policy step on a stale state: damping only.
  LowCmdPtr cmd = StateTimedOut() ? legs_.Damp() : ControlStep(*low_state);
  low_cmd_.SetDataPtr(cmd);
  cmd_stamp_ns_ = NowNs();
  if (cmd_fault)
    cmd_fault_ = false;
}

// Period and compute time of the step that started at start_ns; hands a
// finished window to the status thread every kStatsWindowSec.
void Controller::RecordTiming(int64_t start_ns) {
  const int64_t now_ns = NowNs();
  stats_.step_ms.Add((now_ns - start_ns) * 1e-6);
  if (last_step_ns_ != 0) {
    const double period_ms = (start_ns - last_step_ns_) * 1e-6;
    stats_.period_ms.Add(period_ms);
    if (period_ms > 1.5e-3 * kCtrlPeriodUs)
      ++stats_.late;
  } else {
    stats_start_ns_ = start_ns;
  }
  last_step_ns_ = start_ns;

  const double window_s = (now_ns - stats_start_ns_) * 1e-9;
  if (window_s >= kStatsWindowSec) {
    stats_.window_s = window_s;
    stats_.depth_age_ms = depth_.TakeAgeStats();
    stats_out_.SetData(stats_);
    stats_ = LoopStats();
    stats_start_ns_ = now_ns;
  }
}

// status thread (5 Hz): console output, so it never runs in the control
// loop. Loop timing every kStatsWindowSec; with print_cmd, one terminal line
// with the velocity command, refreshed in place.
void Controller::StatusHandler() {
  if (auto st = stats_out_.GetDataPtr(/*clear=*/true))
    LogLine(FormatStats(*st));
  if (!print_cmd_)
    return;
  auto v = vel_cmd_print_.GetDataPtr();
  if (!v)
    return;
  std::printf("\rcmd  vx %+5.2f m/s  vy %+5.2f m/s  wz %+5.2f rad/s\33[K",
              (*v)[0], (*v)[1], (*v)[2]);
  std::fflush(stdout);
}

std::string Controller::FormatStats(const LoopStats& st) const {
  char buf[256];
  int n = std::snprintf(
      buf, sizeof(buf),
      "loop %.1f Hz: period mean %.2f max %.2f ms, late(>%.0f ms) %d; "
      "step mean %.2f max %.2f ms",
      st.period_ms.n / st.window_s, st.period_ms.Mean(), st.period_ms.max,
      1.5e-3 * kCtrlPeriodUs, st.late, st.step_ms.Mean(), st.step_ms.max);
  if (depth_.Enabled() && n > 0 && n < (int)sizeof(buf)) {
    if (st.depth_age_ms.n > 0)
      std::snprintf(buf + n, sizeof(buf) - n,
                    "; depth age at refresh mean %.0f max %.0f ms",
                    st.depth_age_ms.Mean(), st.depth_age_ms.max);
    else
      std::snprintf(buf + n, sizeof(buf) - n, "; depth age n/a");
  }
  return buf;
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

// True while LowState is older than state_timeout. Damping is forced while
// stale (gamepad mode changes are ignored) and stays latched afterwards.
bool Controller::StateTimedOut() {
  const double age = AgeSec(state_stamp_ns_);
  const bool stale = age > state_timeout_;
  if (stale)
    EnterDamping();
  if (stale && !state_stale_) {
    LogLine("WATCHDOG: no LowState for " + std::to_string(age) +
            " s -> damping");
  } else if (!stale && state_stale_) {
    LogLine("LowState back: damping until L2 (stand), then L1+A");
  }
  state_stale_ = stale;
  return stale;
}

// Same as R2: damping until L2 (stand up) and L1+A (policy) again.
void Controller::EnterDamping() {
  mode_.default_pose = false;
  mode_.ready = false;
}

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
  for (int i = 0; i < 2; ++i)  // vx, vy dead zone
    if (std::fabs(vel_cmd[i]) < cmd_dead_zone_[i])
      vel_cmd[i] = 0.0f;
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
