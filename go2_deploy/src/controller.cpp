#include "go2_deploy/controller.hpp"
#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <nlohmann/json.hpp>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include "go2_deploy/unlities.hpp"

using namespace std::chrono_literals;

namespace {

// "package://<pkg>/<path>" -> <share dir of <pkg>>/<path>; anything else is
// used as a filesystem path.
std::string ResolvePath(const std::string& path) {
  const std::string prefix = "package://";
  if (path.rfind(prefix, 0) != 0)
    return path;
  const std::string rest = path.substr(prefix.size());
  const auto slash = rest.find('/');
  if (slash == std::string::npos || slash == 0)
    throw std::runtime_error("Bad package URI: " + path);
  return ament_index_cpp::get_package_share_directory(rest.substr(0, slash)) +
         rest.substr(slash);
}

// Declares a parameter that has to be supplied (params file or -p): a robot
// controller must not silently fall back to built-in gains. The parameter
// takes the type of the supplied value; a wrong type (e.g. "20" instead of
// "20.0" for a double) fails here with the parameter name in the message.
// Works on Foxy and Humble (no declare_parameter<T>(name) without default).
template <typename T>
T RequireParam(rclcpp::Node& node, const std::string& name) {
  const auto& overrides =
      node.get_node_parameters_interface()->get_parameter_overrides();
  const auto it = overrides.find(name);
  if (it == overrides.end())
    throw std::runtime_error(
        "Missing parameter '" + name +
        "' (see go2_deploy_bringup/config/node_params.yaml)");
  const rclcpp::ParameterValue& value = node.declare_parameter(name, it->second);
  try {
    return value.get<T>();
  } catch (const rclcpp::ParameterTypeException& e) {
    throw std::runtime_error("Parameter '" + name + "': " + e.what());
  }
}

std::vector<float> RequireFloats(rclcpp::Node& node, const std::string& name,
                                 size_t size) {
  const auto v = RequireParam<std::vector<double>>(node, name);
  if (v.size() != size)
    throw std::runtime_error("Parameter '" + name + "' must have " +
                             std::to_string(size) + " elements, got " +
                             std::to_string(v.size()));
  return {v.begin(), v.end()};
}

}  // namespace

Controller::Controller() : rclcpp::Node("go2_deploy") {
  real_robot_ = RequireParam<bool>(*this, "real_robot");
  dryrun_ = RequireParam<bool>(*this, "dryrun");
  policy_path_ = ResolvePath(RequireParam<std::string>(*this, "policy_path"));
  encoder_path_ =
      ResolvePath(RequireParam<std::string>(*this, "encoder_path"));
  lowcmd_topic_ = RequireParam<std::string>(*this, "lowcmd_topic");
  if (dryrun_) {
    // Unique topic nobody listens to (as in instinct_onboard): the whole
    // pipeline runs, but no command reaches the motors.
    lowcmd_topic_ +=
        "_dryrun_" + std::to_string(std::random_device{}() % 65536);
  }
  lowstate_topic_ = RequireParam<std::string>(*this, "lowstate_topic");
  joystick_topic_ = RequireParam<std::string>(*this, "joystick_topic");

  num_actions_ = static_cast<int>(RequireParam<int64_t>(*this, "num_actions"));
  num_obs_ = static_cast<int>(RequireParam<int64_t>(*this, "num_obs"));
  if (num_actions_ <= 0 || num_obs_ <= 0)
    throw std::runtime_error("num_actions and num_obs must be positive");
  const size_t n = static_cast<size_t>(num_actions_);

  const auto motor_idx =
      RequireParam<std::vector<int64_t>>(*this, "leg_joint2motor_idx");
  if (motor_idx.size() != n)
    throw std::runtime_error(
        "Parameter 'leg_joint2motor_idx' must have num_actions elements");
  motor_idx_.clear();
  for (int64_t idx : motor_idx) {
    if (idx < 0 || idx >= 12)  // Go2 leg motors are 0..11
      throw std::runtime_error("Bad motor index in 'leg_joint2motor_idx': " +
                               std::to_string(idx));
    motor_idx_.push_back(static_cast<int>(idx));
  }
  kps_ = RequireFloats(*this, "kps", n);
  kds_ = RequireFloats(*this, "kds", n);
  init_pos_ = RequireFloats(*this, "default_angles", n);
  max_cmd_ = RequireFloats(*this, "max_cmd_slope", 3);
  cmd_scale_ = RequireFloats(*this, "cmd_scale", 3);

  ang_vel_scale_ = RequireParam<double>(*this, "ang_vel_scale");
  dof_pos_scale_ = RequireParam<double>(*this, "dof_pos_scale");
  dof_vel_scale_ = RequireParam<double>(*this, "dof_vel_scale");
  action_scale_ = RequireParam<double>(*this, "action_scale");
  yaw_track_gain_ = RequireParam<double>(*this, "yaw_track_gain");
  yaw_cmd_deadband_ = RequireParam<double>(*this, "yaw_cmd_deadband");
  yaw_lock_rate_ = RequireParam<double>(*this, "yaw_lock_rate");

  cmd_.assign(3, 0.0f);
  obs_.gyro.assign(3, 0.0f);
  obs_.accel.assign(3, 0.0f);
  obs_.q.assign(num_actions_, 0.0f);
  obs_.dq.assign(num_actions_, 0.0f);
  obs_.actions.assign(num_actions_, 0.0f);
  interp_start_.assign(motor_idx_.size(), 0.0f);

  // The DDS domain / interface come from the environment (ROS_DOMAIN_ID,
  // CYCLONEDDS_URI), normally set by launch/go2_deploy.launch.py.
  const char* domain = std::getenv("ROS_DOMAIN_ID");
  RCLCPP_INFO(get_logger(), "Mode: %s (ROS_DOMAIN_ID=%s)",
              real_robot_ ? "REAL ROBOT" : "SIMULATION",
              domain ? domain : "unset (0)");

  InitLowCmd();
  obs_history_buf_.Init(5, num_obs_);
  RCLCPP_INFO(get_logger(), "Policy: %s", policy_path_.c_str());
  policy_.Init(policy_path_);
  RCLCPP_INFO(get_logger(), "Encoder: %s", encoder_path_.c_str());
  encoder_.Init(encoder_path_);

  cmd_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  ctrl_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  sub_group_ =
      create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  lowcmd_publisher_ =
      create_publisher<unitree_go::msg::LowCmd>(lowcmd_topic_, 10);

  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = sub_group_;
  lowstate_subscriber_ = create_subscription<unitree_go::msg::LowState>(
      lowstate_topic_, 10,
      [this](unitree_go::msg::LowState::SharedPtr msg) {
        LowStateMsgHandler(msg);
      },
      sub_options);
  joystick_subscriber_ =
      create_subscription<unitree_go::msg::WirelessController>(
          joystick_topic_, 10,
          [this](unitree_go::msg::WirelessController::SharedPtr msg) {
            JoystickMsgHandler(msg);
          },
          sub_options);

  if (dryrun_)
    RCLCPP_WARN(get_logger(),
                "DRYRUN: publishing lowcmd to '%s', the motors "
                "receive nothing and sport mode is left running.",
                lowcmd_topic_.c_str());
  else
    RCLCPP_WARN(get_logger(), "Publishing lowcmd to '%s', please keep safe.",
                lowcmd_topic_.c_str());

  // The sport / motion-switcher services only exist on the real robot. In
  // dryrun they are left alone (StandDown would lie the robot down).
  if (real_robot_ && !dryrun_) {
    sc_ = std::make_unique<ApiClient>(this, "sport");
    msc_ = std::make_unique<ApiClient>(this, "motion_switcher");
  }
}

Controller::~Controller() {
  // Normally Stop() has already run; make sure no timer outlives the members
  // its callback uses.
  for (auto* timer : {&low_ctrl_timer_, &fsm_timer_, &low_cmd_write_timer_})
    if (*timer)
      (*timer)->cancel();
}

bool Controller::Start(const std::function<bool()>& stop_requested) {
  // Wait for LowState only; the joystick is optional (e.g. sim without pad).
  RCLCPP_INFO(get_logger(), "Waiting for LowState on %s ...",
              lowstate_topic_.c_str());
  while (!low_state_.GetDataPtr()) {
    if (stop_requested() || !rclcpp::ok())
      return false;
    std::this_thread::sleep_for(100ms);
  }
  RCLCPP_INFO(get_logger(), "Get LowState Succeeded.");

  // Release the built-in locomotion controller so it does not fight lowcmd.
  // A failed query is retried: it must not be mistaken for "released".
  int status;
  while (real_robot_ && !dryrun_ && (status = QueryMotionStatus()) != 0) {
    if (stop_requested() || !rclcpp::ok())
      return false;
    if (status == 1) {
      RCLCPP_INFO(get_logger(),
                  "Try to deactivate the motion control-related service.");
      sc_->Call(kSportApiStandDown);
      int32_t ret = msc_->Call(kMotionSwitcherApiReleaseMode);
      if (ret == 0)
        RCLCPP_INFO(get_logger(), "ReleaseMode succeeded.");
      else
        RCLCPP_WARN(get_logger(), "ReleaseMode failed. Error code: %d", ret);
    }
    std::this_thread::sleep_for(1s);
  }
  if (stop_requested())
    return false;

  low_cmd_write_timer_ = create_wall_timer(
      2ms, [this] { LowCmdWriteHandler(); }, cmd_group_);
  fsm_timer_ = create_wall_timer(
      10ms, [this] { FSMHandler(); }, ctrl_group_);
  low_ctrl_timer_ = create_wall_timer(
      20ms, [this] { LowCtrlHandler(); }, ctrl_group_);
  started_ = true;

  RCLCPP_INFO(get_logger(), "Controller initialized.");
  return true;
}

// Safe shutdown: stop the control timers, keep publishing a damping command
// for kShutdownDampSec so the robot settles to the ground, then stop
// publishing.
void Controller::Stop() {
  constexpr int kShutdownDampSec = 3;
  if (!started_)
    return;

  {
    std::lock_guard<std::mutex> lock(ctrl_mutex_);  // wait for a running step
    stopping_ = true;
    low_ctrl_timer_->cancel();  // no more policy / FSM output
    fsm_timer_->cancel();
    low_cmd_.SetDataPtr(Damp());
  }

  RCLCPP_INFO(get_logger(), "Damping for %d s...", kShutdownDampSec);
  std::this_thread::sleep_for(std::chrono::seconds(kShutdownDampSec));
  low_cmd_write_timer_->cancel();
  started_ = false;
  RCLCPP_INFO(get_logger(), "Controller Done");
}

void Controller::InitLowCmd() {
  auto low_cmd = std::make_shared<unitree_go::msg::LowCmd>();

  for (int i = 0; i < 20; ++i) {
    low_cmd->motor_cmd[i].mode = (0x01);
    low_cmd->motor_cmd[i].q = (PosStopF);
    low_cmd->motor_cmd[i].kp = 0.0f;
    low_cmd->motor_cmd[i].dq = (VelStopF);
    low_cmd->motor_cmd[i].kd = 0.0f;
    low_cmd->motor_cmd[i].tau = 0.0f;
  }
  low_cmd_.SetDataPtr(low_cmd);
}

LowCmdPtr Controller::Damp() {
  auto low_cmd = std::make_shared<unitree_go::msg::LowCmd>();

  for (int i = 0; i < 20; ++i) {
    low_cmd->motor_cmd[i].q = 0.0f;
    low_cmd->motor_cmd[i].kp = 0.0f;
    low_cmd->motor_cmd[i].dq = 0.0f;
    low_cmd->motor_cmd[i].kd = 3.0f;
    low_cmd->motor_cmd[i].tau = 0.0f;
  }
  return low_cmd;
}

// The policy runs every step (shadow mode) to keep the observation history
// and latent current. When its output is NOT executed, overwrite the "last
// action" fed back into the observation with the action equivalent of the
// command that was actually sent, so the history stays self-consistent.
// Joints without a position target (kp == 0, e.g. damping) map to 0.
void Controller::SetExecutedActions(const LowCmdPtr& cmd) {
  for (size_t i = 0; i < motor_idx_.size(); ++i) {
    const auto& m = cmd->motor_cmd[motor_idx_[i]];
    obs_.actions[i] = m.kp > 0.0f ? (m.q - init_pos_[i]) / action_scale_ : 0.0f;
  }
}

// Yaw-rate command with heading hold.
//  - Stick turning (|w_set| > yaw_cmd_deadband): pass w_set straight through
//    and unlock the heading.
//  - Stick released, robot still turning (|gyro_z| >= yaw_lock_rate): command
//    0 and let ref_yaw follow the yaw, so the heading is not latched mid-coast
//    (which would pull the robot back by the coast distance).
//  - Robot has stopped: latch ref_yaw once, then hold it with
//      ang_vel = clip(gain * wrap_to_pi(ref_yaw - yaw), -max, max)
//    Keep gain <~ 1 / (2 * tau), tau = the policy's yaw-rate response time
//    constant, or the heading oscillates around the reference.
// The stick is low-pass filtered (joystick.hpp), so "released" needs the
// deadband rather than w_set == 0. The error is wrapped to [-pi, pi] so it
// does not jump when the yaw crosses +-pi, and the robot always turns back
// the short way.
float Controller::HeadingCommand(float yaw_rate_setpoint, float yaw,
                                 float gyro_z) {
  const float max_rate = max_cmd_[2];

  if (std::fabs(yaw_rate_setpoint) > yaw_cmd_deadband_) {
    heading_locked_ = false;
    return std::clamp(yaw_rate_setpoint, -max_rate, max_rate);
  }

  if (!heading_locked_) {
    ref_yaw_ = yaw;
    if (std::fabs(gyro_z) >= yaw_lock_rate_)
      return 0.0f;  // still coasting: let it stop before latching
    heading_locked_ = true;
  }

  return std::clamp(yaw_track_gain_ * Wrap2Pi(ref_yaw_ - yaw), -max_rate,
                    max_rate);
}

LowCmdPtr Controller::Forward() {
  auto low_cmd = std::make_shared<unitree_go::msg::LowCmd>();
  auto low_state = low_state_.GetDataPtr();

  for (size_t i = 0; i < motor_idx_.size(); ++i) {
    obs_.q[i] = low_state->motor_state[motor_idx_[i]].q;
    obs_.dq[i] = low_state->motor_state[motor_idx_[i]].dq;
  }
  for (int i = 0; i < 3; ++i)
    obs_.gyro[i] = low_state->imu_state.gyroscope[i];

  obs_.quat.assign(low_state->imu_state.quaternion.begin(),
                   low_state->imu_state.quaternion.end());

  std::vector<float> obs_vector = ComputeObs();
  obs_history_buf_.Insert(obs_vector);
  obs_history_ = obs_history_buf_.GetFlattenedData();

  cmd_[0] = gamepad_.ly * max_cmd_[0] * cmd_scale_[0];
  cmd_[1] = -gamepad_.lx * max_cmd_[1] * cmd_scale_[1];
  cmd_[2] = HeadingCommand(-gamepad_.rx * max_cmd_[2], GetYaw(obs_.quat),
                           low_state->imu_state.gyroscope[2]) *
            cmd_scale_[2];
  auto latent = encoder_.Forward(obs_history_);
  obs_vector.insert(obs_vector.end(), cmd_.begin(), cmd_.end());
  obs_vector.insert(obs_vector.end(), latent.begin(), latent.end());
  obs_.actions = policy_.Forward(obs_vector);

  for (size_t i = 0; i < motor_idx_.size(); ++i) {
    low_cmd->motor_cmd[motor_idx_[i]].q =
        obs_.actions[i] * action_scale_ + init_pos_[i];
    low_cmd->motor_cmd[motor_idx_[i]].kp = kps_[i];
    low_cmd->motor_cmd[motor_idx_[i]].dq = 0.0f;
    low_cmd->motor_cmd[motor_idx_[i]].kd = kds_[i];
    low_cmd->motor_cmd[motor_idx_[i]].tau = 0.0f;
  }
  return low_cmd;
}

// Linear interpolation from the joint positions at the start of the move to
// the default pose over 2 s. interp_step_ is reset by LowCtrlHandler whenever
// another mode runs, so every new request starts from the current pose.
LowCmdPtr Controller::MoveToDefault() {
  static const int kInterpSteps = (int)(2.0f / 0.02f);

  if (interp_step_ >= kInterpSteps) {
    interp_step_ = 0;
    ready_ = true;
    return DefaultStand();  // never return an unfilled (zero-gain) command
  }

  if (interp_step_ == 0) {
    auto low_state = low_state_.GetDataPtr();
    for (size_t i = 0; i < motor_idx_.size(); ++i)
      interp_start_[i] = low_state->motor_state[motor_idx_[i]].q;
  }

  ++interp_step_;
  float alpha = (float)interp_step_ / (float)kInterpSteps;  // (0, 1]

  auto low_cmd = std::make_shared<unitree_go::msg::LowCmd>();
  for (size_t i = 0; i < motor_idx_.size(); ++i) {
    low_cmd->motor_cmd[motor_idx_[i]].q =
        (1 - alpha) * interp_start_[i] + alpha * init_pos_[i];
    low_cmd->motor_cmd[motor_idx_[i]].kp = 40.f;
    low_cmd->motor_cmd[motor_idx_[i]].dq = 0.0f;
    low_cmd->motor_cmd[motor_idx_[i]].kd = 1.f;
    low_cmd->motor_cmd[motor_idx_[i]].tau = 0.0f;
  }
  return low_cmd;
}

LowCmdPtr Controller::DefaultStand() {
  auto low_cmd = std::make_shared<unitree_go::msg::LowCmd>();
  for (size_t i = 0; i < motor_idx_.size(); ++i) {
    low_cmd->motor_cmd[motor_idx_[i]].q = init_pos_[i];
    low_cmd->motor_cmd[motor_idx_[i]].kp = 40.0f;
    low_cmd->motor_cmd[motor_idx_[i]].dq = 0.0f;
    low_cmd->motor_cmd[motor_idx_[i]].kd = 0.6f;
    low_cmd->motor_cmd[motor_idx_[i]].tau = 0.0f;
  }
  return low_cmd;
}

void Controller::FSMHandler() {
  JoystickUpdate();

  if (gamepad_.L2.pressed) {
    default_ = true;
  } else if (gamepad_.R2.pressed) {
    default_ = false;
    ready_ = false;
  } else if (gamepad_.A.pressed && gamepad_.L1.pressed) {
    if (ready_) {
      move_ = true;
      default_ = false;
    }
  }
}

void Controller::LowCtrlHandler() {
  std::lock_guard<std::mutex> lock(ctrl_mutex_);
  if (stopping_)
    return;

  // No state yet: keep publishing the current (initial) command.
  if (!low_state_.GetDataPtr())
    return;

  // Snapshot the flags once so this step sees a consistent mode.
  const bool is_default = default_, is_move = move_, is_ready = ready_;

  // Run the policy every step so history/latent are current at hand-over.
  // An inference failure would otherwise escape from the executor thread and
  // kill the process; damp and stop the controller instead.
  LowCmdPtr policy_cmd;
  try {
    policy_cmd = Forward();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(), "Policy step failed, damping: %s", e.what());
    stopping_ = true;
    low_cmd_.SetDataPtr(Damp());
    return;
  }

  LowCmdPtr target_cmd;
  bool interpolating = false;
  if (is_default) {
    if (is_ready) {
      target_cmd = DefaultStand();
    } else {
      target_cmd = MoveToDefault();
      interpolating = true;
    }
  } else if (is_move && is_ready) {
    target_cmd = policy_cmd;
  } else {
    target_cmd = Damp();
  }

  // Never execute a non-finite policy output. In shadow mode it is harmless:
  // SetExecutedActions below overwrites the actions fed back into the obs.
  if (target_cmd == policy_cmd &&
      !std::all_of(obs_.actions.begin(), obs_.actions.end(),
                   [](float a) { return std::isfinite(a); })) {
    RCLCPP_ERROR(get_logger(), "Policy output is not finite, damping.");
    stopping_ = true;
    low_cmd_.SetDataPtr(Damp());
    return;
  }

  if (target_cmd != policy_cmd) {
    SetExecutedActions(target_cmd);  // policy output was not executed
    heading_locked_ = false;         // re-latch the heading on hand-over
  }
  if (!interpolating)
    interp_step_ = 0;  // next MoveToDefault starts fresh from the current pose
  low_cmd_.SetDataPtr(target_cmd);
}

// The message is copied: rclcpp does not promise it is not reused.
void Controller::LowStateMsgHandler(unitree_go::msg::LowState::SharedPtr msg) {
  low_state_.SetData(*msg);
}

void Controller::JoystickMsgHandler(
    unitree_go::msg::WirelessController::SharedPtr msg) {
  joystick_.SetData(*msg);
}

void Controller::JoystickUpdate() {
  auto joystick_ptr = joystick_.GetDataPtr();
  xRockerBtnDataStruct key_data;

  if (joystick_ptr == nullptr)
    return;

  key_data.lx = joystick_ptr->lx;
  key_data.rx = joystick_ptr->rx;
  key_data.ry = joystick_ptr->ry;
  key_data.ly = joystick_ptr->ly;
  key_data.btn.value = joystick_ptr->keys;
  gamepad_.update(key_data);
}

void Controller::LowCmdWriteHandler() {
  if (auto low_cmd_ptr = low_cmd_.GetDataPtr()) {
    low_cmd_ptr->head[0] = 0xFE;
    low_cmd_ptr->head[1] = 0xEF;
    low_cmd_ptr->level_flag = 0xFF;
    low_cmd_ptr->gpio = 0;

    for (auto& cmd : low_cmd_ptr->motor_cmd) {
      cmd.mode = 0x01;
    }

    GetCrc(*low_cmd_ptr);
    lowcmd_publisher_->publish(*low_cmd_ptr);
  }
}

// 1: a locomotion service is active, 0: released, -1: the query failed.
int Controller::QueryMotionStatus() {
  std::string data;
  int32_t ret = msc_->Call(kMotionSwitcherApiCheckMode, "", &data);
  if (ret != 0) {
    RCLCPP_WARN(get_logger(), "CheckMode failed. Error code: %d", ret);
    return -1;
  }

  std::string motion_name;
  try {
    motion_name = nlohmann::json::parse(data).value("name", "");
  } catch (const std::exception& e) {
    RCLCPP_WARN(get_logger(), "CheckMode: bad response '%s': %s", data.c_str(),
                e.what());
    return -1;
  }
  RCLCPP_INFO(get_logger(), "CheckMode succeeded.");

  if (motion_name.empty()) {
    RCLCPP_INFO(get_logger(),
                "The motion control-related service is deactivated.");
    return 0;
  }
  RCLCPP_INFO(get_logger(), "Service is activate: %s", motion_name.c_str());
  return 1;
}

std::vector<float> Controller::ComputeObs() {
  std::vector<float> obs(num_obs_);

  for (size_t i = 0; i < motor_idx_.size(); ++i) {
    obs_.q[i] = dof_pos_scale_ * (obs_.q[i] - init_pos_[i]);
    obs_.dq[i] = dof_vel_scale_ * obs_.dq[i];
  }
  for (int i = 0; i < 3; ++i)
    obs_.gyro[i] = ang_vel_scale_ * obs_.gyro[i];
  obs_.accel = GetGravityOrientation(obs_.quat);

  std::copy(obs_.gyro.begin(), obs_.gyro.end(), obs.begin());
  std::copy(obs_.accel.begin(), obs_.accel.end(), obs.begin() + 3);
  std::copy(obs_.q.begin(), obs_.q.end(), obs.begin() + 6);
  std::copy(obs_.dq.begin(), obs_.dq.end(), obs.begin() + 6 + num_actions_);
  std::copy(obs_.actions.begin(), obs_.actions.end(),
            obs.begin() + 6 + 2 * num_actions_);

  return obs;
}
