#include "leg_cmd.hpp"
#include <yaml-cpp/yaml.h>
#include <stdexcept>

namespace {
// Unitree "no position / velocity target" values.
constexpr double PosStopF = (2.146E+9f);
constexpr double VelStopF = (16000.0f);
// Fixed PD gains of the non-policy modes.
constexpr float kStandKp = 40.0f, kStandKd = 0.6f;    // DefaultStand
constexpr float kInterpKp = 40.0f, kInterpKd = 1.0f;  // MoveToDefault
constexpr float kDampKd = 3.0f;                       // Damp
// MoveToDefault: 2 s at the 20 ms control period.
constexpr int kInterpSteps = (int)(2.0f / 0.02f);
}  // namespace

void LegCmd::Init(const YAML::Node& node) {
  motor_idx_ = node["leg_joint2motor_idx"].as<std::vector<int>>();
  default_angles_ = node["default_angles"].as<std::vector<float>>();
  kps_ = node["kps"].as<std::vector<float>>();
  kds_ = node["kds"].as<std::vector<float>>();
  action_scale_ = node["action_scale"].as<float>();
  const size_t n = motor_idx_.size();
  if (n == 0 || default_angles_.size() != n || kps_.size() != n ||
      kds_.size() != n)
    throw std::runtime_error(
        "leg_joint2motor_idx, default_angles, kps and kds must have the same "
        "(non-zero) length");
  interp_start_.assign(motor_idx_.size(), 0.0f);
}

LowCmdPtr LegCmd::Stop() {
  auto low_cmd = std::make_shared<unitree_go::msg::dds_::LowCmd_>();
  for (auto& m : low_cmd->motor_cmd()) {
    m.mode() = 0x01;
    m.q() = PosStopF;
    m.kp() = 0.0f;
    m.dq() = VelStopF;
    m.kd() = 0.0f;
    m.tau() = 0.0f;
  }
  return low_cmd;
}

void LegCmd::ReadJoints(const unitree_go::msg::dds_::LowState_& state,
                        std::vector<float>* q, std::vector<float>* dq) const {
  q->resize(motor_idx_.size());
  dq->resize(motor_idx_.size());
  for (size_t i = 0; i < motor_idx_.size(); ++i) {
    (*q)[i] = state.motor_state()[motor_idx_[i]].q();
    (*dq)[i] = state.motor_state()[motor_idx_[i]].dq();
  }
}

LowCmdPtr LegCmd::FromActions(const std::vector<float>& actions) const {
  std::vector<float> q(motor_idx_.size());
  for (size_t i = 0; i < q.size(); ++i)
    q[i] = actions[i] * action_scale_ + default_angles_[i];
  return Make(q, kps_, kds_);
}

std::vector<float> LegCmd::ToActions(
    const unitree_go::msg::dds_::LowCmd_& cmd) const {
  std::vector<float> actions(motor_idx_.size());
  for (size_t i = 0; i < motor_idx_.size(); ++i) {
    const auto& m = cmd.motor_cmd()[motor_idx_[i]];
    actions[i] =
        m.kp() > 0.0f ? (m.q() - default_angles_[i]) / action_scale_ : 0.0f;
  }
  return actions;
}

LowCmdPtr LegCmd::DefaultStand() const {
  return Make(default_angles_, kStandKp, kStandKd);
}

LowCmdPtr LegCmd::Damp() const {
  return Make(std::vector<float>(motor_idx_.size(), 0.0f), 0.0f, kDampKd);
}

LowCmdPtr LegCmd::MoveToDefault(const unitree_go::msg::dds_::LowState_& state,
                                bool* done) {
  *done = false;
  if (interp_step_ >= kInterpSteps) {
    interp_step_ = 0;
    *done = true;
    return DefaultStand();  // never return an unfilled (zero-gain) command
  }

  if (interp_step_ == 0) {
    for (size_t i = 0; i < motor_idx_.size(); ++i)
      interp_start_[i] = state.motor_state()[motor_idx_[i]].q();
  }

  ++interp_step_;
  float alpha = (float)interp_step_ / (float)kInterpSteps;  // (0, 1]

  std::vector<float> q(motor_idx_.size());
  for (size_t i = 0; i < q.size(); ++i)
    q[i] = (1 - alpha) * interp_start_[i] + alpha * default_angles_[i];
  return Make(q, kInterpKp, kInterpKd);
}

LowCmdPtr LegCmd::Make(const std::vector<float>& q,
                       const std::vector<float>& kp,
                       const std::vector<float>& kd) const {
  auto low_cmd = std::make_shared<unitree_go::msg::dds_::LowCmd_>();
  for (size_t i = 0; i < motor_idx_.size(); ++i) {
    auto& m = low_cmd->motor_cmd()[motor_idx_[i]];
    m.q() = q[i];
    m.kp() = kp[i];
    m.dq() = 0.0f;
    m.kd() = kd[i];
    m.tau() = 0.0f;
  }
  return low_cmd;
}

LowCmdPtr LegCmd::Make(const std::vector<float>& q, float kp, float kd) const {
  return Make(q, std::vector<float>(q.size(), kp),
              std::vector<float>(q.size(), kd));
}
