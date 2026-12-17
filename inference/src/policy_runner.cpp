#include "policy_runner.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <stdexcept>
#include <string>
#include "utilities.hpp"

void PolicyRunner::Init(const YAML::Node& node, DepthTarget depth_target,
                        size_t depth_size) {
  depth_target_ = depth_target;

  default_angles_ = node["default_angles"].as<std::vector<float>>();
  cmd_scale_ = node["cmd_scale"].as<std::vector<float>>();
  ang_vel_scale_ = node["ang_vel_scale"].as<float>();
  dof_pos_scale_ = node["dof_pos_scale"].as<float>();
  dof_vel_scale_ = node["dof_vel_scale"].as<float>();
  // One action per leg joint; observation layout as in ComputeObs.
  num_actions_ = (int)default_angles_.size();
  num_obs_ = 6 + 3 * num_actions_;
  // Frames of observation history fed to the encoder. MLP encoders use a
  // stacked window (5); a recurrent (GRU) encoder usually takes 1 frame and
  // carries the past in its hidden state.
  history_len_ = node["obs_history_len"].as<int>(5);

  action_.assign(num_actions_, 0.0f);
  history_.Init(history_len_, num_obs_);

  policy_.Init(node["policy_path"].as<std::string>());
  encoder_.Init(node["encoder_path"].as<std::string>());
  CheckModelInputs(depth_size);
}

const std::vector<float>& PolicyRunner::Step(
    const RobotState& state, const std::array<float, 3>& vel_cmd,
    const std::vector<float>& depth) {
  std::vector<float> obs = ComputeObs(state);
  history_.Insert(obs);
  const auto latent = RunEncoder(history_.GetFlattenedData(), depth);
  action_ = RunPolicy(std::move(obs), vel_cmd, latent, depth);
  return action_;
}

// Fail at startup, not in the control loop, if the models and the config
// disagree about which network takes which inputs.
void PolicyRunner::CheckModelInputs(size_t depth_size) const {
  auto expect_inputs = [](const Model& m, const char* name, size_t n) {
    if (m.NumInputs() != n)
      throw std::runtime_error(
          std::string(name) + " model has " + std::to_string(m.NumInputs()) +
          " data inputs, config expects " + std::to_string(n) +
          " (check depth.enable / depth.target)");
  };
  expect_inputs(encoder_, "encoder",
                depth_target_ == DepthTarget::kEncoder ? 2 : 1);
  expect_inputs(policy_, "policy",
                depth_target_ == DepthTarget::kPolicy ? 2 : 1);

  if (encoder_.InputSize(0) != (size_t)(history_len_ * num_obs_))
    throw std::runtime_error(
        "encoder input size " + std::to_string(encoder_.InputSize(0)) +
        " != obs_history_len (" + std::to_string(history_len_) +
        ") * observation size (" + std::to_string(num_obs_) + ")");

  if (depth_target_ != DepthTarget::kNone) {
    const Model& m =
        depth_target_ == DepthTarget::kEncoder ? encoder_ : policy_;
    if (m.InputSize(1) != depth_size)
      throw std::runtime_error("depth input size " +
                               std::to_string(m.InputSize(1)) +
                               " != depth.stack_frames * depth.height * "
                               "depth.width (" +
                               std::to_string(depth_size) + ")");
  }
}

// Scaled observation: [gyro(3), gravity(3), q(n), dq(n), last action(n)].
std::vector<float> PolicyRunner::ComputeObs(const RobotState& state) const {
  std::vector<float> obs(num_obs_);
  const auto gravity = GetGravityOrientation(state.quat);

  for (int i = 0; i < 3; ++i)
    obs[i] = ang_vel_scale_ * state.gyro[i];
  std::copy(gravity.begin(), gravity.end(), obs.begin() + 3);
  for (size_t i = 0; i < state.q.size(); ++i) {
    obs[6 + i] = dof_pos_scale_ * (state.q[i] - default_angles_[i]);
    obs[6 + num_actions_ + i] = dof_vel_scale_ * state.dq[i];
  }
  std::copy(action_.begin(), action_.end(),
            obs.begin() + 6 + 2 * num_actions_);
  return obs;
}

// Encoder inputs: (obs history[, depth]) -> latent.
std::vector<float> PolicyRunner::RunEncoder(
    const std::vector<float>& obs_history, const std::vector<float>& depth) {
  std::vector<std::vector<float>> inputs{obs_history};
  if (depth_target_ == DepthTarget::kEncoder)
    inputs.push_back(depth);
  return encoder_.Forward(inputs);
}

// Policy inputs: ([obs, scaled command, latent][, depth]) -> action.
std::vector<float> PolicyRunner::RunPolicy(std::vector<float> obs,
                                           const std::array<float, 3>& vel_cmd,
                                           const std::vector<float>& latent,
                                           const std::vector<float>& depth) {
  for (int i = 0; i < 3; ++i)
    obs.push_back(vel_cmd[i] * cmd_scale_[i]);
  obs.insert(obs.end(), latent.begin(), latent.end());
  std::vector<std::vector<float>> inputs{std::move(obs)};
  if (depth_target_ == DepthTarget::kPolicy)
    inputs.push_back(depth);
  return policy_.Forward(inputs);
}
