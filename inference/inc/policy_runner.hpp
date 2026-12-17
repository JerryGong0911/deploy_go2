#ifndef INFERENCE_INC_POLICY_RUNNER_HPP_
#define INFERENCE_INC_POLICY_RUNNER_HPP_

#include <array>
#include <cstddef>
#include <vector>
#include "model.hpp"
#include "obs_buf.hpp"

namespace YAML {
class Node;
}

// Raw (unscaled) robot state of one control step.
struct RobotState {
  std::vector<float> gyro;   // body angular velocity [rad/s], 3
  std::vector<float> quat;   // body orientation [w, x, y, z]
  std::vector<float> q, dq;  // leg joints in policy order
};

// Which network takes the depth image as its 2nd data input.
enum class DepthTarget { kNone, kEncoder, kPolicy };

// The RL networks, in action space:
//   state + last action -> observation -> history -> encoder (-> latent)
//   observation + command + latent -> policy -> action
// Joint-space conversion of actions is done by LegCmd. Single-threaded: used
// by the control thread only (after Init).
class PolicyRunner {
 public:
  // Loads the models (policy_path, encoder_path) and checks their inputs
  // against the config; depth_size = depth.stack_frames * depth.height *
  // depth.width.
  void Init(const YAML::Node& node, DepthTarget depth_target,
            size_t depth_size);

  // One step. vel_cmd = [vx, vy, wz] in m/s, rad/s; depth is ignored for
  // DepthTarget::kNone. The returned action is also fed back as the last
  // action of the next observation.
  const std::vector<float>& Step(const RobotState& state,
                                 const std::array<float, 3>& vel_cmd,
                                 const std::vector<float>& depth);

  // Overwrite the last action fed back into the next observation (used when
  // the policy output was not executed).
  void SetLastAction(const std::vector<float>& action) { action_ = action; }

 private:
  void CheckModelInputs(size_t depth_size) const;
  std::vector<float> ComputeObs(const RobotState& state) const;
  std::vector<float> RunEncoder(const std::vector<float>& obs_history,
                                const std::vector<float>& depth);
  std::vector<float> RunPolicy(std::vector<float> obs,
                               const std::array<float, 3>& vel_cmd,
                               const std::vector<float>& latent,
                               const std::vector<float>& depth);

  Model policy_, encoder_;
  ObsBuf history_;
  DepthTarget depth_target_ = DepthTarget::kNone;

  std::vector<float> default_angles_, cmd_scale_;
  float ang_vel_scale_ = 0, dof_pos_scale_ = 0, dof_vel_scale_ = 0;
  int num_obs_ = 0, num_actions_ = 0, history_len_ = 0;

  std::vector<float> action_;  // last action, zeros at start
};

#endif  // INFERENCE_INC_POLICY_RUNNER_HPP_
