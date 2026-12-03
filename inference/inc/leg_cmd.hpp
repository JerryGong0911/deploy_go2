#ifndef INFERENCE_INC_LEG_CMD_HPP_
#define INFERENCE_INC_LEG_CMD_HPP_

#include <memory>
#include <unitree/idl/go2/LowCmd_.hpp>
#include <unitree/idl/go2/LowState_.hpp>
#include <vector>

namespace YAML {
class Node;
}

using LowCmdPtr = std::shared_ptr<unitree_go::msg::dds_::LowCmd_>;

// Joint space of the legs: maps the leg joints (policy order) to the motor
// slots of LowState / LowCmd (leg_joint2motor_idx) and builds the command of
// each mode. Commands fill the leg slots only; the other slots stay zero.
class LegCmd {
 public:
  // leg_joint2motor_idx, default_angles, kps, kds, action_scale.
  void Init(const YAML::Node& node);

  // Initial command: all motors off.
  static LowCmdPtr Stop();

  // Leg joint positions / velocities in policy order.
  void ReadJoints(const unitree_go::msg::dds_::LowState_& state,
                  std::vector<float>* q, std::vector<float>* dq) const;

  // Policy: target = action * action_scale + default_angles, gains kps / kds.
  LowCmdPtr FromActions(const std::vector<float>& actions) const;
  // Inverse of FromActions for the command actually sent; joints without a
  // position target (kp == 0, e.g. damping) map to 0.
  std::vector<float> ToActions(const unitree_go::msg::dds_::LowCmd_& cmd) const;

  // Hold the default pose.
  LowCmdPtr DefaultStand() const;
  // Zero position gain, damping only.
  LowCmdPtr Damp() const;
  // Linear interpolation from the pose at the first call to the default pose
  // over 2 s; *done is set on the step that reaches it (and the progress is
  // reset).
  LowCmdPtr MoveToDefault(const unitree_go::msg::dds_::LowState_& state,
                          bool* done);
  // The next MoveToDefault starts fresh from the current pose.
  void ResetMoveToDefault() { interp_step_ = 0; }

 private:
  // Leg joint i: position target q[i] with gains kp[i], kd[i]; dq = tau = 0.
  LowCmdPtr Make(const std::vector<float>& q, const std::vector<float>& kp,
                 const std::vector<float>& kd) const;
  LowCmdPtr Make(const std::vector<float>& q, float kp, float kd) const;

  std::vector<int> motor_idx_;
  std::vector<float> default_angles_, kps_, kds_;
  float action_scale_ = 0.0f;

  // MoveToDefault progress (control thread only).
  int interp_step_ = 0;              // 0 = not started
  std::vector<float> interp_start_;  // joint positions when it began
};

#endif  // INFERENCE_INC_LEG_CMD_HPP_
