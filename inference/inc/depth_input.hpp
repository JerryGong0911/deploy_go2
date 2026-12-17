#ifndef INFERENCE_INC_DEPTH_INPUT_HPP_
#define INFERENCE_INC_DEPTH_INPUT_HPP_

#include <chrono>
#include <string>
#include <unitree/idl/go2/HeightMap_.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <vector>
#include "data_buffer.hpp"
#include "loop_stats.hpp"

namespace YAML {
class Node;
}

// Depth network input (the "depth" block in go2.yaml). Images arrive over DDS
// already processed (go2_depth_pub_real on the robot, unitree_mujoco in sim);
// here they are only checked and held for the control loop.
//
// Threads: the DDS callback stores the latest frame; Update() and Input() run
// in the control thread.
class DepthInput {
 public:
  DepthInput() = default;
  DepthInput(const DepthInput&) = delete;
  DepthInput& operator=(const DepthInput&) = delete;

  // Reads the config (node may be undefined = disabled).
  void Init(const YAML::Node& node, bool real_robot);
  // Subscribes to depth.topic, unless disabled or zero_input.
  void Subscribe();
  // Real robot: block until the first frame. Simulation: the input stays
  // zero until one arrives.
  void WaitFirstFrame();
  // Control thread: every update_interval steps push the latest frame into
  // the stack and rebuild Input().
  void Update();

  bool Enabled() const { return enable_; }
  bool ToEncoder() const { return to_encoder_; }  // false: policy's input
  // Network input [stack_frames, height, width] row-major (frames as
  // channels, oldest to newest), floats in [0, 1]; zeros until frames
  // arrive (and always with zero_input). Empty when disabled.
  const std::vector<float>& Input() const { return input_; }

  // Control thread: capture -> refresh age of the frames taken into Input()
  // since the last call (from the message stamp, wall clock; frames without
  // a usable stamp are not counted).
  RunningStat TakeAgeStats();

 private:
  struct Frame {
    std::vector<float> data;
    std::chrono::steady_clock::time_point received;
    double stamp = 0.0;  // capture time, wall clock [s]; 0 = unknown
  };

  void MsgHandler(const void* message);
  std::string Validate(const unitree_go::msg::dds_::HeightMap_& msg) const;
  void CheckSource(const std::string& frame_id);
  void WarnIfStale(const Frame& frame);

  // Config.
  bool enable_ = false;
  bool real_robot_ = false;
  bool to_encoder_ = false;
  bool zero_ = false;  // zero_input: feed all-zero depth (blind test)
  std::string topic_;
  int width_ = 0, height_ = 0;  // expected network input size
  int update_interval_ = 1;     // control steps per refresh
  int stack_frames_ = 1;        // frames stacked as input channels
  int frame_stride_ = 1;        // refreshes between stacked frames
  float timeout_ = 0.5f;        // s without a new frame before warning

  DataBuffer<Frame> frame_;  // latest frame from the DDS thread

  // DDS thread only.
  std::chrono::steady_clock::time_point err_warn_;
  std::string source_;  // frame_id of the last frame ("sim" / "real")

  // Control thread only.
  // Last (stack_frames - 1) * frame_stride + 1 refreshes, oldest first;
  // input_ takes every frame_stride-th of them, ending with the newest.
  std::vector<std::vector<float>> ring_;
  std::vector<float> input_;  // held between refreshes
  int step_ = 0;
  RunningStat age_ms_;
  std::chrono::steady_clock::time_point stale_warn_;

  // Last member, so it is destroyed (callback stopped) before the state the
  // callback uses.
  unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::HeightMap_>
      subscriber_;
};

#endif  // INFERENCE_INC_DEPTH_INPUT_HPP_
