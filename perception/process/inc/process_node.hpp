#ifndef PERCEPTION_PROCESS_PROCESS_NODE_HPP_
#define PERCEPTION_PROCESS_PROCESS_NODE_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <unitree/idl/ros2/String_.hpp>
#include <vector>
#include "blind_detector.hpp"
#include "depth_config.hpp"
#include "depth_processor.hpp"
#include "frames.hpp"
#include "grid_writer.hpp"
#include "node.hpp"
#include "process_stats.hpp"
#include "rs_filter_chain.hpp"
#include "topic_writer.hpp"

// After processing ("process" node): takes the newest raw frame from the
// CameraNode -> blind check on the raw image (depth.real.blind; blind:
// all-zero depth, nothing below runs) -> librealsense filters on the full
// image (depth.real.rs_filters) -> DepthProcessor (crop + resize to the
// training FOV, training preprocessing) -> depth.topic (the network input,
// see grid_writer.hpp; frame_id "real"). A new camera session (restart) sets
// the intrinsics again (fatal if the training FOV does not fit), rebuilds
// the filters (temporal history) and resets the blind check.
//
// Publishes per frame on <topic_prefix>/processed/info (std_msgs String_,
// JSON):
//   blind             blind check state (only with depth.real.blind.enable)
//   raw_invalid       invalid fraction (0 / closer than near_clip) of the raw
//                     image inside the training crop (what the blind check
//                     uses; computed with the check off too)
//   filtered_invalid  same after the filters (raw_invalid - filtered_invalid
//                     = what they filled); only with filters on
//   wait_ms           received by the CameraNode -> processing starts
//   filter_ms         librealsense filters (full image)
//   process_ms        DepthProcessor
//   latency_ms        capture -> published
// and the 5 s summary on stdout ([process], ProcessStats). While the debug
// sink (the DebugNode) is active, every frame (raw + filtered) is handed to
// it.
class ProcessNode : public Node {
 public:
  // debug (the DebugNode) may be null.
  ProcessNode(const DepthConfig& cfg, Mailbox<RawFrame>* in, DebugSink* debug);

 protected:
  void Run() override;
  void OnStop() override { in_->Close(); }

 private:
  using Clock = std::chrono::steady_clock;

  void Process(const RawFrame& in);
  // New camera session: intrinsics, filter history, blind state.
  void StartSession(const RawFrame& in);
  // Blind check on the raw frame (before the filters can fill holes);
  // returns whether the camera counts as blind.
  bool CheckBlind(const rs2::depth_frame& raw, InfoJson* info);
  // All-zero depth (blind).
  void PublishZeros(const RawFrame& in, InfoJson* info);
  // Filters -> DepthProcessor -> depth.topic; returns the filtered frame
  // (empty with the filters off).
  rs2::frame FilterAndPublish(const RawFrame& in, const rs2::depth_frame& raw,
                              InfoJson* info);
  // Publishes out_ on depth.topic and counts it for the report;
  // process_start: when the DepthProcessor (or zero fill) started.
  struct Times {
    double process_ms, latency_ms;  // DepthProcessor, capture -> publish
  };
  Times Publish(double stamp, Clock::time_point process_start);

  Mailbox<RawFrame>* in_;
  DebugSink* debug_;
  DepthProcessor proc_;
  GridWriter depth_;  // depth.topic
  RsFilterParams rs_filters_;
  std::unique_ptr<RsFilterChain> filters_;
  BlindDetector blind_;
  TopicWriter<std_msgs::msg::dds_::String_> info_;
  ProcessStats stats_;
  std::vector<float> out_;
  uint64_t session_ = 0;
  float meters_per_unit_ = 0.0f;  // camera units * depth_scale
  Clock::time_point err_warn_{};
};

#endif  // PERCEPTION_PROCESS_PROCESS_NODE_HPP_
