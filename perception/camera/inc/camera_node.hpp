#ifndef PERCEPTION_CAMERA_CAMERA_NODE_HPP_
#define PERCEPTION_CAMERA_CAMERA_NODE_HPP_

#include <chrono>
#include <cstdint>
#include <librealsense2/rs.hpp>
#include <string>
#include <unitree/idl/ros2/String_.hpp>
#include "depth_config.hpp"
#include "frames.hpp"
#include "node.hpp"
#include "stats.hpp"
#include "topic_writer.hpp"

// Before processing ("camera" node): the RealSense driver. Waits for the
// camera, opens it (depth.real.camera: stream, sensor options), reconnects
// after unplugging, stamps every frame with its capture time and hands the
// newest raw frame to the ProcessNode. Publishes per frame on
// <topic_prefix>/raw/info (std_msgs String_, JSON):
//   frame        librealsense frame number
//   dropped      frame numbers skipped since the previous frame (camera / USB)
//   interval_ms  time since the previous frame
//   receive_ms   capture -> received by this node
//   skipped      1 if this frame replaced one the ProcessNode had not taken
//                (processing slower than the camera), else 0
//   exposure_us, gain, laser_power, emitter
//                frame metadata, if the camera / kernel provides it
// and a 5 s summary on stdout ([camera]).
class CameraNode : public Node {
 public:
  CameraNode(const DepthConfig& cfg, Mailbox<RawFrame>* out);

 protected:
  void Run() override;

 private:
  using Clock = std::chrono::steady_clock;

  // One camera session: start, stream until stopped or an rs2::error.
  void Stream();
  // Starts the stream; returns the session's frame template (intrinsics,
  // depth units, session number).
  RawFrame Open(rs2::pipeline* pipe);
  // Writes the configured sensor options (preset first: it overrides e.g.
  // the laser power) and prints the state in use.
  void ConfigureSensor(rs2::depth_sensor* sensor);
  void OnFrame(const rs2::depth_frame& f, const RawFrame& base);
  void Report(Clock::time_point now);

  CameraParams p_;
  Mailbox<RawFrame>* out_;
  TopicWriter<std_msgs::msg::dds_::String_> info_;
  uint64_t session_ = 0;

  // Per session.
  bool first_frame_ = true;
  unsigned long long last_number_ = 0;
  Clock::time_point last_received_;

  // 5 s report.
  ReportTimer report_;
  size_t frames_ = 0, dropped_ = 0, skipped_ = 0;
  double max_interval_ms_ = 0.0;
};

#endif  // PERCEPTION_CAMERA_CAMERA_NODE_HPP_
