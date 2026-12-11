#ifndef PERCEPTION_DEBUG_DEBUG_NODE_HPP_
#define PERCEPTION_DEBUG_DEBUG_NODE_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <librealsense2/rs.hpp>
#include <opencv2/core.hpp>
#include <string>
#include <unitree/idl/ros2/String_.hpp>
#include <vector>
#include "depth_config.hpp"
#include "depth_processor.hpp"
#include "frames.hpp"
#include "grid_writer.hpp"
#include "node.hpp"
#include "stats.hpp"
#include "topic_writer.hpp"

// Debug images ("debug" node, depth.real.debug). Sleeps while nobody
// subscribes to its topics and wakes up when a subscriber appears, i.e. when
// go2_foxglove_bridge starts with depth_debug: true (and sleeps again when it
// stops). Only while awake does the ProcessNode hand it frames; the images
// are made here, on this node's thread, so the network input is never
// delayed. Publishes (HeightMap_ as a 2D float grid, frame_id "real", stamp =
// capture time), at most debug.hz:
//   <topic_prefix>/raw         training crop of the raw image, meters (0 = no
//                              return), resized INTER_NEAREST to
//                              debug.preview_width (aspect kept)
//   <topic_prefix>/filtered    same after the librealsense filters (only with
//                              filters on and not blind)
//   <topic_prefix>/unfiltered  the network input made from the raw image
//                              without the filters (compare with depth.topic)
// and, at camera (re)start and every second, <topic_prefix>/camera_info
// (std_msgs String_, JSON): pinhole intrinsics width, height, fx, fy, cx, cy
// (pixels, pixel centres at integer coordinates, no distortion) of
//   source   the camera stream, as read from librealsense
//   network  depth.topic / unfiltered (INTER_NEAREST from the training crop)
//   preview  raw / filtered
// derived from the source intrinsics and the actual crop, so nothing has to
// be kept equal by hand; network matches the training camera (depth.hfov)
// within the crop rounding.
class DebugNode : public Node, public DebugSink {
 public:
  explicit DebugNode(const DepthConfig& cfg);

  // Whether a subscriber is there; the ProcessNode only calls Push() then.
  bool active() const override { return active_; }
  void Push(DebugFrame f) override { box_.Put(std::move(f)); }

 protected:
  void Run() override;
  void OnStop() override { box_.Close(); }

 private:
  using Clock = std::chrono::steady_clock;

  int Matched();
  void Publish(const DebugFrame& f);
  void PublishCameraInfo();
  // Preview size (training crop, aspect kept, at most preview_width_ wide).
  void PreviewSize(int* width, int* height) const;
  // Training crop of a Z16 frame -> preview in meters, into meters_.
  bool Preview(const rs2::frame& frame, float meters_per_unit);

  DepthProcessor proc_;  // crop + network input without filters
  int preview_width_;
  Clock::duration period_;
  GridWriter raw_, filtered_, unfiltered_;
  TopicWriter<std_msgs::msg::dds_::String_> camera_info_;
  Clock::time_point next_camera_info_{};
  Mailbox<DebugFrame> box_;
  std::atomic<bool> active_{false};
  uint64_t session_ = 0;
  std::vector<float> out_;
  cv::Mat small_, meters_;
  size_t published_ = 0;
};

#endif  // PERCEPTION_DEBUG_DEBUG_NODE_HPP_
