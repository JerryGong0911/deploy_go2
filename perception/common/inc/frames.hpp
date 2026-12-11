#ifndef PERCEPTION_COMMON_FRAMES_HPP_
#define PERCEPTION_COMMON_FRAMES_HPP_

#include <chrono>
#include <cstdint>
#include <librealsense2/rs.hpp>
#include "depth_processor.hpp"

// Data handed between the go2_depth_pub_real nodes (in memory, through
// Mailboxes; rs2::frame is reference counted, no copy). Defined here so the
// node directories (camera/, process/, debug/) never include each other:
// only main.cpp knows the concrete nodes and wires them up.

// One raw camera frame, CameraNode -> ProcessNode.
struct RawFrame {
  rs2::frame frame;      // Z16 depth frame, full camera image
  uint64_t session = 0;  // camera start count: new intrinsics / filter history
  CameraIntrinsics intr;
  float units = 0.0f;    // meters per raw unit (librealsense depth scale)
  double stamp = 0.0;    // capture time, wall clock s
  std::chrono::steady_clock::time_point received;  // taken from librealsense
};

// One processed frame with its input, ProcessNode -> DebugNode.
struct DebugFrame {
  RawFrame raw;         // as received from the CameraNode
  rs2::frame filtered;  // after depth.real.rs_filters; empty = filters off /
                        // blind (not filtered)
};

// Optional consumer of every processed frame (the DebugNode). The
// ProcessNode only builds and pushes a DebugFrame while active(), i.e. while
// somebody subscribes to the debug images.
class DebugSink {
 public:
  virtual ~DebugSink() = default;
  virtual bool active() const = 0;
  virtual void Push(DebugFrame f) = 0;
};

#endif  // PERCEPTION_COMMON_FRAMES_HPP_
