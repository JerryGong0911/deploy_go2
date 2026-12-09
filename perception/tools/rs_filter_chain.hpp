#ifndef PERCEPTION_TOOLS_RS_FILTER_CHAIN_HPP_
#define PERCEPTION_TOOLS_RS_FILTER_CHAIN_HPP_

#include <librealsense2/rs.hpp>
#include <memory>
#include <string>
#include <vector>

namespace YAML {
class Node;
}

// librealsense post-processing on the full camera image, before
// DepthProcessor samples it at the training rays (go2_depth_pub_real only;
// the "depth.real.rs_filters" block of depth_config.yaml). Same order as
// realsense-ros (BaseRealSenseNode::setupFilters, decimation off), each stage
// optional, librealsense default options:
//   [depth -> disparity] -> spatial -> temporal -> hole filling
//   -> [disparity -> depth]
// With disparity on, spatial / temporal / hole filling run in the disparity
// domain (stereo noise roughly uniform over distance). hole filling compares
// raw values, so there "farthest" takes the largest disparity = the nearest
// depth (as in realsense-ros).
//
// Resolution and intrinsics are unchanged (no decimation), so the camera
// intrinsics stay valid for DepthProcessor. Pixels the hole filling cannot
// reach (first / last row, first column) stay 0 = invalid.
// Not thread-safe; the temporal filter keeps history: build a new chain when
// the camera restarts.
class RsFilterChain {
 public:
  // node: depth.real.rs_filters; undefined = all filters off.
  explicit RsFilterChain(const YAML::Node& node);

  // Runs the enabled filters; returns the input frame if all are off.
  rs2::depth_frame Process(const rs2::depth_frame& frame);

  bool empty() const { return chain_.empty(); }
  std::string Describe() const;

 private:
  std::vector<std::shared_ptr<rs2::filter>> chain_;
  std::string describe_;
};

#endif  // PERCEPTION_TOOLS_RS_FILTER_CHAIN_HPP_
