#ifndef PERCEPTION_INC_DEPTH_PUBLISHER_HPP_
#define PERCEPTION_INC_DEPTH_PUBLISHER_HPP_

#include <chrono>
#include <csignal>
#include <string>
#include <unitree/idl/go2/HeightMap_.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <vector>
#include "depth_processor.hpp"

namespace YAML {
class Node;
}

// Used by go2_depth_pub_real: grabs raw depth (Z16), processes it with
// DepthProcessor (depth.real) and publishes the network input, so
// go2_deploy_cpp only copies it. In simulation unitree_mujoco publishes the
// same message itself (configured in its own config.py, frame_id "sim").
//
// Message: unitree_go::msg::dds_::HeightMap_ on depth.topic, used as a 2D
// float grid: width x height = depth.width x depth.height, data = row-major
// normalized depth in [0, 1], frame_id = "real" | "sim", stamp = capture time
// (wall clock, s; go2_deploy_cpp reports capture -> network age from it).
namespace depth_pub {

// Relative to build/, where the binaries are run from.
constexpr const char* kConfigPath = "../perception/config/depth_config.yaml";

// Set by SIGINT / SIGTERM after InstallSignalHandlers().
extern volatile sig_atomic_t stop_signal;
void InstallSignalHandlers();

// DDS domain / interface from depth_config.yaml, same selection as
// go2_deploy_cpp: real_robot -> domain 0 on network_interface, else
// sim_domain_id on lo.
void InitDds(const YAML::Node& config);

double WallTimeSec();

class Publisher {
 public:
  // real: use depth.real processing. depth_config.yaml has no
  // depth.sim block (sim depth is processed in unitree_mujoco), so real=false
  // only works with a config that adds one.
  Publisher(const YAML::Node& depth, bool real);

  // Source camera intrinsics; call before Publish and whenever the stream
  // (re)starts. Throws if the training FOV does not fit in the camera.
  void SetCamera(const CameraIntrinsics& cam);

  // Process a raw depth image (meters, row-major, top row first, size of the
  // camera set with SetCamera) and publish the result. Returns false if the
  // frame was dropped.
  bool Publish(const float* meters, int width, int height, double stamp);
  // Same for a raw Z16 image (stride pixels per row, units = meters per raw
  // unit); only the sampled pixels are converted. filter_ms: time the caller
  // spent filtering the full image beforehand (reported with the processing
  // time), < 0 = none.
  bool PublishZ16(const uint16_t* raw, int width, int height, int stride,
                  float units, double stamp, double filter_ms = -1.0);
  // Publishes all-zero depth (blind camera, see go2_depth_pub_real
  // depth.real.blind) without processing.
  bool PublishZeros(double stamp);
  // Raw invalid fraction of a frame (blind check), for the 5 s report.
  void AddBlindFraction(double f) { blind_.Add(f); }

  const DepthProcessor& processor() const { return proc_; }
  const std::string& topic() const { return topic_; }

 private:
  // Publishes out_ (or reports the processing error); returns ok.
  bool Send(bool ok, const std::string& err, double stamp,
            std::chrono::steady_clock::time_point process_start);

  // Count / mean / max over one 5 s report.
  struct Stat {
    int n = 0;
    double sum = 0.0, max = 0.0;
    void Add(double v) {
      max = n++ == 0 || v > max ? v : max;
      sum += v;
    }
    double Mean() const { return n ? sum / n : 0.0; }
  };

  std::string topic_;
  DepthProcessor proc_;
  unitree::robot::ChannelPublisherPtr<unitree_go::msg::dds_::HeightMap_>
      publisher_;
  unitree_go::msg::dds_::HeightMap_ msg_;
  std::vector<float> out_;
  size_t frames_ = 0;
  Stat filter_ms_;   // caller's full-image filtering per frame (PublishZ16)
  Stat process_ms_;  // DepthProcessor time per frame
  Stat latency_ms_;  // stamp (capture) -> publish, wall clock
  Stat blind_;       // raw invalid fraction per checked frame
  size_t zeroed_ = 0;  // all-zero frames (PublishZeros)
  std::chrono::steady_clock::time_point report_, err_warn_;
};

}  // namespace depth_pub

#endif  // PERCEPTION_INC_DEPTH_PUBLISHER_HPP_
