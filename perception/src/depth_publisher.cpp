#include "depth_publisher.hpp"
#include <yaml-cpp/yaml.h>
#include <iostream>
#include <stdexcept>

namespace depth_pub {

volatile sig_atomic_t stop_signal = 0;

namespace {
void SignalHandler(int) {
  stop_signal = 1;
}
}  // namespace

void InstallSignalHandlers() {
  std::signal(SIGINT, SignalHandler);
  std::signal(SIGTERM, SignalHandler);
}

void InitDds(const YAML::Node& config) {
  if (config["real_robot"].as<bool>()) {
    const auto nic = config["network_interface"].as<std::string>();
    std::cout << "DDS: REAL ROBOT (domain 0, interface " << nic << ")"
              << std::endl;
    unitree::robot::ChannelFactory::Instance()->Init(0, nic);
  } else {
    const int domain = config["sim_domain_id"].as<int>();
    std::cout << "DDS: SIMULATION (domain " << domain << ", interface lo)"
              << std::endl;
    unitree::robot::ChannelFactory::Instance()->Init(domain, "lo");
  }
}

double WallTimeSec() {
  return std::chrono::duration<double>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

Publisher::Publisher(const YAML::Node& depth, bool real) {
  topic_ = depth["topic"].as<std::string>();
  proc_.Init(depth, real);

  const auto& p = proc_.params();
  std::cout << "Depth processing (" << (real ? "real" : "sim") << "): scale "
            << p.depth_scale << ", nearest sampling to training FOV "
            << p.hfov_deg << " x " << proc_.VfovDeg() << " deg, "
            << (proc_.filter() ? proc_.filter()->Describe() : "no filter")
            << ", clip [" << p.near_clip << ", " << p.far_clip << "] m, blur "
            << (p.blur_sigma > 0.0f ? "3x3 sigma " + std::to_string(p.blur_sigma)
                                    : std::string("off"))
            << " -> "
            << p.out_height << "x" << p.out_width << std::endl;

  publisher_.reset(
      new unitree::robot::ChannelPublisher<unitree_go::msg::dds_::HeightMap_>(
          topic_));
  publisher_->InitChannel();

  msg_.frame_id(real ? "real" : "sim");
  msg_.resolution(0.0f);  // unused: data is an image, not a map
  msg_.origin({0.0f, 0.0f});
  msg_.width(p.out_width);
  msg_.height(p.out_height);
  report_ = std::chrono::steady_clock::now();
}

void Publisher::SetCamera(const CameraIntrinsics& cam) {
  std::string err;
  if (!proc_.SetCamera(cam, &err))
    throw std::runtime_error("depth: " + err);
  const auto& c = proc_.sample_cols();
  const auto& r = proc_.sample_rows();
  std::cout << "Depth source " << cam.width << "x" << cam.height << " (fx "
            << cam.fx << ", fy " << cam.fy << ", pp " << cam.ppx << ", "
            << cam.ppy << "): sampling cols " << c.front() << ".." << c.back()
            << ", rows " << r.front() << ".." << r.back() << std::endl;
}

bool Publisher::Publish(const float* meters, int width, int height,
                        double stamp) {
  std::string err;
  const bool ok = proc_.Process(meters, width, height, &out_, &err);
  return Send(ok, err, stamp);
}

bool Publisher::PublishZ16(const uint16_t* raw, int width, int height,
                           int stride, float units, double stamp) {
  std::string err;
  const bool ok =
      proc_.Process(raw, width, height, stride, units, &out_, &err);
  return Send(ok, err, stamp);
}

bool Publisher::Send(bool ok, const std::string& err, double stamp) {
  if (!ok) {
    auto now = std::chrono::steady_clock::now();
    if (now - err_warn_ >= std::chrono::seconds(1)) {
      err_warn_ = now;
      std::cerr << "Dropping depth image: " << err << std::endl;
    }
    return false;
  }
  msg_.data() = out_;
  msg_.stamp(stamp);
  publisher_->Write(msg_);

  ++frames_;
  auto now = std::chrono::steady_clock::now();
  if (now - report_ >= std::chrono::seconds(5)) {
    float dt = std::chrono::duration<float>(now - report_).count();
    std::cout << "depth: " << frames_ / dt << " Hz on " << topic_ << std::endl;
    frames_ = 0;
    report_ = now;
  }
  return true;
}

}  // namespace depth_pub
