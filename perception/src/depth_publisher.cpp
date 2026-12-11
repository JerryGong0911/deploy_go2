#include "depth_publisher.hpp"
#include <yaml-cpp/yaml.h>
#include <cstdio>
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
            << p.depth_scale << ", crop + INTER_NEAREST resize to training FOV "
            << p.hfov_deg << " x " << proc_.VfovDeg() << " deg, clip ["
            << p.near_clip << ", " << p.far_clip << "] m, blur "
            << (p.blur_sigma > 0.0f
                    ? "3x3 sigma " + std::to_string(p.blur_sigma)
                    : std::string("off"))
            << " -> " << p.out_height << "x" << p.out_width << std::endl;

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
  const auto& c = proc_.crop();
  const auto& p = proc_.params();
  std::cout << "Depth source " << cam.width << "x" << cam.height << " (fx "
            << cam.fx << ", fy " << cam.fy << ", pp " << cam.ppx << ", "
            << cam.ppy << "): crop x " << c.x << ".." << c.x + c.width - 1
            << ", y " << c.y << ".." << c.y + c.height - 1 << " (" << c.width
            << "x" << c.height << ") -> INTER_NEAREST " << p.out_width << "x"
            << p.out_height << std::endl;
}

bool Publisher::Publish(const float* meters, int width, int height,
                        double stamp) {
  std::string err;
  const auto t0 = std::chrono::steady_clock::now();
  const bool ok = proc_.Process(meters, width, height, &out_, &err);
  return Send(ok, err, stamp, t0);
}

bool Publisher::PublishZ16(const uint16_t* raw, int width, int height,
                           int stride, float units, double stamp,
                           double filter_ms) {
  std::string err;
  const auto t0 = std::chrono::steady_clock::now();
  const bool ok = proc_.Process(raw, width, height, stride, units, &out_, &err);
  if (ok && filter_ms >= 0.0)
    filter_ms_.Add(filter_ms);
  return Send(ok, err, stamp, t0);
}

bool Publisher::PublishZeros(double stamp) {
  const auto t0 = std::chrono::steady_clock::now();
  out_.assign(proc_.OutputSize(), 0.0f);
  ++zeroed_;
  return Send(true, "", stamp, t0);
}

bool Publisher::Send(bool ok, const std::string& err, double stamp,
                     std::chrono::steady_clock::time_point process_start) {
  const auto now = std::chrono::steady_clock::now();
  if (!ok) {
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
  process_ms_.Add(
      std::chrono::duration<double, std::milli>(now - process_start).count());
  const double latency_ms = (WallTimeSec() - stamp) * 1e3;
  if (latency_ms >= 0.0 && latency_ms < 10e3)
    latency_ms_.Add(latency_ms);

  if (now - report_ >= std::chrono::seconds(5)) {
    const double dt = std::chrono::duration<double>(now - report_).count();
    char filter[64] = "";
    if (filter_ms_.n > 0)
      std::snprintf(filter, sizeof(filter),
                    "full-image filter mean %.2f max %.2f ms, ",
                    filter_ms_.Mean(), filter_ms_.max);
    char blind[96] = "";
    if (blind_.n > 0)
      std::snprintf(blind, sizeof(blind),
                    ", raw invalid mean %.0f%% max %.0f%%, all-zero %zu",
                    blind_.Mean() * 100.0, blind_.max * 100.0, zeroed_);
    char buf[400];
    std::snprintf(buf, sizeof(buf),
                  "depth: %.1f Hz on %s, %sprocess mean %.2f max %.2f ms, "
                  "capture -> publish mean %.1f max %.1f ms%s",
                  frames_ / dt, topic_.c_str(), filter, process_ms_.Mean(),
                  process_ms_.max, latency_ms_.Mean(), latency_ms_.max, blind);
    std::cout << buf << std::endl;
    frames_ = 0;
    filter_ms_ = Stat();
    process_ms_ = Stat();
    latency_ms_ = Stat();
    blind_ = Stat();
    zeroed_ = 0;
    report_ = now;
  }
  return true;
}

}  // namespace depth_pub
