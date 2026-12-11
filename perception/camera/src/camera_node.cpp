#include "camera_node.hpp"
#include <unistd.h>
#include <algorithm>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace {

// Non-blocking presence check. pipeline::start() blocks inside librealsense
// while no device is connected and cannot be interrupted by Ctrl+C.
bool CameraPresent(const std::string& serial) {
  rs2::context ctx;
  for (auto&& dev : ctx.query_devices()) {
    if (serial.empty() || serial == dev.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER))
      return true;
  }
  return false;
}

// Sets one option, checked against the sensor's range (a config error:
// std::runtime_error, fatal).
void SetOption(rs2::sensor& s, rs2_option opt, float value) {
  if (!s.supports(opt))
    throw std::runtime_error(std::string("depth sensor has no option ") +
                             rs2_option_to_string(opt));
  const rs2::option_range r = s.get_option_range(opt);
  if (value < r.min || value > r.max)
    throw std::runtime_error(std::string(rs2_option_to_string(opt)) + " " +
                             std::to_string(value) + " outside [" +
                             std::to_string(r.min) + ", " +
                             std::to_string(r.max) + "]");
  s.set_option(opt, value);
}

// "<value> (<description>)" of an option, or "n/a".
std::string OptionState(rs2::sensor& s, rs2_option opt) {
  if (!s.supports(opt))
    return "n/a";
  const float v = s.get_option(opt);
  const char* d = s.get_option_value_description(opt, v);
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%g", v);
  return d ? std::string(buf) + " (" + d + ")" : std::string(buf);
}

// Capture time on the host wall clock [s]: the frame timestamp when
// librealsense maps it to the system clock (global / system time domain),
// else the time the frame was received.
double CaptureTimeSec(const rs2::frame& f) {
  const auto domain = f.get_frame_timestamp_domain();
  if (domain == RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME ||
      domain == RS2_TIMESTAMP_DOMAIN_SYSTEM_TIME)
    return f.get_timestamp() * 1e-3;  // ms since epoch
  return depth_pub::WallTimeSec();
}

double Ms(std::chrono::steady_clock::duration d) {
  return std::chrono::duration<double, std::milli>(d).count();
}

}  // namespace

CameraNode::CameraNode(const DepthConfig& cfg, Mailbox<RawFrame>* out)
    : Node("camera"),
      p_(cfg.camera),
      out_(out),
      info_(cfg.topic_prefix + "/raw/info") {
  depth_pub::Log() << "[camera] raw frame info on " << info_.topic();
}

void CameraNode::Run() {
  report_.Restart(Clock::now());
  // Outer loop: (re)open the camera, so unplug / replug recovers.
  while (!stopping()) {
    try {
      if (!CameraPresent(p_.serial)) {
        depth_pub::Log(std::cerr) << "[camera] waiting for RealSense camera"
                  << (p_.serial.empty() ? "" : " S/N " + p_.serial) << "...";
        for (int i = 0; i < 10 && !stopping(); ++i)
          usleep(100000);
        continue;
      }
      Stream();
    } catch (const rs2::error& e) {
      depth_pub::Log(std::cerr) << "[camera] RealSense error: " << e.what()
                << " -- retrying in 1 s";
      out_->Clear();  // no frames of the old session left for the consumer
      for (int i = 0; i < 10 && !stopping(); ++i)
        usleep(100000);
    }
  }
}

void CameraNode::Stream() {
  rs2::pipeline pipe;
  const RawFrame base = Open(&pipe);
  while (!stopping()) {
    rs2::frameset fs;
    if (!pipe.try_wait_for_frames(&fs, 1000)) {
      depth_pub::Log(std::cerr) << "[camera] no depth frame for 1 s";
      continue;
    }
    OnFrame(fs.get_depth_frame(), base);
  }
  pipe.stop();
  out_->Clear();
}

RawFrame CameraNode::Open(rs2::pipeline* pipe) {
  rs2::config cfg;
  if (!p_.serial.empty())
    cfg.enable_device(p_.serial);
  cfg.enable_stream(RS2_STREAM_DEPTH, p_.width, p_.height, RS2_FORMAT_Z16,
                    p_.fps);
  rs2::pipeline_profile profile = pipe->start(cfg);
  auto dev = profile.get_device();
  depth_pub::Log() << "[camera] " << dev.get_info(RS2_CAMERA_INFO_NAME)
                   << " (S/N " << dev.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER)
                   << "), depth " << p_.width << "x" << p_.height << " @ "
                   << p_.fps << " Hz";

  RawFrame base;
  const rs2_intrinsics in = profile.get_stream(RS2_STREAM_DEPTH)
                                .as<rs2::video_stream_profile>()
                                .get_intrinsics();
  base.intr.width = in.width;
  base.intr.height = in.height;
  base.intr.fx = in.fx;
  base.intr.fy = in.fy;
  base.intr.ppx = in.ppx;
  base.intr.ppy = in.ppy;
  auto sensor = dev.first<rs2::depth_sensor>();
  ConfigureSensor(&sensor);
  base.units = sensor.get_depth_scale();
  base.session = ++session_;
  first_frame_ = true;
  return base;
}

void CameraNode::ConfigureSensor(rs2::depth_sensor* sensor) {
  if (p_.visual_preset >= 0)
    SetOption(*sensor, RS2_OPTION_VISUAL_PRESET, (float)p_.visual_preset);
  if (p_.emitter_enabled >= 0)
    SetOption(*sensor, RS2_OPTION_EMITTER_ENABLED, (float)p_.emitter_enabled);
  if (p_.laser_power >= 0.0f)
    SetOption(*sensor, RS2_OPTION_LASER_POWER, p_.laser_power);
  const bool any = p_.visual_preset >= 0 || p_.emitter_enabled >= 0 ||
                   p_.laser_power >= 0.0f;
  depth_pub::Log() << "[camera] depth sensor ("
                   << (any ? "options set from config" : "as is")
                   << "): preset "
                   << OptionState(*sensor, RS2_OPTION_VISUAL_PRESET)
                   << ", emitter "
                   << OptionState(*sensor, RS2_OPTION_EMITTER_ENABLED)
                   << ", laser power "
                   << OptionState(*sensor, RS2_OPTION_LASER_POWER);
}

void CameraNode::OnFrame(const rs2::depth_frame& f, const RawFrame& base) {
  const auto now = Clock::now();
  const double stamp = CaptureTimeSec(f);
  const double receive_ms = (depth_pub::WallTimeSec() - stamp) * 1e3;
  RawFrame r = base;
  r.frame = f;
  r.stamp = stamp;
  r.received = now;
  const bool skipped = out_->Put(std::move(r));

  const unsigned long long number = f.get_frame_number();
  InfoJson info;
  info.Num("frame", (double)number);
  if (first_frame_) {
    first_frame_ = false;
    depth_pub::Log() << "[camera] depth timestamp domain: "
              << rs2_timestamp_domain_to_string(f.get_frame_timestamp_domain());
  } else {
    const unsigned long long gap =
        number > last_number_ + 1 ? number - last_number_ - 1 : 0;
    const double interval_ms = Ms(now - last_received_);
    info.Num("dropped", (double)gap).Num("interval_ms", interval_ms);
    dropped_ += gap;
    max_interval_ms_ = std::max(max_interval_ms_, interval_ms);
  }
  last_number_ = number;
  last_received_ = now;
  info.Num("receive_ms", receive_ms).Num("skipped", skipped ? 1.0 : 0.0);
  const std::pair<rs2_frame_metadata_value, const char*> meta[] = {
      {RS2_FRAME_METADATA_ACTUAL_EXPOSURE, "exposure_us"},
      {RS2_FRAME_METADATA_GAIN_LEVEL, "gain"},
      {RS2_FRAME_METADATA_FRAME_LASER_POWER, "laser_power"},
      {RS2_FRAME_METADATA_FRAME_EMITTER_MODE, "emitter"}};
  for (const auto& m : meta) {
    if (f.supports_frame_metadata(m.first))
      info.Num(m.second, (double)f.get_frame_metadata(m.first));
  }
  info_.Write(std_msgs::msg::dds_::String_(info.str()));

  ++frames_;
  skipped_ += skipped;
  Report(now);
}

void CameraNode::Report(Clock::time_point now) {
  double dt;
  if (!report_.Due(now, &dt))
    return;
  char buf[200];
  std::snprintf(buf, sizeof(buf),
                "[camera] %.1f fps, dropped %zu, max interval %.1f ms, "
                "skipped by processing %zu",
                frames_ / dt, dropped_, max_interval_ms_, skipped_);
  depth_pub::Log() << buf;
  frames_ = dropped_ = skipped_ = 0;
  max_interval_ms_ = 0.0;
}
