// Real-robot depth publisher (go2_depth_pub_real): RealSense Z16
// -> blind check on the raw image (depth.real.blind, see blind_detector.hpp;
// blind: all-zero depth, nothing below runs)
// -> librealsense filters on the full image (depth.real.rs_filters, see
// rs_filter_chain.hpp) -> DepthProcessor (crop + cv::resize to the training
// FOV, training preprocessing) -> DDS.
//
// Runs as its own process so camera I/O (USB stalls, driver hiccups, camera
// restarts) and the per-pixel filtering never touch the controller's 50 Hz
// loop. Publishes the network input (see depth_publisher.hpp), so
// go2_deploy_cpp only copies it.
//
// Reads ../perception/config/depth_config.yaml (run from build/, like
// go2_deploy_cpp): DDS domain / interface (real_robot), depth.topic, the
// shared preprocessing, depth.real and depth.real.camera.

#include <unistd.h>
#include <yaml-cpp/yaml.h>
#include <chrono>
#include <cstdio>
#include <exception>
#include <iostream>
#include <librealsense2/rs.hpp>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include "blind_detector.hpp"
#include "depth_publisher.hpp"
#include "rs_filter_chain.hpp"

using depth_pub::stop_signal;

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

// Depth sensor options from depth.real.camera, written at every camera start
// (the camera keeps options set by other tools, e.g. realsense-viewer, until
// it is power cycled). Unset (null / absent) = leave the camera as it is.
struct SensorOptions {
  int visual_preset = -1;    // RS2_OPTION_VISUAL_PRESET, -1 = unset
  int emitter_enabled = -1;  // RS2_OPTION_EMITTER_ENABLED, -1 = unset
  float laser_power = -1.0f;  // RS2_OPTION_LASER_POWER (mW), < 0 = unset
};

bool IsSet(const YAML::Node& n) {
  return n && !n.IsNull();
}

int ParseName(const YAML::Node& n, const std::string& key,
              const std::vector<std::pair<std::string, int>>& names) {
  const std::string v = n.as<std::string>();
  std::string all;
  for (const auto& kv : names) {
    if (v == kv.first)
      return kv.second;
    all += (all.empty() ? "" : " | ") + kv.first;
  }
  throw std::runtime_error("depth.real.camera." + key + " must be null | " +
                           all + ", got '" + v + "'");
}

SensorOptions ParseSensorOptions(const YAML::Node& cam) {
  SensorOptions o;
  if (IsSet(cam["visual_preset"]))
    o.visual_preset = ParseName(cam["visual_preset"], "visual_preset",
                                {{"custom", RS2_RS400_VISUAL_PRESET_CUSTOM},
                                 {"default", RS2_RS400_VISUAL_PRESET_DEFAULT},
                                 {"hand", RS2_RS400_VISUAL_PRESET_HAND},
                                 {"high_accuracy",
                                  RS2_RS400_VISUAL_PRESET_HIGH_ACCURACY},
                                 {"high_density",
                                  RS2_RS400_VISUAL_PRESET_HIGH_DENSITY},
                                 {"medium_density",
                                  RS2_RS400_VISUAL_PRESET_MEDIUM_DENSITY}});
  if (IsSet(cam["emitter_enabled"]))
    o.emitter_enabled = ParseName(cam["emitter_enabled"], "emitter_enabled",
                                  {{"off", 0}, {"laser", 1}, {"laser_auto", 2}});
  if (IsSet(cam["laser_power"])) {
    o.laser_power = cam["laser_power"].as<float>();
    if (!(o.laser_power >= 0.0f))
      throw std::runtime_error("depth.real.camera.laser_power must be >= 0");
  }
  return o;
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

// Writes the set options (preset first: it overrides e.g. the laser power),
// then prints the sensor state.
void ApplySensorOptions(rs2::depth_sensor s, const SensorOptions& o) {
  if (o.visual_preset >= 0)
    SetOption(s, RS2_OPTION_VISUAL_PRESET, (float)o.visual_preset);
  if (o.emitter_enabled >= 0)
    SetOption(s, RS2_OPTION_EMITTER_ENABLED, (float)o.emitter_enabled);
  if (o.laser_power >= 0.0f)
    SetOption(s, RS2_OPTION_LASER_POWER, o.laser_power);
  const bool any =
      o.visual_preset >= 0 || o.emitter_enabled >= 0 || o.laser_power >= 0.0f;
  std::cout << "Depth sensor (" << (any ? "options set from config" : "as is")
            << "): preset " << OptionState(s, RS2_OPTION_VISUAL_PRESET)
            << ", emitter " << OptionState(s, RS2_OPTION_EMITTER_ENABLED)
            << ", laser power " << OptionState(s, RS2_OPTION_LASER_POWER)
            << std::endl;
}

// Opens the camera and applies the sensor options; returns the depth scale
// (raw Z16 unit -> meters) and the depth stream intrinsics.
float StartCamera(rs2::pipeline* pipe, const std::string& serial, int width,
                  int height, int fps, const SensorOptions& opts,
                  CameraIntrinsics* intr) {
  rs2::config cfg;
  if (!serial.empty())
    cfg.enable_device(serial);
  cfg.enable_stream(RS2_STREAM_DEPTH, width, height, RS2_FORMAT_Z16, fps);
  rs2::pipeline_profile profile = pipe->start(cfg);
  auto dev = profile.get_device();
  std::cout << "Camera: " << dev.get_info(RS2_CAMERA_INFO_NAME) << " (S/N "
            << dev.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER) << "), depth "
            << width << "x" << height << " @ " << fps << " Hz" << std::endl;
  const rs2_intrinsics in = profile.get_stream(RS2_STREAM_DEPTH)
                                .as<rs2::video_stream_profile>()
                                .get_intrinsics();
  intr->width = in.width;
  intr->height = in.height;
  intr->fx = in.fx;
  intr->fy = in.fy;
  intr->ppx = in.ppx;
  intr->ppy = in.ppy;
  auto sensor = dev.first<rs2::depth_sensor>();
  ApplySensorOptions(sensor, opts);
  return sensor.get_depth_scale();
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

}  // namespace

int main() {
  try {
    YAML::Node config = YAML::LoadFile(depth_pub::kConfigPath);
    YAML::Node depth = config["depth"];
    if (!depth)
      throw std::runtime_error("no 'depth' block in " +
                               std::string(depth_pub::kConfigPath));
    YAML::Node cam = depth["real"]["camera"];
    const std::string serial = cam["serial"].as<std::string>("");
    const int width = cam["width"].as<int>(640);
    const int height = cam["height"].as<int>(480);
    const int fps = cam["fps"].as<int>(30);
    const SensorOptions sensor_opts = ParseSensorOptions(cam);

    // Same DDS domain / interface selection as go2_deploy_cpp, so the
    // camera can also be tested on its own on a desk.
    depth_pub::InitDds(config);
    depth_pub::Publisher publisher(depth, /*real=*/true);
    const YAML::Node rs_filters = depth["real"]["rs_filters"];
    std::cout << "Full image: " << RsFilterChain(rs_filters).Describe()
              << std::endl;
    BlindDetector blind;
    blind.Init(depth["real"]["blind"]);
    if (blind.enabled()) {
      const auto& b = blind.params();
      std::cout << "Blind check: raw invalid fraction in the training crop >= "
                << b.enter_ratio << " for " << b.enter_time
                << " s -> all-zero depth, <= " << b.exit_ratio << " for "
                << b.exit_time << " s -> usable again" << std::endl;
    } else {
      std::cout << "Blind check: off" << std::endl;
    }
    depth_pub::InstallSignalHandlers();

    // Outer loop: (re)open the camera, so unplug / replug recovers.
    while (!stop_signal) {
      try {
        if (!CameraPresent(serial)) {
          std::cerr << "Waiting for RealSense camera"
                    << (serial.empty() ? "" : " S/N " + serial) << "..."
                    << std::endl;
          sleep(1);
          continue;
        }
        rs2::pipeline pipe;
        CameraIntrinsics intr;
        const float scale =
            StartCamera(&pipe, serial, width, height, fps, sensor_opts, &intr);
        publisher.SetCamera(intr);  // throws if the FOV does not fit: fatal
        RsFilterChain filters(rs_filters);  // new history per camera start
        blind.Reset();
        const float meters_per_unit =
            scale * publisher.processor().params().depth_scale;
        const float near_clip = publisher.processor().params().near_clip;
        std::cout << "Publishing processed depth on " << publisher.topic()
                  << std::endl;

        bool domain_reported = false;
        while (!stop_signal) {
          rs2::frameset fs;
          if (!pipe.try_wait_for_frames(&fs, 1000)) {
            std::cerr << "No depth frame for 1 s" << std::endl;
            continue;
          }
          const rs2::depth_frame raw = fs.get_depth_frame();
          if (!domain_reported) {
            domain_reported = true;
            std::cout << "Depth timestamp domain: "
                      << rs2_timestamp_domain_to_string(
                             raw.get_frame_timestamp_domain())
                      << std::endl;
          }
          const double stamp = CaptureTimeSec(raw);

          // Blind check on the raw frame, before the filters can fill holes.
          if (blind.enabled()) {
            const float frac = BlindDetector::InvalidFraction(
                static_cast<const uint16_t*>(raw.get_data()),
                raw.get_stride_in_bytes() / 2, publisher.processor().crop(),
                meters_per_unit, near_clip);
            publisher.AddBlindFraction(frac);
            const bool was = blind.blind();
            if (blind.Update(frac, std::chrono::steady_clock::now()) != was) {
              char buf[160];
              if (blind.blind()) {
                std::snprintf(buf, sizeof(buf),
                              "Depth BLIND: raw invalid %.0f%% (>= %.0f%% for "
                              "%.1f s) -> publishing all-zero depth",
                              frac * 100.0f, blind.params().enter_ratio * 100.0f,
                              blind.params().enter_time);
              } else {
                // Only the temporal filter keeps history (from before the
                // blind period); the other filters are per frame.
                filters = RsFilterChain(rs_filters);
                std::snprintf(buf, sizeof(buf),
                              "Depth usable again: raw invalid %.0f%% (<= %.0f%% "
                              "for %.1f s) -> processed depth",
                              frac * 100.0f, blind.params().exit_ratio * 100.0f,
                              blind.params().exit_time);
              }
              std::cout << buf << std::endl;
            }
            if (blind.blind()) {
              publisher.PublishZeros(stamp);
              continue;
            }
          }

          // Full-resolution filtering first, then crop + resize.
          const auto t0 = std::chrono::steady_clock::now();
          const rs2::depth_frame f = filters.Process(raw);
          const double filter_ms = std::chrono::duration<double, std::milli>(
                                       std::chrono::steady_clock::now() - t0)
                                       .count();
          const int stride = f.get_stride_in_bytes() / 2;  // Z16: 2 B/pixel
          const auto* z = static_cast<const uint16_t*>(f.get_data());

          // Z16 straight in: only the sampled pixels are converted to
          // meters (* scale). 0 = no return; DepthProcessor clips it to near_clip.
          publisher.PublishZ16(z, f.get_width(), f.get_height(), stride, scale,
                               stamp, filters.empty() ? -1.0 : filter_ms);
        }
        pipe.stop();
      } catch (const rs2::error& e) {
        std::cerr << "RealSense error: " << e.what() << " -- retrying in 1 s"
                  << std::endl;
        sleep(1);
      }
    }
    std::cout << "Depth publisher stopped." << std::endl;
  } catch (const std::exception& e) {
    std::cerr << "Fatal: " << e.what() << std::endl;
    return 1;
  }
  return 0;
}
