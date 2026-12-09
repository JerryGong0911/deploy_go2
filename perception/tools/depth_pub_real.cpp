// Real-robot depth publisher (go2_depth_pub_real): RealSense Z16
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
#include <exception>
#include <iostream>
#include <librealsense2/rs.hpp>
#include <string>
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

// Opens the camera; returns the depth scale (raw Z16 unit -> meters) and the
// depth stream intrinsics.
float StartCamera(rs2::pipeline* pipe, const std::string& serial, int width,
                  int height, int fps, CameraIntrinsics* intr) {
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
  return dev.first<rs2::depth_sensor>().get_depth_scale();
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

    // Same DDS domain / interface selection as go2_deploy_cpp, so the
    // camera can also be tested on its own on a desk.
    depth_pub::InitDds(config);
    depth_pub::Publisher publisher(depth, /*real=*/true);
    const YAML::Node rs_filters = depth["real"]["rs_filters"];
    std::cout << "Full image: " << RsFilterChain(rs_filters).Describe()
              << std::endl;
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
            StartCamera(&pipe, serial, width, height, fps, &intr);
        publisher.SetCamera(intr);  // throws if the FOV does not fit: fatal
        RsFilterChain filters(rs_filters);  // new history per camera start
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
