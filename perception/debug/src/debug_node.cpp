#include "debug_node.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <opencv2/imgproc.hpp>

namespace {

constexpr auto kCheckPeriod = std::chrono::milliseconds(500);  // subscribers
constexpr auto kWait = std::chrono::milliseconds(200);

}  // namespace

DebugNode::DebugNode(const DepthConfig& cfg)
    : Node("debug"),
      proc_(cfg.processing),
      preview_width_(cfg.debug.preview_width),
      period_(std::chrono::duration_cast<Clock::duration>(
          std::chrono::duration<double>(1.0 / cfg.debug.hz))),
      raw_(cfg.topic_prefix + "/raw", "real"),
      filtered_(cfg.topic_prefix + "/filtered", "real"),
      unfiltered_(cfg.topic_prefix + "/unfiltered", "real"),
      camera_info_(cfg.topic_prefix + "/camera_info") {
  depth_pub::Log() << "[debug] " << raw_.topic() << ", " << filtered_.topic()
                   << ", " << unfiltered_.topic() << ", "
                   << camera_info_.topic() << " (max " << cfg.debug.hz
                   << " Hz, preview width " << preview_width_
                   << "): asleep until subscribed";
}

int DebugNode::Matched() {
  return std::max({raw_.Matched(), filtered_.Matched(), unfiltered_.Matched(),
                   camera_info_.Matched()});
}

void DebugNode::Run() {
  auto next_check = Clock::now();
  auto next_pub = Clock::now();
  ReportTimer report;
  DebugFrame f;
  while (!stopping()) {
    const auto now = Clock::now();
    if (now >= next_check) {
      next_check = now + kCheckPeriod;
      const bool want = Matched() > 0;
      if (want != active_) {
        active_ = want;
        if (!want)
          box_.Clear();
        next_camera_info_ = now;  // at once when awake
        published_ = 0;
        report.Restart(now);
        depth_pub::Log() << (want ? "[debug] subscriber found -> debug images on"
                           : "[debug] no subscriber -> asleep");
      }
    }
    double dt;
    if (active_ && report.Due(now, &dt)) {
      char buf[64];
      std::snprintf(buf, sizeof(buf), "[debug] %.1f Hz debug images",
                    published_ / dt);
      depth_pub::Log() << buf;
      published_ = 0;
    }
    // Nothing arrives while asleep: wakes every kWait to check subscribers.
    if (!box_.Take(&f, kWait))
      continue;
    const auto t = Clock::now();
    if (!active_ || t < next_pub) {
      f = DebugFrame();
      continue;
    }
    // Advance by one period (keeps the average rate with 30 Hz input),
    // restart after a gap.
    next_pub = t - next_pub < 2 * period_ ? next_pub + period_ : t + period_;
    Publish(f);
    f = DebugFrame();
    ++published_;
  }
}

void DebugNode::Publish(const DebugFrame& f) {
  const RawFrame& in = f.raw;
  if (in.session != session_) {
    std::string err;
    if (!proc_.SetCamera(in.intr, &err)) {
      depth_pub::Log(std::cerr) << "[debug] " << err;
      return;
    }
    session_ = in.session;
    next_camera_info_ = Clock::now();  // new intrinsics: at once
  }
  if (Clock::now() >= next_camera_info_) {
    next_camera_info_ = Clock::now() + std::chrono::seconds(1);
    PublishCameraInfo();
  }
  const float meters_per_unit = in.units * proc_.params().depth_scale;
  if (Preview(in.frame, meters_per_unit))
    raw_.Write(meters_.cols, meters_.rows, meters_.ptr<float>(), in.stamp);
  if (f.filtered && Preview(f.filtered, meters_per_unit))
    filtered_.Write(meters_.cols, meters_.rows, meters_.ptr<float>(),
                    in.stamp);

  // Network input from the raw image, same processing as the published one
  // minus the librealsense filters.
  const rs2::video_frame v = in.frame.as<rs2::video_frame>();
  std::string err;
  if (proc_.Process(static_cast<const uint16_t*>(v.get_data()), v.get_width(),
                    v.get_height(), v.get_stride_in_bytes() / 2, in.units,
                    &out_, &err)) {
    const auto& p = proc_.params();
    unfiltered_.Write(p.out_width, p.out_height, out_.data(), in.stamp);
  }
}

bool DebugNode::Preview(const rs2::frame& frame, float meters_per_unit) {
  const rs2::video_frame v = frame.as<rs2::video_frame>();
  const auto& cam = proc_.camera();
  if (!v || v.get_width() != cam.width || v.get_height() != cam.height)
    return false;
  const auto& c = proc_.crop();
  int w, h;
  PreviewSize(&w, &h);
  const cv::Mat src(v.get_height(), v.get_width(), CV_16UC1,
                    const_cast<void*>(v.get_data()),
                    (size_t)v.get_stride_in_bytes());
  cv::resize(src(cv::Rect(c.x, c.y, c.width, c.height)), small_,
             cv::Size(w, h), 0.0, 0.0, cv::INTER_NEAREST);
  small_.convertTo(meters_, CV_32F, meters_per_unit);  // continuous
  return true;
}

void DebugNode::PreviewSize(int* width, int* height) const {
  const auto& c = proc_.crop();
  *width = std::min(preview_width_, c.width);
  *height = std::max(1, (int)std::lround((double)*width * c.height / c.width));
}

namespace {

InfoJson Intrinsics(int width, int height, double fx, double fy, double cx,
                    double cy) {
  InfoJson j;
  j.Num("width", width).Num("height", height);
  j.Num("fx", fx).Num("fy", fy).Num("cx", cx).Num("cy", cy);
  return j;
}

}  // namespace

// INTER_NEAREST from crop c to w x h takes, for output pixel u, the source
// pixel c.x + floor(u * c.width / w): u_src ~= c.x + u * s with s = c.width /
// w, so a point projecting to u_src = fx X / Z + ppx lands at
// u = (fx / s) X / Z + (ppx - c.x) / s (same in y).
void DebugNode::PublishCameraInfo() {
  const auto& cam = proc_.camera();
  const auto& c = proc_.crop();
  auto resized = [&](int w, int h) {
    const double sx = (double)c.width / w, sy = (double)c.height / h;
    return Intrinsics(w, h, cam.fx / sx, cam.fy / sy, (cam.ppx - c.x) / sx,
                      (cam.ppy - c.y) / sy);
  };
  int pw, ph;
  PreviewSize(&pw, &ph);
  InfoJson j;
  j.Obj("source", Intrinsics(cam.width, cam.height, cam.fx, cam.fy, cam.ppx,
                             cam.ppy));
  j.Obj("network", resized(proc_.params().out_width, proc_.params().out_height));
  j.Obj("preview", resized(pw, ph));
  camera_info_.Write(std_msgs::msg::dds_::String_(j.str()));
}
