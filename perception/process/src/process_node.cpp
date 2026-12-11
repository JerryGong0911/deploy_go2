#include "process_node.hpp"
#include <iostream>
#include <stdexcept>
#include "runtime.hpp"

namespace {

double Ms(std::chrono::steady_clock::duration d) {
  return std::chrono::duration<double, std::milli>(d).count();
}

}  // namespace

ProcessNode::ProcessNode(const DepthConfig& cfg, Mailbox<RawFrame>* in,
                         DebugSink* debug)
    : Node("process"),
      in_(in),
      debug_(debug),
      proc_(cfg.processing),
      depth_(cfg.topic, "real"),
      rs_filters_(cfg.rs_filters),
      blind_(cfg.blind),
      info_(cfg.topic_prefix + "/processed/info"),
      stats_(cfg.topic) {
  depth_pub::Log() << "Depth processing (real): " << proc_.Describe();
  depth_pub::Log() << "[process] full image: "
                   << RsFilterChain(rs_filters_).Describe();
  depth_pub::Log() << "[process] blind check: " << blind_.Describe();
  depth_pub::Log() << "[process] network input on " << depth_.topic()
                   << ", frame info on " << info_.topic();
}

void ProcessNode::Run() {
  RawFrame in;
  while (!stopping()) {
    if (!in_->Take(&in, std::chrono::milliseconds(200)))
      continue;
    Process(in);
    in = RawFrame();  // release the camera frame
  }
}

void ProcessNode::Process(const RawFrame& in) {
  const auto start = Clock::now();
  if (in.session != session_)
    StartSession(in);
  const rs2::depth_frame raw = in.frame.as<rs2::depth_frame>();
  const bool debug = debug_ && debug_->active();

  InfoJson info;
  info.Num("wait_ms", Ms(start - in.received));
  rs2::frame filtered;
  if (CheckBlind(raw, &info))
    PublishZeros(in, &info);
  else
    filtered = FilterAndPublish(in, raw, &info);
  info_.Write(std_msgs::msg::dds_::String_(info.str()));
  if (debug)
    debug_->Push({in, filtered});
}

void ProcessNode::StartSession(const RawFrame& in) {
  std::string err;
  if (!proc_.SetCamera(in.intr, &err))
    throw std::runtime_error("depth: " + err);  // FOV does not fit: fatal
  const auto& cam = in.intr;
  const auto& c = proc_.crop();
  const auto& p = proc_.params();
  depth_pub::Log() << "Depth source " << cam.width << "x" << cam.height
                   << " (fx " << cam.fx << ", fy " << cam.fy << ", pp "
                   << cam.ppx << ", " << cam.ppy << "): crop x " << c.x << ".."
                   << c.x + c.width - 1 << ", y " << c.y << ".."
                   << c.y + c.height - 1 << " (" << c.width << "x" << c.height
                   << ") -> INTER_NEAREST " << p.out_width << "x"
                   << p.out_height;
  filters_.reset(new RsFilterChain(rs_filters_));  // new history
  blind_.Reset();
  session_ = in.session;
  meters_per_unit_ = in.units * p.depth_scale;
}

bool ProcessNode::CheckBlind(const rs2::depth_frame& raw, InfoJson* info) {
  const float frac = BlindDetector::InvalidFraction(
      static_cast<const uint16_t*>(raw.get_data()),
      raw.get_stride_in_bytes() / 2, proc_.crop(), meters_per_unit_,
      proc_.params().near_clip);
  info->Num("raw_invalid", frac);
  if (!blind_.enabled())
    return false;
  stats_.AddBlindFraction(frac);
  const auto change = blind_.Update(frac, Clock::now());
  if (change != BlindDetector::Change::kNone) {
    // Only the temporal filter keeps history (from before the blind
    // period); the other filters are per frame.
    if (change == BlindDetector::Change::kUsable)
      filters_.reset(new RsFilterChain(rs_filters_));
    depth_pub::Log() << "[process] " << blind_.DescribeChange(change, frac);
  }
  info->Bool("blind", blind_.blind());
  return blind_.blind();
}

void ProcessNode::PublishZeros(const RawFrame& in, InfoJson* info) {
  const auto t0 = Clock::now();
  out_.assign(proc_.OutputSize(), 0.0f);
  stats_.AddZeroed();
  info->Num("latency_ms", Publish(in.stamp, t0).latency_ms);
}

rs2::frame ProcessNode::FilterAndPublish(const RawFrame& in,
                                         const rs2::depth_frame& raw,
                                         InfoJson* info) {
  // Full-resolution filtering first, then crop + resize.
  const auto t0 = Clock::now();
  const rs2::depth_frame f = filters_->Process(raw);
  const double filter_ms = Ms(Clock::now() - t0);
  const int stride = f.get_stride_in_bytes() / 2;  // Z16: 2 B/pixel
  const auto* z = static_cast<const uint16_t*>(f.get_data());
  if (!filters_->empty()) {
    info->Num("filter_ms", filter_ms);
    info->Num("filtered_invalid",
              BlindDetector::InvalidFraction(z, stride, proc_.crop(),
                                             meters_per_unit_,
                                             proc_.params().near_clip));
  }

  // Z16 straight in: only the sampled pixels are converted to meters
  // (* units). 0 = no return; DepthProcessor clips it to near_clip.
  const auto t1 = Clock::now();
  std::string err;
  if (proc_.Process(z, f.get_width(), f.get_height(), stride, in.units, &out_,
                    &err)) {
    if (!filters_->empty())
      stats_.AddFilterMs(filter_ms);
    const Times t = Publish(in.stamp, t1);
    info->Num("process_ms", t.process_ms);
    info->Num("latency_ms", t.latency_ms);
  } else if (t1 - err_warn_ >= std::chrono::seconds(1)) {
    err_warn_ = t1;
    depth_pub::Log(std::cerr) << "Dropping depth image: " << err;
  }
  return filters_->empty() ? rs2::frame() : rs2::frame(f);
}

ProcessNode::Times ProcessNode::Publish(double stamp,
                                        Clock::time_point process_start) {
  const auto now = Clock::now();
  const auto& p = proc_.params();
  depth_.Write(p.out_width, p.out_height, out_.data(), stamp);
  const Times t{Ms(now - process_start),
                (depth_pub::WallTimeSec() - stamp) * 1e3};
  stats_.AddPublished(t.process_ms, t.latency_ms);
  stats_.MaybeReport(now);
  return t;
}
