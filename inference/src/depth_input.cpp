#include "depth_input.hpp"
#include <unistd.h>
#include <yaml-cpp/yaml.h>
#include <iostream>
#include <algorithm>
#include <memory>
#include <stdexcept>

namespace {
// Rate limit for warnings raised inside the control / DDS loops.
bool ShouldWarn(std::chrono::steady_clock::time_point* last) {
  auto now = std::chrono::steady_clock::now();
  if (now - *last < std::chrono::seconds(1))
    return false;
  *last = now;
  return true;
}
}  // namespace

void DepthInput::Init(const YAML::Node& node, bool real_robot) {
  real_robot_ = real_robot;
  enable_ = node && node["enable"].as<bool>(false);
  if (!enable_) {
    std::cout << "Depth input: disabled" << std::endl;
    return;
  }
  const auto target = node["target"].as<std::string>("policy");
  if (target != "policy" && target != "encoder")
    throw std::runtime_error(
        "depth.target must be 'policy' or 'encoder', got '" + target + "'");
  to_encoder_ = target == "encoder";
  update_interval_ = node["update_interval"].as<int>(1);
  if (update_interval_ < 1)
    throw std::runtime_error("depth.update_interval must be >= 1");
  timeout_ = node["timeout"].as<float>(0.5f);
  zero_ = node["zero_input"].as<bool>(false);
  topic_ = node["topic"].as<std::string>();
  width_ = node["width"].as<int>();
  height_ = node["height"].as<int>();
  if (width_ <= 0 || height_ <= 0)
    throw std::runtime_error("depth.width / depth.height must be > 0");
  stack_frames_ = node["stack_frames"].as<int>(1);
  frame_stride_ = node["frame_stride"].as<int>(1);
  if (stack_frames_ < 1 || frame_stride_ < 1)
    throw std::runtime_error(
        "depth.stack_frames / depth.frame_stride must be >= 1");
  const size_t frame_size = (size_t)width_ * height_;
  ring_.assign((size_t)(stack_frames_ - 1) * frame_stride_ + 1,
               std::vector<float>(frame_size, 0.0f));
  input_.assign(stack_frames_ * frame_size, 0.0f);

  std::cout << "Depth input: topic " << topic_ << " (" << height_ << "x"
            << width_ << ", from "
            << (real_robot_ ? "go2_depth_pub_real" : "unitree_mujoco")
            << ") -> " << target << ", every " << update_interval_
            << " step(s), " << stack_frames_ << " stacked frame(s)";
  if (stack_frames_ > 1)
    std::cout << " " << frame_stride_ << " refresh(es) apart";
  std::cout << std::endl;
}

void DepthInput::Subscribe() {
  if (!enable_ || zero_)
    return;
  subscriber_.reset(
      new unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::HeightMap_>(
          topic_));
  subscriber_->InitChannel(
      std::bind(&DepthInput::MsgHandler, this, std::placeholders::_1), 1);
}

void DepthInput::WaitFirstFrame() {
  if (!enable_)
    return;
  if (zero_) {
    std::cout << "Depth input: forced to zero (blind test), not subscribing to "
              << topic_ << std::endl;
  } else if (real_robot_) {
    std::cout << "Waiting for depth image on " << topic_ << "..." << std::endl;
    while (!frame_.GetDataPtr()) {
      usleep(100000);
    }
    std::cout << "Get depth image Succeeded." << std::endl;
  } else {
    std::cout << "Simulation: depth input is zero until unitree_mujoco "
                 "publishes on "
              << topic_ << std::endl;
  }
}

// Before the first frame arrives (simulation) the input stays zero.
void DepthInput::Update() {
  if (!enable_ || zero_)
    return;  // zero_input: stays all zeros
  auto frame = frame_.GetDataPtr();
  if (frame && real_robot_)
    WarnIfStale(*frame);
  const bool refresh = step_ == 0;
  step_ = (step_ + 1) % update_interval_;
  if (refresh && frame) {
    // The newest frame goes to the back; a refresh without a new frame
    // repeats the last one, so the stack spacing stays in time.
    std::rotate(ring_.begin(), ring_.begin() + 1, ring_.end());
    ring_.back() = frame->data;
    const size_t frame_size = ring_.back().size();
    for (int k = 0; k < stack_frames_; ++k)
      std::copy(ring_[(size_t)k * frame_stride_].begin(),
                ring_[(size_t)k * frame_stride_].end(),
                input_.begin() + k * frame_size);
    // Same machine as the publisher, so the wall clocks agree. Skip stamps
    // that are missing or not wall time (e.g. a simulation clock).
    const double age_ms =
        (std::chrono::duration<double>(
             std::chrono::system_clock::now().time_since_epoch())
             .count() -
         frame->stamp) *
        1e3;
    if (frame->stamp > 0.0 && age_ms >= 0.0 && age_ms < 10e3)
      age_ms_.Add(age_ms);
  }
}

RunningStat DepthInput::TakeAgeStats() {
  const RunningStat s = age_ms_;
  age_ms_ = RunningStat();
  return s;
}

// DDS thread: frames are already the network input; only check the size.
void DepthInput::MsgHandler(const void* message) {
  const auto& msg = *(const unitree_go::msg::dds_::HeightMap_*)message;
  const std::string err = Validate(msg);
  if (!err.empty()) {
    if (ShouldWarn(&err_warn_))
      std::cerr << "Dropping depth image: " << err << std::endl;
    return;
  }
  CheckSource(msg.frame_id());

  auto frame = std::make_shared<Frame>();
  frame->data = msg.data();
  frame->received = std::chrono::steady_clock::now();
  frame->stamp = msg.stamp();
  frame_.SetDataPtr(frame);
}

// Empty if the message matches depth.height x depth.width, else the reason.
std::string DepthInput::Validate(
    const unitree_go::msg::dds_::HeightMap_& msg) const {
  if (msg.width() != (uint32_t)width_ || msg.height() != (uint32_t)height_)
    return "size " + std::to_string(msg.height()) + "x" +
           std::to_string(msg.width()) + " != depth.height x depth.width (" +
           std::to_string(height_) + "x" + std::to_string(width_) + ")";
  if (msg.data().size() != (size_t)width_ * height_)
    return "data size " + std::to_string(msg.data().size()) +
           " != width * height";
  return "";
}

// Report the publisher (frame_id "sim" / "real") whenever it changes, and
// warn if it does not match real_robot.
void DepthInput::CheckSource(const std::string& frame_id) {
  if (frame_id == source_)
    return;
  source_ = frame_id;
  std::cout << "Depth source: '" << source_ << "'" << std::endl;
  if (source_ != (real_robot_ ? "real" : "sim"))
    std::cerr << "WARNING: depth comes from the '" << source_
              << "' publisher but real_robot is "
              << (real_robot_ ? "true" : "false") << std::endl;
}

void DepthInput::WarnIfStale(const Frame& frame) {
  float age = std::chrono::duration<float>(std::chrono::steady_clock::now() -
                                           frame.received)
                  .count();
  if (age > timeout_ && ShouldWarn(&stale_warn_))
    std::cerr << "WARNING: depth image is " << age << " s old" << std::endl;
}
