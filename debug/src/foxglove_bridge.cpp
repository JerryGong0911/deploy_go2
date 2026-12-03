#include "foxglove_bridge.hpp"
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <functional>
#include <initializer_list>
#include <iostream>
#include <stdexcept>
#include "json_writer.hpp"

namespace foxglove_bridge {

namespace {

// Go2 motor slots 0..11 (LowState_ motor_state / LowCmd_ motor_cmd order),
// named like the unitree_mujoco actuators.
constexpr const char* kJointNames[kNumMotors] = {
    "FR_hip", "FR_thigh", "FR_calf", "FL_hip", "FL_thigh", "FL_calf",
    "RR_hip", "RR_thigh", "RR_calf", "RL_hip", "RL_thigh", "RL_calf"};
constexpr const char* kFeet[4] = {"FR", "FL", "RR", "RL"};  // foot_force order

// WirelessController_ keys bits 0..15 (same layout as xKeySwitchUnion in
// inference/inc/joystick.hpp).
constexpr const char* kKeyNames[16] = {
    "R1", "L1", "start", "select", "R2", "L2",    "F1",   "F2",
    "A",  "B",  "X",     "Y",      "up", "right", "down", "left"};

// /motors fields per joint; the last six only once a lowcmd arrived.
constexpr const char* kMotorFields[] = {"q",      "dq", "tau_est", "temp",
                                        "q_des",  "dq_des", "kp",  "kd",
                                        "tau_ff", "q_err"};
constexpr const char* kCmdFields[] = {"mode", "q", "dq", "kp", "kd", "tau"};

double WallTimeSec() {
  return std::chrono::duration<double>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

// Message stamp (wall clock s) if plausible, else now: the simulation may
// stamp with its own clock.
foxglove::messages::Timestamp StampOrNow(double stamp) {
  const double now = WallTimeSec();
  const double t = stamp > 0.0 && std::fabs(now - stamp) < 10.0 ? stamp : now;
  foxglove::messages::Timestamp ts;
  ts.sec = static_cast<uint32_t>(t);
  ts.nsec = static_cast<uint32_t>((t - ts.sec) * 1e9);
  return ts;
}

// ------------------------------------------------------------ JSON schemas
// {"type": "object", "properties": {...}}, like unitree_mujoco's _schema().

void BeginObjectSchema(JsonWriter* j) {
  j->BeginObject().Key("type").String("object").Key("properties").BeginObject();
}
void EndObjectSchema(JsonWriter* j) { j->EndObject().EndObject(); }
void TypeSchema(JsonWriter* j, const char* key, const char* type) {
  j->Key(key).BeginObject().Key("type").String(type).EndObject();
}
template <typename Keys>
void ObjectSchema(JsonWriter* j, const char* key, const Keys& keys,
                  const char* type = "number") {
  j->Key(key);
  BeginObjectSchema(j);
  for (const char* k : keys)
    TypeSchema(j, k, type);
  EndObjectSchema(j);
}
void ObjectSchema(JsonWriter* j, const char* key,
                  std::initializer_list<const char*> keys) {
  ObjectSchema<std::initializer_list<const char*>>(j, key, keys);
}

std::string MotorsSchema() {
  JsonWriter j;
  BeginObjectSchema(&j);
  TypeSchema(&j, "tick", "number");
  for (const char* joint : kJointNames)
    ObjectSchema(&j, joint, kMotorFields);
  EndObjectSchema(&j);
  return j.str();
}

std::string LowCmdSchema() {
  JsonWriter j;
  BeginObjectSchema(&j);
  j.Key("motor_cmd").BeginObject().Key("type").String("array");
  ObjectSchema(&j, "items", kCmdFields);
  j.EndObject();
  EndObjectSchema(&j);
  return j.str();
}

std::string ImuSchema() {
  JsonWriter j;
  BeginObjectSchema(&j);
  ObjectSchema(&j, "quat", {"w", "x", "y", "z"});
  ObjectSchema(&j, "rpy", {"roll", "pitch", "yaw"});
  ObjectSchema(&j, "gyro", {"x", "y", "z"});
  ObjectSchema(&j, "acc", {"x", "y", "z"});
  EndObjectSchema(&j);
  return j.str();
}

std::string LowStateSchema() {
  JsonWriter j;
  BeginObjectSchema(&j);
  TypeSchema(&j, "tick", "number");
  ObjectSchema(&j, "foot_force", kFeet);
  TypeSchema(&j, "power_v", "number");
  TypeSchema(&j, "power_a", "number");
  EndObjectSchema(&j);
  return j.str();
}

std::string JoystickSchema() {
  JsonWriter j;
  BeginObjectSchema(&j);
  for (const char* k : {"lx", "ly", "rx", "ry", "keys"})
    TypeSchema(&j, k, "number");
  ObjectSchema(&j, "buttons", kKeyNames, "boolean");
  EndObjectSchema(&j);
  return j.str();
}

std::string StatsSchema() {
  JsonWriter j;
  BeginObjectSchema(&j);
  for (const char* k : {"lowstate_hz", "lowcmd_hz", "joystick_hz", "depth_hz",
                        "lowcmd_age_ms", "depth_age_ms"})
    TypeSchema(&j, k, "number");
  EndObjectSchema(&j);
  return j.str();
}

// Training camera of the depth network input (perception/DepthProcessor):
// pinhole, square pixels, horizontal FOV hfov; output pixel i looks along
// (i - W / 2) / f, i.e. principal point (W / 2, H / 2), no distortion.
foxglove::messages::CameraCalibration TrainingCamera(uint32_t width,
                                                     uint32_t height,
                                                     double hfov_deg) {
  constexpr double kPi = 3.14159265358979323846;
  const double f = 0.5 * width / std::tan(hfov_deg * kPi / 360.0);
  const double cx = 0.5 * width, cy = 0.5 * height;
  foxglove::messages::CameraCalibration c;
  c.width = width;
  c.height = height;
  c.distortion_model = "plumb_bob";
  c.d = {0.0, 0.0, 0.0, 0.0, 0.0};
  c.k = {f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0};
  c.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  c.p = {f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0};
  return c;
}

void XyzObject(JsonWriter* j, const char* key, const std::array<float, 3>& v) {
  j->Key(key).BeginObject();
  j->Key("x").Number(v[0]).Key("y").Number(v[1]).Key("z").Number(v[2]);
  j->EndObject();
}

}  // namespace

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

// ------------------------------------------------------------ Throttle

void Bridge::Throttle::SetRate(double hz) {
  if (hz < 0.0)
    throw std::runtime_error("rates must be >= 0");
  period_ = hz > 0.0 ? std::chrono::duration_cast<Clock::duration>(
                           std::chrono::duration<double>(1.0 / hz))
                     : Clock::duration::zero();
}

bool Bridge::Throttle::Accept() {
  if (period_ == Clock::duration::zero())
    return true;
  const auto now = Clock::now();
  std::lock_guard<std::mutex> lock(mutex_);
  if (now - last_ < period_)
    return false;
  // Advance by one period (keeps the average rate when messages arrive at a
  // higher, jittery rate); restart after a gap.
  last_ = now - last_ < 2 * period_ ? last_ + period_ : now;
  return true;
}

// ------------------------------------------------------------ Bridge

foxglove::RawChannel Bridge::MakeJsonChannel(const std::string& topic,
                                             const std::string& schema) {
  foxglove::Schema s;
  s.name = topic.substr(1);  // "/motors" -> "motors"
  s.encoding = "jsonschema";
  s.data = reinterpret_cast<const std::byte*>(schema.data());
  s.data_len = schema.size();
  auto channel = foxglove::RawChannel::create(topic, "json", std::move(s));
  if (!channel.has_value())
    throw std::runtime_error("foxglove channel " + topic + ": " +
                             foxglove::strerror(channel.error()));
  return std::move(channel.value());
}

void Bridge::LogJson(foxglove::RawChannel& channel, const std::string& json) {
  channel.log(reinterpret_cast<const std::byte*>(json.data()), json.size());
}

Bridge::Bridge(const YAML::Node& config) {
  foxglove::setLogLevel(foxglove::LogLevel::Warn);
  state_hz_ = config["state_hz"].as<double>(50.0);
  if (state_hz_ <= 0.0)
    throw std::runtime_error("state_hz must be > 0");
  state_throttle_.SetRate(state_hz_);
  joystick_throttle_.SetRate(state_hz_);
  lowcmd_throttle_.SetRate(config["lowcmd_hz"].as<double>(0.0));
  depth_frame_id_ = config["depth_frame_id"].as<std::string>("depth_front_optical");
  depth_hfov_deg_ = config["depth_hfov"].as<double>(78.0);
  if (!(depth_hfov_deg_ > 0.0 && depth_hfov_deg_ < 180.0))
    throw std::runtime_error("depth_hfov must be in (0, 180) deg");

  // Sinks first, so the channels created below are advertised / recorded.
  const auto mcap_pattern = config["mcap_path"].as<std::string>("");
  if (!mcap_pattern.empty()) {
    const std::time_t now = std::time(nullptr);
    std::tm tm{};
    localtime_r(&now, &tm);
    char buf[512];
    if (std::strftime(buf, sizeof(buf), mcap_pattern.c_str(), &tm) == 0)
      throw std::runtime_error("mcap_path: bad or too long '" + mcap_pattern + "'");
    mcap_path_ = buf;
    const auto dir = std::filesystem::path(mcap_path_).parent_path();
    if (!dir.empty())
      std::filesystem::create_directories(dir);
    foxglove::McapWriterOptions options;
    options.path = mcap_path_;
    auto mcap = foxglove::McapWriter::create(options);
    if (!mcap.has_value())
      throw std::runtime_error("mcap " + mcap_path_ + ": " +
                               foxglove::strerror(mcap.error()));
    mcap_.emplace(std::move(mcap.value()));
    std::cout << "Recording MCAP: " << mcap_path_ << std::endl;
  }
  const auto host = config["host"].as<std::string>("127.0.0.1");
  const auto port = config["port"].as<uint16_t>(8765);
  foxglove::WebSocketServerOptions options;
  options.name = "go2_deploy";
  options.host = host;
  options.port = port;
  auto server = foxglove::WebSocketServer::create(std::move(options));
  if (!server.has_value())
    throw std::runtime_error(
        "foxglove server on " + host + ":" + std::to_string(port) + ": " +
        foxglove::strerror(server.error()) +
        " (port in use? unitree_mujoco's bridge serves 8765 in simulation)");
  server_.emplace(std::move(server.value()));
  std::cout << "Foxglove: ws://" << host << ":" << server_->port()
            << " (Foxglove -> Open connection -> Foxglove WebSocket)"
            << std::endl;

  const bool lowcmd = config["lowcmd"].as<bool>(true);
  const bool joystick = config["joystick"].as<bool>(true);
  const bool depth = config["depth_processed"].as<bool>(true);

  motors_ch_.emplace(MakeJsonChannel("/motors", MotorsSchema()));
  imu_ch_.emplace(MakeJsonChannel("/imu", ImuSchema()));
  lowstate_ch_.emplace(MakeJsonChannel("/lowstate", LowStateSchema()));
  stats_ch_.emplace(MakeJsonChannel("/bridge_stats", StatsSchema()));
  if (lowcmd)
    lowcmd_ch_.emplace(MakeJsonChannel("/lowcmd", LowCmdSchema()));
  if (joystick)
    joystick_ch_.emplace(MakeJsonChannel("/joystick", JoystickSchema()));
  if (depth) {
    auto ch = foxglove::messages::RawImageChannel::create("/depth/processed");
    if (!ch.has_value())
      throw std::runtime_error(std::string("foxglove channel /depth/processed: ") +
                               foxglove::strerror(ch.error()));
    depth_ch_.emplace(std::move(ch.value()));
    auto info = foxglove::messages::CameraCalibrationChannel::create(
        "/depth/processed/camera_info");
    if (!info.has_value())
      throw std::runtime_error(
          std::string("foxglove channel /depth/processed/camera_info: ") +
          foxglove::strerror(info.error()));
    depth_info_ch_.emplace(std::move(info.value()));
  }

  // Subscribe only. rt/lowcmd is always read: /motors carries its targets.
  using std::placeholders::_1;
  const auto lowstate_topic = config["lowstate_topic"].as<std::string>();
  const auto lowcmd_topic = config["lowcmd_topic"].as<std::string>();
  lowstate_sub_.reset(
      new unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::LowState_>(
          lowstate_topic));
  lowstate_sub_->InitChannel(std::bind(&Bridge::OnLowState, this, _1), 1);
  lowcmd_sub_.reset(
      new unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::LowCmd_>(
          lowcmd_topic));
  lowcmd_sub_->InitChannel(std::bind(&Bridge::OnLowCmd, this, _1), 1);
  std::cout << "  " << lowstate_topic << " -> /motors, /imu, /lowstate (max "
            << state_hz_ << " Hz)" << std::endl;
  std::cout << "  " << lowcmd_topic << " -> "
            << (lowcmd ? "/lowcmd, " : "") << "/motors targets" << std::endl;
  if (joystick) {
    const auto topic = config["joystick_topic"].as<std::string>();
    joystick_sub_.reset(new unitree::robot::ChannelSubscriber<
                        unitree_go::msg::dds_::WirelessController_>(topic));
    joystick_sub_->InitChannel(std::bind(&Bridge::OnJoystick, this, _1), 1);
    std::cout << "  " << topic << " -> /joystick" << std::endl;
  }
  if (depth) {
    const auto topic = config["depth_topic"].as<std::string>();
    depth_sub_.reset(
        new unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::HeightMap_>(
            topic));
    depth_sub_->InitChannel(std::bind(&Bridge::OnDepth, this, _1), 1);
    std::cout << "  " << topic << " -> /depth/processed + camera_info (frame "
              << depth_frame_id_ << ", hfov " << depth_hfov_deg_ << " deg)"
              << std::endl;
  }
  rate_window_start_ = Clock::now();
}

Bridge::~Bridge() {
  // Stop the DDS callbacks before the channels / sinks they log to go away.
  lowstate_sub_.reset();
  lowcmd_sub_.reset();
  joystick_sub_.reset();
  depth_sub_.reset();
  if (mcap_) {
    const auto err = mcap_->close();
    if (err != foxglove::FoxgloveError::Ok)
      std::cerr << "mcap close: " << foxglove::strerror(err) << std::endl;
    else
      std::cout << "Saved " << mcap_path_ << std::endl;
  }
  if (server_)
    server_->stop();
}

// ------------------------------------------------------------ DDS callbacks

// /motors (+ latest lowcmd targets), /imu, /lowstate at state_hz.
void Bridge::OnLowState(const void* message) {
  lowstate_rate_.count.fetch_add(1, std::memory_order_relaxed);
  if (!state_throttle_.Accept())
    return;
  const auto& msg = *static_cast<const unitree_go::msg::dds_::LowState_*>(message);
  const auto& m = msg.motor_state();
  std::optional<CmdTargets> cmd;
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    cmd = cmd_;
  }

  JsonWriter j;
  j.BeginObject().Key("tick").Number(msg.tick());
  for (int i = 0; i < kNumMotors; ++i) {
    j.Key(kJointNames[i]).BeginObject();
    j.Key("q").Number(m[i].q()).Key("dq").Number(m[i].dq());
    j.Key("tau_est").Number(m[i].tau_est()).Key("temp").Number(m[i].temperature());
    if (cmd) {
      j.Key("q_des").Number(cmd->q[i]).Key("dq_des").Number(cmd->dq[i]);
      j.Key("kp").Number(cmd->kp[i]).Key("kd").Number(cmd->kd[i]);
      j.Key("tau_ff").Number(cmd->tau[i]).Key("q_err").Number(cmd->q[i] - m[i].q());
    }
    j.EndObject();
  }
  j.EndObject();
  LogJson(*motors_ch_, j.str());

  const auto& imu = msg.imu_state();
  const auto& q = imu.quaternion();  // w, x, y, z
  j.Clear();
  j.BeginObject();
  j.Key("quat").BeginObject().Key("w").Number(q[0]).Key("x").Number(q[1]);
  j.Key("y").Number(q[2]).Key("z").Number(q[3]).EndObject();
  j.Key("rpy").BeginObject().Key("roll").Number(imu.rpy()[0]);
  j.Key("pitch").Number(imu.rpy()[1]).Key("yaw").Number(imu.rpy()[2]).EndObject();
  XyzObject(&j, "gyro", imu.gyroscope());
  XyzObject(&j, "acc", imu.accelerometer());
  j.EndObject();
  LogJson(*imu_ch_, j.str());

  j.Clear();
  j.BeginObject().Key("tick").Number(msg.tick());
  j.Key("foot_force").BeginObject();
  for (int i = 0; i < 4; ++i)
    j.Key(kFeet[i]).Number(msg.foot_force()[i]);
  j.EndObject();
  j.Key("power_v").Number(msg.power_v()).Key("power_a").Number(msg.power_a());
  j.EndObject();
  LogJson(*lowstate_ch_, j.str());
}

// Keeps the targets for /motors; /lowcmd as received (up to lowcmd_hz).
void Bridge::OnLowCmd(const void* message) {
  lowcmd_rate_.count.fetch_add(1, std::memory_order_relaxed);
  const auto& msg = *static_cast<const unitree_go::msg::dds_::LowCmd_*>(message);
  const auto& c = msg.motor_cmd();
  CmdTargets t;
  for (int i = 0; i < kNumMotors; ++i) {
    t.q[i] = c[i].q();
    t.dq[i] = c[i].dq();
    t.kp[i] = c[i].kp();
    t.kd[i] = c[i].kd();
    t.tau[i] = c[i].tau();
  }
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    cmd_ = t;
    cmd_received_ = Clock::now();
  }
  if (!lowcmd_ch_ || !lowcmd_throttle_.Accept())
    return;
  JsonWriter j;
  j.BeginObject().Key("motor_cmd").BeginArray();
  for (int i = 0; i < kNumMotors; ++i) {
    j.BeginObject().Key("mode").Number(c[i].mode());
    j.Key("q").Number(t.q[i]).Key("dq").Number(t.dq[i]);
    j.Key("kp").Number(t.kp[i]).Key("kd").Number(t.kd[i]);
    j.Key("tau").Number(t.tau[i]).EndObject();
  }
  j.EndArray().EndObject();
  LogJson(*lowcmd_ch_, j.str());
}

void Bridge::OnJoystick(const void* message) {
  joystick_rate_.count.fetch_add(1, std::memory_order_relaxed);
  if (!joystick_throttle_.Accept())
    return;
  const auto& msg =
      *static_cast<const unitree_go::msg::dds_::WirelessController_*>(message);
  JsonWriter j;
  j.BeginObject();
  j.Key("lx").Number(msg.lx()).Key("ly").Number(msg.ly());
  j.Key("rx").Number(msg.rx()).Key("ry").Number(msg.ry());
  j.Key("keys").Number(msg.keys());
  j.Key("buttons").BeginObject();
  for (int i = 0; i < 16; ++i)
    j.Key(kKeyNames[i]).Bool((msg.keys() >> i) & 1u);
  j.EndObject().EndObject();
  LogJson(*joystick_ch_, j.str());
}

// HeightMap_ as used by the depth pipeline: width x height row-major floats,
// every frame (12 KB at 48 x 64), plus the training camera's camera_info.
void Bridge::OnDepth(const void* message) {
  depth_rate_.count.fetch_add(1, std::memory_order_relaxed);
  const auto& msg = *static_cast<const unitree_go::msg::dds_::HeightMap_*>(message);
  const size_t n = static_cast<size_t>(msg.width()) * msg.height();
  if (msg.width() <= 0 || msg.height() <= 0 || msg.data().size() != n)
    return;  // malformed; go2_deploy_cpp reports size mismatches
  depth_stamp_.store(msg.stamp(), std::memory_order_relaxed);
  foxglove::messages::RawImage image;
  image.timestamp = StampOrNow(msg.stamp());
  image.frame_id = depth_frame_id_;
  image.width = msg.width();
  image.height = msg.height();
  image.encoding = "32FC1";
  image.step = msg.width() * sizeof(float);
  image.data.resize(n * sizeof(float));
  std::memcpy(image.data.data(), msg.data().data(), image.data.size());
  depth_ch_->log(image);

  // Same stamp / frame: the 3D panel draws the training camera frustum.
  auto info = TrainingCamera(image.width, image.height, depth_hfov_deg_);
  info.timestamp = image.timestamp;
  info.frame_id = depth_frame_id_;
  depth_info_ch_->log(info);
}

// ------------------------------------------------------------ main thread

void Bridge::PublishStats() {
  const auto now = Clock::now();
  const double dt = std::chrono::duration<double>(now - rate_window_start_).count();
  if (dt >= 1.0) {
    for (Rate* r : {&lowstate_rate_, &lowcmd_rate_, &joystick_rate_, &depth_rate_}) {
      const uint64_t c = r->count.load(std::memory_order_relaxed);
      r->hz = (c - r->window_count) / dt;
      r->window_count = c;
    }
    rate_window_start_ = now;
  }
  JsonWriter j;
  j.BeginObject();
  j.Key("lowstate_hz").Number(lowstate_rate_.hz);
  j.Key("lowcmd_hz").Number(lowcmd_rate_.hz);
  if (joystick_sub_)
    j.Key("joystick_hz").Number(joystick_rate_.hz);
  if (depth_sub_)
    j.Key("depth_hz").Number(depth_rate_.hz);
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    if (cmd_)
      j.Key("lowcmd_age_ms").Number(
          std::chrono::duration<double, std::milli>(now - cmd_received_).count());
  }
  const double stamp = depth_stamp_.load(std::memory_order_relaxed);
  const double depth_age_ms = (WallTimeSec() - stamp) * 1e3;
  if (stamp > 0.0 && depth_age_ms >= 0.0 && depth_age_ms < 10e3)
    j.Key("depth_age_ms").Number(depth_age_ms);
  j.EndObject();
  LogJson(*stats_ch_, j.str());
}

void Bridge::Report() {
  auto rate = [](const char* name, const Rate& r) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), " %s %.1f Hz%s", name, r.hz,
                  r.hz > 0.0 ? "" : " (NO DATA)");
    return std::string(buf);
  };
  std::string line = "foxglove: " + std::to_string(server_->clientCount()) +
                     " client(s); DDS" + rate("lowstate", lowstate_rate_) +
                     rate("lowcmd", lowcmd_rate_);
  if (joystick_sub_)
    line += rate("joystick", joystick_rate_);
  if (depth_sub_)
    line += rate("depth", depth_rate_);
  std::cout << line << std::endl;
}

}  // namespace foxglove_bridge
