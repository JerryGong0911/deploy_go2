#ifndef DEBUG_INC_FOXGLOVE_BRIDGE_HPP_
#define DEBUG_INC_FOXGLOVE_BRIDGE_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <foxglove/channel.hpp>
#include <foxglove/foxglove.hpp>
#include <foxglove/mcap.hpp>
#include <foxglove/messages.hpp>
#include <foxglove/websocket.hpp>
#include <mutex>
#include <optional>
#include <string>
#include <vector>
#include <unitree/idl/go2/HeightMap_.hpp>
#include <unitree/idl/go2/LowCmd_.hpp>
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/idl/go2/WirelessController_.hpp>
#include <unitree/idl/ros2/String_.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

namespace YAML {
class Node;
}

// go2_foxglove_bridge: forwards DDS topics (unitree_sdk2) to Foxglove for
// debugging, over a WebSocket server and optionally into an MCAP file
// (debug/config/foxglove_config.yaml, which lists the topics). Subscribe
// only: it creates no DDS publisher, so it cannot command the robot.
//
// Mirrors unitree_mujoco's Foxglove bridge (simulate_python/visualize_debug):
// /motors, /lowcmd, /imu and /depth/processed have the same names and layout,
// so one Foxglove layout works in simulation and on the robot. The depth
// pipeline topics of go2_depth_pub_real (before / after processing info,
// debug images; unitree_mujoco's depth publisher sends the same ones in
// simulation, minus filtered) are forwarded too; subscribing the debug images
// is what wakes its debug node.
namespace foxglove_bridge {

// Relative to build/, where the binaries are run from.
constexpr const char* kConfigPath = "../debug/config/foxglove_config.yaml";
constexpr int kNumMotors = 12;

// DDS domain / interface from the bridge config, same selection as
// go2_deploy_cpp: real_robot -> domain 0 on network_interface, else
// sim_domain_id on lo.
void InitDds(const YAML::Node& config);

class Bridge {
 public:
  // Opens the WebSocket server (and MCAP file) and subscribes the topics.
  explicit Bridge(const YAML::Node& config);
  // Unsubscribes first (no callback runs afterwards), then closes the sinks.
  ~Bridge();

  // Rate of /bridge_stats, i.e. of the main loop calling PublishStats().
  double state_hz() const { return state_hz_; }
  // /bridge_stats; rates are updated over >= 1 s windows. Main thread.
  void PublishStats();
  // Prints connected clients and the DDS rates on stdout. Main thread.
  void Report();

 private:
  using Clock = std::chrono::steady_clock;

  // Max-rate gate for a DDS callback; keeps the average at the limit.
  class Throttle {
   public:
    void SetRate(double hz);  // 0 = every message
    bool Accept();

   private:
    Clock::duration period_{};
    Clock::time_point last_{};
    std::mutex mutex_;
  };

  // Messages per DDS topic: counted in the callback, rate in the main thread.
  struct Rate {
    std::atomic<uint64_t> count{0};
    uint64_t window_count = 0;
    double hz = 0.0;
  };

  // Latest rt/lowcmd targets for /motors (q_des ...).
  struct CmdTargets {
    std::array<float, kNumMotors> q{}, dq{}, kp{}, kd{}, tau{};
  };

  // JSON channel with a JSON schema (Plot autocompletes the paths).
  static foxglove::RawChannel MakeJsonChannel(const std::string& topic,
                                              const std::string& schema);
  static void LogJson(foxglove::RawChannel& channel, const std::string& json);

  void OnLowState(const void* message);
  void OnLowCmd(const void* message);
  void OnJoystick(const void* message);
  void OnDepth(const void* message);
  // HeightMap_ (2D float grid) -> 32FC1 image on channel.
  void LogHeightMap(foxglove::messages::RawImageChannel& channel,
                    const unitree_go::msg::dds_::HeightMap_& msg);
  void OnDepthDebug(foxglove::messages::RawImageChannel* channel,
                    const void* message);
  // std_msgs String_ carrying JSON -> JSON channel, as is.
  void OnDepthInfo(foxglove::RawChannel* channel, const void* message);
  // go2_depth_pub_real camera_info (JSON intrinsics) -> CameraCalibration.
  void OnDepthCameraInfo(const void* message);

  double state_hz_ = 50.0;
  std::string depth_frame_id_;

  // Sinks (all channels log to the default context, i.e. to both).
  std::optional<foxglove::WebSocketServer> server_;
  std::optional<foxglove::McapWriter> mcap_;
  std::string mcap_path_;

  std::optional<foxglove::RawChannel> motors_ch_, imu_ch_, lowstate_ch_,
      lowcmd_ch_, joystick_ch_, stats_ch_, raw_info_ch_, processed_info_ch_;
  std::optional<foxglove::messages::RawImageChannel> depth_ch_, raw_ch_,
      filtered_ch_, unfiltered_ch_;
  // network (/depth/processed, /depth/unfiltered), preview (/depth/raw,
  // /depth/filtered) intrinsics.
  std::optional<foxglove::messages::CameraCalibrationChannel> network_calib_ch_,
      preview_calib_ch_;

  Throttle state_throttle_, lowcmd_throttle_, joystick_throttle_;
  Rate lowstate_rate_, lowcmd_rate_, joystick_rate_, depth_rate_,
      depth_info_rate_, depth_debug_rate_;
  Clock::time_point rate_window_start_;

  std::mutex cmd_mutex_;  // guards cmd_ and cmd_received_
  std::optional<CmdTargets> cmd_;  // none until the first lowcmd
  Clock::time_point cmd_received_{};
  std::atomic<double> depth_stamp_{0.0};  // last depth capture stamp, wall s

  unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::LowState_>
      lowstate_sub_;
  unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::LowCmd_>
      lowcmd_sub_;
  unitree::robot::ChannelSubscriberPtr<
      unitree_go::msg::dds_::WirelessController_>
      joystick_sub_;
  unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::HeightMap_>
      depth_sub_;
  // go2_depth_pub_real <depth_prefix>/...: raw/info, processed/info; raw,
  // filtered, unfiltered.
  std::vector<unitree::robot::ChannelSubscriberPtr<std_msgs::msg::dds_::String_>>
      depth_info_subs_;  // + camera_info (with depth_debug)
  std::vector<
      unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::HeightMap_>>
      depth_debug_subs_;
};

}  // namespace foxglove_bridge

#endif  // DEBUG_INC_FOXGLOVE_BRIDGE_HPP_
