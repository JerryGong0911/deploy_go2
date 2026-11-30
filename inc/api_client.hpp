#ifndef API_CLIENT_HPP__
#define API_CLIENT_HPP__

#include <chrono>
#include <cstdint>
#include <future>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <unitree_api/msg/request.hpp>
#include <unitree_api/msg/response.hpp>

// Sport API (/api/sport), see unitree_ros2 include/common/ros2_sport_client.h
constexpr int64_t kSportApiStandDown = 1005;
// Motion switcher API (/api/motion_switcher)
constexpr int64_t kMotionSwitcherApiCheckMode = 1001;
constexpr int64_t kMotionSwitcherApiReleaseMode = 1003;

// Request/response client for a Unitree service over ROS 2 topics
// (/api/<service>/request, /api/<service>/response), like the BaseClient of
// the unitree_ros2 examples. Responses are matched by request id.
//
// Call() blocks, so the node must be spun by another thread, and it must not
// be called from a callback of that node.
class ApiClient {
 public:
  static constexpr int32_t kTimeout = -1;  // no matched peer / no response

  ApiClient(rclcpp::Node* node, const std::string& service);

  // Returns 0 on success (response body in *data if given), the non-zero
  // status code of the response, or kTimeout.
  int32_t Call(int64_t api_id, const std::string& parameter = "",
               std::string* data = nullptr,
               std::chrono::milliseconds timeout = std::chrono::seconds(5));

 private:
  void ResponseHandler(unitree_api::msg::Response::SharedPtr msg);

  rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr request_pub_;
  rclcpp::Subscription<unitree_api::msg::Response>::SharedPtr response_sub_;

  std::mutex mutex_;  // guards pending_id_ and promise_
  int64_t pending_id_ = -1;
  std::promise<unitree_api::msg::Response> promise_;
};

#endif
