#include "go2_deploy/api_client.hpp"
#include <thread>

ApiClient::ApiClient(rclcpp::Node* node, const std::string& service) {
  request_pub_ = node->create_publisher<unitree_api::msg::Request>(
      "/api/" + service + "/request", rclcpp::QoS(10));
  response_sub_ = node->create_subscription<unitree_api::msg::Response>(
      "/api/" + service + "/response", rclcpp::QoS(10),
      [this](unitree_api::msg::Response::SharedPtr msg) {
        ResponseHandler(msg);
      });
}

int32_t ApiClient::Call(int64_t api_id, const std::string& parameter,
                        std::string* data, std::chrono::milliseconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;

  // A request published before discovery has matched the service is lost.
  while (request_pub_->get_subscription_count() == 0 ||
         response_sub_->get_publisher_count() == 0) {
    if (std::chrono::steady_clock::now() >= deadline || !rclcpp::ok())
      return kTimeout;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  unitree_api::msg::Request req;
  req.header.identity.id =
      std::chrono::steady_clock::now().time_since_epoch().count();
  req.header.identity.api_id = api_id;
  req.parameter = parameter;

  std::future<unitree_api::msg::Response> future;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    promise_ = std::promise<unitree_api::msg::Response>();
    future = promise_.get_future();
    pending_id_ = req.header.identity.id;
  }

  request_pub_->publish(req);
  const auto status = future.wait_until(deadline);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_id_ = -1;
  }
  if (status != std::future_status::ready)
    return kTimeout;

  const auto res = future.get();
  if (res.header.status.code != 0)
    return res.header.status.code;
  if (data)
    *data = res.data;
  return 0;
}

void ApiClient::ResponseHandler(unitree_api::msg::Response::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (pending_id_ < 0 || msg->header.identity.id != pending_id_)
    return;
  pending_id_ = -1;  // fulfil the promise only once
  promise_.set_value(*msg);
}
