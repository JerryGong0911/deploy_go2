#ifndef __UNLITIES_HPP__
#define __UNLITIES_HPP__

#include <cstdint>
#include <vector>
#include <unitree_go/msg/low_cmd.hpp>

uint32_t crc32_core(uint32_t* ptr, uint32_t len);

// Fills msg.crc. The ROS message layout differs from the raw DDS struct the
// robot checks, so the fields are packed into that struct first (same as
// unitree_ros2 example/src/src/common/motor_crc.cpp).
void GetCrc(unitree_go::msg::LowCmd& msg);

std::vector<float> GetGravityOrientation(const std::vector<float>& q);

// Yaw [rad] in [-pi, pi] from a (w, x, y, z) quaternion.
float GetYaw(const std::vector<float>& q);

// Wraps an angle [rad] to [-pi, pi].
float Wrap2Pi(float angle);

#endif
