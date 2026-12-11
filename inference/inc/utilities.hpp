#ifndef __UTILITIES_HPP__
#define __UTILITIES_HPP__

#include <cstdint>
#include <vector>

uint32_t crc32_core(uint32_t* ptr, uint32_t len);
std::vector<float> GetGravityOrientation(const std::vector<float>& q);
// Yaw [rad] of quaternion q = [w, x, y, z], same as atan2 of the rotated
// forward vector in legged_gym.
float GetYaw(const std::vector<float>& q);
// Wrap an angle to [-pi, pi).
float WrapToPi(float a);

#endif