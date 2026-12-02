#include "go2_deploy/unlities.hpp"
#include <array>
#include <cmath>
#include <cstring>

namespace {

// Raw Go2 LowCmd layout (4-byte aligned) that the CRC is computed over.
struct RawMotorCmd {
  uint8_t mode;
  float q;
  float dq;
  float tau;
  float kp;
  float kd;
  std::array<uint32_t, 3> reserve;
};

struct RawBmsCmd {
  uint8_t off;
  std::array<uint8_t, 3> reserve;
};

struct RawLowCmd {
  std::array<uint8_t, 2> head;
  uint8_t level_flag;
  uint8_t frame_reserve;
  std::array<uint32_t, 2> sn;
  std::array<uint32_t, 2> version;
  uint16_t bandwidth;
  std::array<RawMotorCmd, 20> motor_cmd;
  RawBmsCmd bms;
  std::array<uint8_t, 40> wireless_remote;
  std::array<uint8_t, 12> led;
  std::array<uint8_t, 2> fan;
  uint8_t gpio;
  uint32_t reserve;
  uint32_t crc;
};

}  // namespace

uint32_t crc32_core(uint32_t* ptr, uint32_t len)
{
    unsigned int xbit = 0;
    unsigned int data = 0;
    unsigned int CRC32 = 0xFFFFFFFF;
    const unsigned int dwPolynomial = 0x04c11db7;

    for (unsigned int i = 0; i < len; i++)
    {
        xbit = 1 << 31;
        data = ptr[i];
        for (unsigned int bits = 0; bits < 32; bits++)
        {
            if (CRC32 & 0x80000000)
            {
                CRC32 <<= 1;
                CRC32 ^= dwPolynomial;
            }
            else
            {
                CRC32 <<= 1;
            }

            if (data & xbit)
                CRC32 ^= dwPolynomial;
            xbit >>= 1;
        }
    }

    return CRC32;
}

void GetCrc(unitree_go::msg::LowCmd& msg) {
    RawLowCmd raw;
    std::memset(&raw, 0, sizeof(raw));  // padding is part of the CRC
    std::memcpy(raw.head.data(), msg.head.data(), 2);
    raw.level_flag = msg.level_flag;
    raw.frame_reserve = msg.frame_reserve;
    std::memcpy(raw.sn.data(), msg.sn.data(), 8);
    std::memcpy(raw.version.data(), msg.version.data(), 8);
    raw.bandwidth = msg.bandwidth;

    for (int i = 0; i < 20; ++i) {
        const auto& m = msg.motor_cmd[i];
        raw.motor_cmd[i].mode = m.mode;
        raw.motor_cmd[i].q = m.q;
        raw.motor_cmd[i].dq = m.dq;
        raw.motor_cmd[i].tau = m.tau;
        raw.motor_cmd[i].kp = m.kp;
        raw.motor_cmd[i].kd = m.kd;
        std::memcpy(raw.motor_cmd[i].reserve.data(), m.reserve.data(), 12);
    }

    raw.bms.off = msg.bms_cmd.off;
    std::memcpy(raw.bms.reserve.data(), msg.bms_cmd.reserve.data(), 3);
    std::memcpy(raw.wireless_remote.data(), msg.wireless_remote.data(), 40);
    std::memcpy(raw.led.data(), msg.led.data(), 12);
    std::memcpy(raw.fan.data(), msg.fan.data(), 2);
    raw.gpio = msg.gpio;
    raw.reserve = msg.reserve;

    msg.crc = crc32_core(reinterpret_cast<uint32_t*>(&raw),
                         (sizeof(RawLowCmd) >> 2) - 1);
}

std::vector<float> GetGravityOrientation(const std::vector<float>& q) {
    float qw = q[0], qx = q[1], qy = q[2], qz = q[3];

    return {
        2.0f * (qw * qy - qx * qz),          // x 分量
        -2.0f * (qw * qx + qy * qz),         // y 分量
        1.0f - 2.0f * (qw * qw + qz * qz)    // z 分量
    };
}

float GetYaw(const std::vector<float>& q) {
    float qw = q[0], qx = q[1], qy = q[2], qz = q[3];
    return std::atan2(2.0f * (qw * qz + qx * qy),
                      1.0f - 2.0f * (qy * qy + qz * qz));
}

float Wrap2Pi(float angle) {
    return std::remainder(angle, 2.0f * static_cast<float>(M_PI));
}
