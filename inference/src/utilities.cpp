#include "utilities.hpp"
#include <cmath>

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

float WrapToPi(float a) {
    a = std::fmod(a + (float)M_PI, 2.0f * (float)M_PI);
    if (a < 0.0f)
        a += 2.0f * (float)M_PI;
    return a - (float)M_PI;
}
