#include "alg_math.h"

#include <math.h>

namespace alg_math {

/** @brief 将输入值限制在 [lo, hi] 区间。 */
float Clamp(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

/** @brief 无符号码值 → 物理量：将 [0, 2^bits-1] 映射到 [-range, range]。 */
float Decode(uint32_t x, float range, uint32_t bits)
{
    return (2.0f * range * x / ((1UL << bits) - 1U)) - range;
}

/** @brief 物理量 → 16 位无符号码值（双极性）。 */
uint16_t Encode16(float x, float range)
{
    return (uint16_t)((Clamp(x, -range, range) + range) * 65535.0f / (2.0f * range) + 0.5f);
}

/** @brief 物理量 → bits 位无符号码值（双极性）。 */
uint32_t Encode(float x, float range, uint32_t bits)
{
    return (uint32_t)((Clamp(x, -range, range) + range) *
                      ((1UL << bits) - 1U) / (2.0f * range) + 0.5f);
}

/** @brief 物理量 → bits 位无符号码值（单极性 [0, maximum]）。 */
uint32_t Encode_Positive(float x, float maximum, uint32_t bits)
{
    return (uint32_t)(Clamp(x, 0.0f, maximum) *
                      ((1UL << bits) - 1U) / maximum + 0.5f);
}

float Wrap_Angle_Delta(float delta)
{
    return delta - two_pi * floorf(delta / two_pi + 0.5f);
}

float Unit_Triangle(float cycles)
{
    cycles -= floorf(cycles);
    return 4.0f * fabsf(cycles - 0.5f) - 1.0f;
}

}  // namespace alg_math
