#ifndef DM_MC01_V2_ALG_MATH_H
#define DM_MC01_V2_ALG_MATH_H

#include <stdint.h>

namespace alg_math {

constexpr float pi = 3.14159265f;
constexpr float two_pi = 6.283185307f;
constexpr float half_pi = 1.5707963268f;
// 保留 5 秒半余弦轨迹原来的两个单精度系数。
constexpr float pi_per_five_seconds = 0.6283185307f;
constexpr float half_pi_per_five_seconds = 0.3141592654f;

float Clamp(float x, float lo, float hi);

// range 和 maximum 为正，bits 为码宽（当前调用使用 12 或 16 位）。
float Decode(uint32_t x, float range, uint32_t bits);
uint16_t Encode16(float x, float range);
uint32_t Encode(float x, float range, uint32_t bits);
uint32_t Encode_Positive(float x, float maximum, uint32_t bits);

// 将跨界角度增量折回到以零为中心的 2π 区间。
float Wrap_Angle_Delta(float delta);
// 输入为累计周期数，输出从 +1 开始的单位幅值三角波。
float Unit_Triangle(float cycles);

}  // namespace alg_math

#endif  // DM_MC01_V2_ALG_MATH_H
