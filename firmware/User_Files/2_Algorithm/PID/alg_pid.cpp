/**
 * @file alg_pid.cpp
 * @brief 带积分限幅和输出变化率限制的力矩 PID。
 */

#include "alg_pid.h"

#include "dm6248_config.h"
#include <math.h>

static float clamp(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

float Class_PID::Step(float error, float error_speed, float dt, float limit,
                      float slew, float &last_torque)
{
    const float raw = DM_PID_KP * error + DM_PID_KI * integral + DM_PID_KD * error_speed;
    if (fabsf(raw) < limit || raw * error < 0.0f)
        integral = clamp(integral + error * dt, -0.5f, 0.5f);
    const float target = clamp(raw, -limit, limit);
    const float value = last_torque + clamp(target - last_torque, -slew * dt, slew * dt);
    last_torque = value;
    return value;
}
