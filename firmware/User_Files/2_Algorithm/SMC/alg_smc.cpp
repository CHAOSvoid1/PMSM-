/**
 * @file alg_smc.cpp
 * @brief 标准及演示工况的超螺旋滑模控制律。
 */

#include "alg_smc.h"

#include "dm6248_config.h"
#include <math.h>

static float clamp(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

float Class_SMC::Calculate(const Struct_Gains &gains, float &last_torque,
                      float ref, float ref_speed, float position, float speed,
                      float dt, float limit, float slew, bool rate_aware)
{
    if (!isfinite(ref) || !isfinite(ref_speed) ||
        !isfinite(position) || !isfinite(speed) || dt < 0.0005f || dt > 0.005f)
        return 0.0f;
    const float error_speed = ref_speed - speed;
    const float s = error_speed + gains.lambda * (ref - position);
    const float boundary = clamp(s / gains.phi, -1.0f, 1.0f);
    const float acceleration = gains.lambda * error_speed +
                               gains.k1 * sqrtf(fabsf(s)) * boundary + integral;
    const float raw = gains.inertia * acceleration;
    const float limited = clamp(raw, -limit, limit);
    const float step = slew * dt;
    const float applied = last_torque + clamp(limited - last_torque, -step, step);
    const bool integrate = rate_aware ? (raw - applied) * boundary <= 0.0f
                                      : fabsf(raw) < limit || raw * boundary < 0.0f;
    if (integrate)
        integral = clamp(integral + gains.k2 * boundary * dt, -2.0f, 2.0f);
    last_torque = applied;
    return applied;
}

float Class_SMC::Step(float &last_torque, float ref,
                      float ref_speed, float position,
                      float speed, float dt,
                      float limit, float slew)
{
    static const Struct_Gains gains = {
        DM_OUTPUT_INERTIA, DM_SMC_LAMBDA,
        DM_SMC_K1, DM_SMC_K2, DM_SMC_PHI
    };
    return Calculate(gains, last_torque,
        ref, ref_speed, position, speed, dt, limit, slew, false);
}

float Class_SMC::Step_Demo(float &last_torque, float ref, float ref_speed,
                          float position, float speed, float dt, float limit, float slew)
{
    static const Struct_Gains gains = {
        DM_DEMO_SMC_INERTIA, DM_DEMO_SMC_LAMBDA,
        DM_DEMO_SMC_K1, DM_DEMO_SMC_K2, DM_DEMO_SMC_PHI
    };
    return Calculate(gains, last_torque,
        ref, ref_speed, position, speed, dt, limit, slew, true);
}
