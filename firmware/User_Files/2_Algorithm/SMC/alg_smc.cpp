/**
 * @file alg_smc.cpp
 * @brief 超螺旋滑模（STSMC）控制律实现。
 * @details 提供标准参数与演示（大角度）参数两组入口，含抗积分饱和与变化率限制。
 */

#include "alg_smc.h"

#include "alg_math.h"
#include "dm6248_config.h"
#include <math.h>

/**
 * @brief 超螺旋滑模核心计算，供 Step / Step_Demo 共用。
 * @param gains 控制器增益集合
 * @param[in,out] last_torque 上一拍力矩，调用后更新
 * @param ref 目标位置（rad）
 * @param ref_speed 目标速度（rad/s）
 * @param position 实际位置（rad）
 * @param speed 实际速度（rad/s）
 * @param dt 控制周期（s）
 * @param limit 力矩上限（N·m）
 * @param slew 力矩变化率上限（N·m/s）
 * @param rate_aware 积分条件：true 比较原始力矩与幅值和变化率限制后的力矩，false 使用幅值判据
 * @return 本拍力矩指令
 * @note 输入非有限或 dt 异常（<0.5ms / >5ms）时返回 0，防止异常数据进入积分器。
 */
float Class_SMC::Calculate(const Struct_Gains &gains, float &last_torque,
                      float ref, float ref_speed, float position, float speed,
                      float dt, float limit, float slew, bool rate_aware)
{
    // 输入非有限或周期异常时直接输出 0
    if (!isfinite(ref) || !isfinite(ref_speed) ||
        !isfinite(position) || !isfinite(speed) || dt < 0.0005f || dt > 0.005f)
        return 0.0f;
    const float error_speed = ref_speed - speed;
    const float s = error_speed + gains.lambda * (ref - position);  // 滑模面
    const float boundary = alg_math::Clamp(s / gains.phi, -1.0f, 1.0f);       // 边界层归一化
    const float acceleration = gains.lambda * error_speed +
                               gains.k1 * sqrtf(fabsf(s)) * boundary + integral;
    const float raw = gains.inertia * acceleration;                  // 名义力矩
    const float limited = alg_math::Clamp(raw, -limit, limit);
    const float step = slew * dt;
    const float applied = last_torque + alg_math::Clamp(limited - last_torque, -step, step);
    // 演示模式在继续积分会扩大力矩差时冻结状态，常规模式检查幅值及卸载方向
    const bool integrate = rate_aware ? (raw - applied) * boundary <= 0.0f
                                      : fabsf(raw) < limit || raw * boundary < 0.0f;
    if (integrate)
        integral = alg_math::Clamp(integral + gains.k2 * boundary * dt, -2.0f, 2.0f);
    last_torque = applied;
    return applied;
}

/**
 * @brief 标准参数下的滑模控制。
 * @note 使用 dm6248_config.h 的常规整定参数，积分条件采用幅值判据。
 */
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

/**
 * @brief 大角度演示工况下的滑模控制。
 * @note 使用演示参数，积分条件使用幅值和变化率限制后的力矩，需配合速度滤波使用。
 */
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
