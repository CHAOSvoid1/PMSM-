/**
 * @file alg_pid.cpp
 * @brief 力矩 PID 控制律：积分限幅、抗积分饱和与输出变化率限制。
 * @details 接收位置/速度误差，输出限幅后的力矩，避免指令突变造成冲击。
 */

#include "alg_pid.h"

#include "alg_math.h"
#include "dm6248_config.h"
#include <math.h>

/**
 * @brief 计算一个控制周期的力矩输出。
 * @param error 位置误差（rad）
 * @param error_speed 速度误差（rad/s）
 * @param dt 控制周期（s）
 * @param limit 力矩幅值上限（N·m）
 * @param slew 力矩变化率上限（N·m/s）
 * @param[in,out] last_torque 上一拍力矩，调用后更新为本拍输出
 * @return 本拍力矩指令
 * @note 原始力矩幅值低于上限或原始力矩与误差异号时积分。积分状态限定在 ±0.5 rad·s。
 */
float Class_PID::Step(float error, float error_speed, float dt, float limit,
                      float slew, float &last_torque)
{
    const float raw = DM_PID_KP * error + DM_PID_KI * integral + DM_PID_KD * error_speed;
    // 幅值未触限或积分方向有助于减小原始力矩时放行
    if (fabsf(raw) < limit || raw * error < 0.0f)
        integral = alg_math::Clamp(integral + error * dt, -0.5f, 0.5f);
    const float target = alg_math::Clamp(raw, -limit, limit);  // 力矩幅值限幅
    // 每拍最多变化 slew*dt，抑制力矩突变
    const float value = last_torque + alg_math::Clamp(target - last_torque, -slew * dt, slew * dt);
    last_torque = value;
    return value;
}
