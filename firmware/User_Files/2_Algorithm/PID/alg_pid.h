/**
 * @file alg_pid.h
 * @brief 位置环 PID 控制器接口：将位置/速度误差转换为力矩指令。
 * @details 类仅保存积分状态；限幅来自配置，上一拍力矩由调用方管理。
 */

#ifndef ALG_PID_H
#define ALG_PID_H

/**
 * @brief 力矩 PID 控制器。
 */
class Class_PID
{
public:
    /** @brief 清零积分状态，重新使能时调用。 */
    void Reset() { integral = 0.0f; }

    /**
     * @brief 计算本拍力矩。
     * @param error 位置误差（rad）
     * @param error_speed 速度误差（rad/s）
     * @param dt 控制周期（s）
     * @param limit 力矩上限（N·m）
     * @param slew 力矩变化率上限（N·m/s）
     * @param[in,out] last_torque 上一拍力矩，调用后更新
     * @return 限幅后的力矩指令
     */
    float Step(float error, float error_speed, float dt, float limit,
               float slew, float &last_torque);

private:
    float integral = 0.0f;  ///< 积分累积项，内部限幅 ±0.5
};

#endif
