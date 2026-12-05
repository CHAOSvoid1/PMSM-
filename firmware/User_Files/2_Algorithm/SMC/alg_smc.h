/**
 * @file alg_smc.h
 * @brief 超螺旋滑模（STSMC）力矩控制器接口。
 * @details 类仅管理积分状态；增益由内部结构体给出，上一拍力矩由调用方保存。
 */

#ifndef ALG_SMC_H
#define ALG_SMC_H

/**
 * @brief 超螺旋滑模力矩控制器，提供标准与演示两组入口。
 */
class Class_SMC
{
public:
    /** @brief 清零积分状态，重新使能时调用。 */
    void Reset() { integral = 0.0f; }

    /**
     * @brief 标准参数下的控制计算。
     * @param[in,out] last_torque 上一拍力矩，调用后更新
     * @param ref 目标位置（rad）
     * @param ref_speed 目标速度（rad/s）
     * @param position 实际位置（rad）
     * @param speed 实际速度（rad/s）
     * @param dt 控制周期（s）
     * @param limit 力矩上限（N·m）
     * @param slew 力矩变化率上限（N·m/s）
     * @return 本拍力矩指令
     */
    float Step(float &last_torque, float ref, float ref_speed, float position,
               float speed, float dt, float limit, float slew);

    /**
     * @brief 大角度演示参数下的控制计算（变化率感知积分判据）。
     * @param[in,out] last_torque 上一拍力矩，调用后更新
     * @param ref 目标位置（rad）
     * @param ref_speed 目标速度（rad/s）
     * @param position 实际位置（rad）
     * @param speed 实际速度（rad/s）
     * @param dt 控制周期（s）
     * @param limit 力矩上限（N·m）
     * @param slew 力矩变化率上限（N·m/s）
     * @return 本拍力矩指令
     */
    float Step_Demo(float &last_torque, float ref, float ref_speed, float position,
                    float speed, float dt, float limit, float slew);

private:
    /** @brief 控制器增益集合。 */
    struct Struct_Gains
    {
        float inertia, lambda, k1, k2, phi;  ///< 惯量、滑模面系数、切换/积分增益、边界层
    };

    float integral = 0.0f;  ///< 滑模积分项，内部限幅 ±2.0

    /** @brief 核心控制律计算，供 Step / Step_Demo 共用。 */
    float Calculate(const Struct_Gains &gains, float &last_torque, float ref, float ref_speed,
                    float position, float speed, float dt, float limit, float slew, bool rate_aware);
};

#endif
