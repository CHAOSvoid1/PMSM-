/**
 * @file dm6248_config.h
 * @brief DM6248 控制参数集中配置。
 * @details 所有阈值、限幅与控制器增益集中于此便于整定；上位机只能调低，不能突破绝对上限。
 */

#ifndef DM6248_CONFIG_H
#define DM6248_CONFIG_H

/* 传统模式：开环脉冲、启动斜坡与常规位置跟踪的基础限制 */
#define DM_TORQUE_LIMIT_NM 1.0f                  ///< 常规力矩上限（N·m）
#define DM_TORQUE_SLEW_NM_S 1.0f                 ///< 常规力矩变化率上限（N·m/s）
#define DM_POSITION_AMPLITUDE_RAD 0.034906585f   ///< 开环脉冲位置幅度（rad，约 2°）
#define DM_SPEED_LIMIT_RAD_S 0.1f                ///< 常规速度上限（rad/s）
#define DM_RUN_DURATION_MS 5000U                 ///< 常规单次运行时长（ms）

/* 位置跟踪（TRACK）模式：小幅正弦轨迹的幅值、保护限值与时长 */
#define DM_TRACK_AMPLITUDE_RAD 0.174532925f      ///< 正弦轨迹幅值（rad，约 10°）
#define DM_TRACK_POSITION_LIMIT_RAD 0.436332313f ///< 位置保护上限（rad，约 25°）
#define DM_TRACK_SPEED_LIMIT_RAD_S 0.55f         ///< 速度保护上限（rad/s）
#define DM_TRACK_TORQUE_LIMIT_NM 2.0f            ///< 力矩上限（N·m）
#define DM_TRACK_DURATION_MS 15000U              ///< 运行时长（ms）
#define DM_TRACK_TORQUE_SLEW_NM_S 5.0f           ///< 力矩变化率上限（N·m/s）

/* PID 控制器增益：比例、积分、微分 */
#define DM_PID_KP 15.0f
#define DM_PID_KI 0.5f
#define DM_PID_KD 8.0f

/* 超螺旋滑模（STSMC）增益与等效惯量 */
#define DM_SMC_LAMBDA 4.0f       ///< 滑模面系数
#define DM_SMC_K1 12.0f          ///< 切换项增益
#define DM_SMC_K2 15.0f          ///< 积分项增益
#define DM_SMC_PHI 0.05f         ///< 边界层厚度
#define DM_OUTPUT_INERTIA 0.170761f  ///< 电机及负载等效惯量（kg·m²）

/* 台架参数的绝对上限，支持运行时配置。上位机可以在每次运行时把限值调低，
 * 但 command() 会把收到的所有请求统一钳制在这些绝对上限之内，
 * 防止误设参数导致转矩、速度或运行时间超出安全范围。 */
#define DM_ABS_MAX_TORQUE_NM 30.0f
#define DM_ABS_MAX_POSITION_RAD 6.283185307f
#define DM_ABS_MAX_SPEED_RAD_S 3.0f
#define DM_ABS_MAX_SLEW_NM_S 500.0f
#define DM_ABS_MAX_DURATION_MS 120000U

/* 经过验证的大角度演示工况参数点：用于展示滑模控制在多圈/大摆角场景下的跟踪性能。 */
#define DM_DEMO_TORQUE_LIMIT_NM 30.0f
#define DM_DEMO_SPEED_LIMIT_RAD_S 3.0f
#define DM_DEMO_POSITION_LIMIT_RAD 6.783185307f
#define DM_DEMO_SMC_INERTIA 0.28f        ///< 演示工况等效惯量
#define DM_DEMO_SMC_LAMBDA 6.0f          ///< 演示工况滑模面系数
#define DM_DEMO_SMC_K1 10.0f             ///< 演示工况切换项增益
#define DM_DEMO_SMC_K2 15.0f             ///< 演示工况积分项增益
#define DM_DEMO_SMC_PHI 0.45f            ///< 演示工况边界层厚度
#define DM_DEMO_SPEED_FILTER_S 0.005f    ///< 演示工况速度滤波时间常数（s）
#endif
