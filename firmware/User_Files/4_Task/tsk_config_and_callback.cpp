/**
 * @file tsk_config_and_callback.cpp
 * @brief 应用任务入口：电机初始化与主循环周期处理。
 * @details 由 CubeMX 生成的 main.c 调用，把 C 入口桥接到 C++ 电机对象。
 */

#include "tsk_config_and_callback.h"

#include "dvc_motor_dm6248.h"
#include "stm32_hal.h"

namespace
{
// 全局唯一的电机对象，封装 CAN 收发、闭环控制与上位机命令解析
Class_DM6248 Motor;
}

/** @brief 系统启动后调用一次：配置控制引脚并初始化 CAN 通信。 */
void app_init(void)
{
    Motor.Init();
}

/**
 * @brief 主循环周期调用：读取反馈、推进状态机、输出力矩并上报数据。
 * @note 以 HAL_GetTick() 的毫秒时基作为所有定时判断的基准。
 */
void app_loop(void)
{
    Motor.Process(HAL_GetTick());
}
