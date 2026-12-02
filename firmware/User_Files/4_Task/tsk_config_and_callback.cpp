/**
 * @file tsk_config_and_callback.cpp
 * @brief 初始化电机并推进应用任务。
 */

#include "tsk_config_and_callback.h"

#include "dvc_motor_dm6248.h"
#include "stm32_hal.h"

namespace
{
Class_DM6248 Motor;
}

void app_init(void)
{
    Motor.Init();
}

void app_loop(void)
{
    Motor.Process(HAL_GetTick());
}
