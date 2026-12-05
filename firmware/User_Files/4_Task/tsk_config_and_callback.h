/**
 * @file tsk_config_and_callback.h
 * @brief 应用任务接口：供 C 入口（main.c）调用的函数声明。
 * @details extern "C" 防止 C++ 名字改编导致链接失败。
 */

#ifndef TSK_CONFIG_AND_CALLBACK_H
#define TSK_CONFIG_AND_CALLBACK_H
#ifdef __cplusplus
extern "C" {
#endif

/** @brief 初始化电机驱动与 CAN 外设，上电后调用一次。 */
void app_init(void);

/** @brief 推进电机控制任务，需在 main 主循环中周期性调用。 */
void app_loop(void);

#ifdef __cplusplus
}
#endif
#endif
