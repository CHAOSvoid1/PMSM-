/**
 * @file drv_can.h
 * @brief 两路 FDCAN 驱动和接收队列。
 */

#ifndef DRV_CAN_H
#define DRV_CAN_H

#include "mx_fdcan1.h"

typedef enum
{
    BSP_CANFD_PORT_1 = 0U,
    BSP_CANFD_PORT_2
} bsp_canfd_port_t;

typedef enum
{
    BSP_CANFD_PRESET_CLASSIC_1M = 0U,
    BSP_CANFD_PRESET_FD_5M,
    BSP_CANFD_PRESET_FD_8M
} bsp_canfd_preset_t;

typedef enum
{
    BSP_CANFD_MODE_NORMAL = 0U,
    BSP_CANFD_MODE_INTERNAL_LOOPBACK
} bsp_canfd_mode_t;

typedef struct
{
    uint32_t identifier; /* 消息编号；本发送接口支持 0~0x7FF 的标准 ID。 */
    uint32_t length;     /* 数据字节数；可选 0~8，CAN FD 还可选 12/16/20/24/32/48/64。 */
    bool fd_frame;
    bool bit_rate_switch;
    uint8_t data[64];
} bsp_canfd_message_t;

typedef struct
{
    uint32_t tx_error_count;
    uint32_t rx_error_count;
    uint32_t rx_dropped_count;
} bsp_canfd_error_counters_t;

class Class_CAN
{
public:
    /* 先 configure 设置工作方式，再 start 开始通信；改设置前先 stop 停止。
     * configure 会清除尚未读取的接收消息，不能在接收过程中随意重新配置。
     */
    bool Configure(bsp_canfd_port_t port, bsp_canfd_preset_t preset, bsp_canfd_mode_t mode);
    bool Start(bsp_canfd_port_t port);
    bool Stop(bsp_canfd_port_t port);
    /* 返回 true 只表示芯片已接受发送请求，不能据此判断另一端收到了消息。 */
    bool Transmit(bsp_canfd_port_t port, const bsp_canfd_message_t *message);
    /* 每次取出一条已收到的消息；没有消息或参数无效时返回 false，主循环可稍后再读。 */
    bool Receive(bsp_canfd_port_t port, bsp_canfd_message_t *message);
    uint32_t Rx_Pending(bsp_canfd_port_t port);
    bool Get_Error_Counters(bsp_canfd_port_t port, bsp_canfd_error_counters_t *counters);
    void Rx_FIFO0_Callback(hal_fdcan_handle_t *handle, uint32_t interrupts);

private:
    static constexpr uint32_t PORT_COUNT = 2U;
    static constexpr uint32_t RX_QUEUE_CAPACITY = 8U;

    struct Struct_RX_Queue
    {
        bsp_canfd_message_t messages[RX_QUEUE_CAPACITY];
        volatile uint32_t write_index;
        volatile uint32_t read_index;
        volatile uint32_t dropped_count;
    };

    bsp_canfd_preset_t configured_preset[PORT_COUNT]{};
    bool port_configured[PORT_COUNT]{};
    Struct_RX_Queue rx_queues[PORT_COUNT]{};

    static hal_fdcan_handle_t *Get_Handle(bsp_canfd_port_t port);
    static bool Length_To_DLC(uint32_t length, hal_fdcan_data_length_code_t *dlc);
    static uint32_t DLC_To_Length(hal_fdcan_data_length_code_t dlc);
    static bool Read_Hardware_FIFO(hal_fdcan_handle_t *handle, bsp_canfd_message_t *message);
    void Queue_From_ISR(bsp_canfd_port_t port, hal_fdcan_handle_t *handle);
};

extern Class_CAN CAN;

#endif
