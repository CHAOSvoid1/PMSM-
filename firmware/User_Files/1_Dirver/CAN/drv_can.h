/**
 * @file drv_can.h
 * @brief 两路 FDCAN 驱动接口与接收队列定义。
 * @details 支持经典 CAN 1M 与 CAN FD 5M/8M 预设，提供配置、收发、中断回调与错误统计。
 */

#ifndef DRV_CAN_H
#define DRV_CAN_H

#include "mx_fdcan1.h"

/** @brief FDCAN 端口编号。 */
typedef enum
{
    BSP_CANFD_PORT_1 = 0U,  ///< 第一路 FDCAN（电机 CAN）
    BSP_CANFD_PORT_2        ///< 第二路 FDCAN
} bsp_canfd_port_t;

/** @brief 通信速率与帧格式预设。 */
typedef enum
{
    BSP_CANFD_PRESET_CLASSIC_1Mbps = 0U,  ///< 经典 CAN，标称 1Mbps
    BSP_CANFD_PRESET_FD_5Mbps,        ///< CAN FD，数据段 5Mbps
    BSP_CANFD_PRESET_FD_8Mbps             ///< CAN FD，数据段 8Mbps
} bsp_canfd_preset_t;

/** @brief 工作模式：正常或内部回环（自检用）。 */
typedef enum
{
    BSP_CANFD_MODE_NORMAL = 0U,       ///< 正常模式
    BSP_CANFD_MODE_INTERNAL_LOOPBACK  ///< 内部回环，用于自发自收测试
} bsp_canfd_mode_t;

/** @brief 一帧 CAN/CAN FD 消息的抽象表示。 */
typedef struct
{
    uint32_t identifier; /* 消息编号；本发送接口支持 0~0x7FF 的标准 ID。 */
    uint32_t length;     /* 数据字节数；可选 0~8，CAN FD 还可选 12/16/20/24/32/48/64。 */
    bool fd_frame;       ///< true 为 CAN FD 帧，false 为经典 CAN 帧
    bool bit_rate_switch;///< true 表示数据段切换速率（BRS）
    uint8_t data[64];    ///< 载荷，最多 64 字节
} bsp_canfd_message_t;

/** @brief 通信错误与接收丢包统计。 */
typedef struct
{
    uint32_t tx_error_count;   ///< 发送错误计数
    uint32_t rx_error_count;   ///< 接收错误计数
    uint32_t rx_dropped_count; ///< 软件队列满导致的丢包数
} bsp_canfd_error_counters_t;

/**
 * @brief FDCAN 驱动类：管理两路端口的配置、收发与中断接收队列。
 */
class Class_CAN
{
public:
    /* 先 configure 设置工作方式，再 start 开始通信；改设置前先 stop 停止。
     * configure 会清除尚未读取的接收消息，不能在接收过程中随意重新配置。
     */
    bool Configure(bsp_canfd_port_t port, bsp_canfd_preset_t preset, bsp_canfd_mode_t mode);

    /** @brief 启动指定端口，使其参与总线通信；须先 Configure 成功。 */
    bool Start(bsp_canfd_port_t port);

    /** @brief 停止指定端口，使其回到空闲状态。 */
    bool Stop(bsp_canfd_port_t port);

    /* 返回 true 只表示芯片已接受发送请求，不能据此判断另一端收到了消息。 */
    bool Transmit(bsp_canfd_port_t port, const bsp_canfd_message_t *message);

    /* 每次取出一条已收到的消息；没有消息或参数无效时返回 false，主循环可稍后再读。 */
    bool Receive(bsp_canfd_port_t port, bsp_canfd_message_t *message);

    /** @brief 返回接收队列中待读取的消息条数。 */
    uint32_t Rx_Pending(bsp_canfd_port_t port);

    /** @brief 读取芯片错误计数与软件丢包计数。 */
    bool Get_Error_Counters(bsp_canfd_port_t port, bsp_canfd_error_counters_t *counters);

    /** @brief HAL 接收中断回调入口：把硬件 FIFO 数据搬入软件队列。 */
    void Rx_FIFO0_Callback(hal_fdcan_handle_t *handle, uint32_t interrupts);

private:
    static constexpr uint32_t PORT_COUNT = 2U;        ///< 端口数量
    static constexpr uint32_t RX_QUEUE_CAPACITY = 8U; ///< 每路软件接收队列深度

    /** @brief 环形接收队列，写索引由中断更新、读索引由主循环更新。 */
    struct Struct_RX_Queue
    {
        bsp_canfd_message_t messages[RX_QUEUE_CAPACITY]; ///< 消息缓冲区
        volatile uint32_t write_index;                   ///< 写位置
        volatile uint32_t read_index;                    ///< 读位置
        volatile uint32_t dropped_count;                 ///< 队列满时的丢弃计数
    };

    bsp_canfd_preset_t configured_preset[PORT_COUNT]{}; ///< 各端口当前预设
    bool port_configured[PORT_COUNT]{};                 ///< 各端口是否已完成配置
    Struct_RX_Queue rx_queues[PORT_COUNT]{};            ///< 各端口接收队列

    /** @brief 根据端口取得 HAL 句柄，端口非法时返回 NULL。 */
    static hal_fdcan_handle_t *Get_Handle(bsp_canfd_port_t port);

    /** @brief 将字节长度转换为 DLC 编码，仅接受合法长度。 */
    static bool Length_To_DLC(uint32_t length, hal_fdcan_data_length_code_t *dlc);

    /** @brief 将 DLC 编码还原为实际字节数。 */
    static uint32_t DLC_To_Length(hal_fdcan_data_length_code_t dlc);

    /** @brief 从硬件 FIFO 读取一条消息并解析帧头字段。 */
    static bool Read_Hardware_FIFO(hal_fdcan_handle_t *handle, bsp_canfd_message_t *message);

    /** @brief 中断服务中把硬件 FIFO 消息全部搬运到软件队列。 */
    void Queue_From_ISR(bsp_canfd_port_t port, hal_fdcan_handle_t *handle);
};

/** @brief 全局 CAN 驱动实例，供各模块直接调用。 */
extern Class_CAN CAN;

#endif
