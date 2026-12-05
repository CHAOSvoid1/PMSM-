/**
 * @file dvc_motor_dm6248.h
 * @brief 达妙 DM6248 电机状态和控制接口。
 * @details 封装协议编解码、运行状态机、闭环控制、上位机命令解析与遥测上传。
 */

#ifndef DVC_MOTOR_DM6248_H
#define DVC_MOTOR_DM6248_H

#include "alg_pid.h"
#include "alg_smc.h"
#include "dm6248_config.h"
#include "drv_can.h"

/** @brief 对外发布的电机状态快照（保留调试符号名 dm6248_status）。 */
typedef struct {
    uint32_t can_ready, rx_count, tx_count, fault, last_rx_ms;  ///< CAN 就绪、收发计数、故障码、最近反馈时刻
    float position_rad, speed_rad_s, torque_nm, command_nm, reference_rad;  ///< 位置、速度、实测/指令力矩、目标位置
    uint32_t mos_temp, rotor_temp;  ///< MOS 管与转子温度
    uint32_t state, mode, stop_reason, uptime_ms, motor_timeout_ticks;  ///< 状态、模式、停机原因、运行时间、超时配置
} dm6248_status_t;

/**
 * @brief DM6248 电机驱动类：协议、状态机与控制的统一入口。
 */
class Class_DM6248
{
public:
    /** @brief 初始化 GPIO 与 CAN 外设，上电后调用一次。 */
    void Init();

    /**
     * @brief 主处理函数，每个控制周期调用。
     * @param now 当前毫秒时基（HAL_GetTick()）
     * @details 依次处理 CAN 反馈、串口命令、安全保护、轨迹生成与力矩输出。
     */
    void Process(uint32_t now);

    // 保留原有调试符号。
    static volatile dm6248_status_t dm6248_status asm("dm6248_status");

private:
    Class_PID pid;       ///< PID 控制器
    Class_SMC smc;       ///< 超螺旋滑模控制器
    float last_torque{}; ///< 上一拍力矩，供变化率限制使用
    float origin{};      ///< 本次运行的起始位置（轨迹零点）

    // 各类时间戳与事件计数器
    uint32_t last_tick{}, last_disable{}, last_log{}, host_ping{}, start_ms{}, arm_ms{};
    uint32_t enable_rx_count{}, last_timeout_setup{};
    uint32_t ramp_last_rx{}, ramp_motion_samples{}, decay_start_ms{};

    /* 当前这次运行实际生效的限制值。传统模式沿用既有固定值以保持历史行为，
     * 台架辨识模式则采用上位机下发的配置，并先钳制到 ABSMAX 绝对上限后才使用。 */
    float lim_torque{}, lim_position{}, lim_speed{}, lim_slew{};
    uint32_t lim_duration{};

    // 上位机配置由本板的单个电机任务共用，独立存放以使采样缓冲区留在 .bss。
    static float cfg_torque, cfg_slew, cfg_position, cfg_speed;
    static uint32_t cfg_duration;
    bool cfg_user{};
    float arg_a{}, arg_b{}, arg_c{};  ///< 上位机下发的三个模式参数
    float ref_speed_current{};        ///< 当前轨迹的前馈速度

    // 运行轨迹记录（供上位机绘制响应曲线）
    enum { TRACE_CAPACITY = 2048, TRACE_AFTER_MS = 70 };  ///< 采样容量、停机后继续采样的时长
    struct Struct_Trace_Sample
    {
        uint32_t ms;                                        ///< 采样时刻
        uint16_t position, velocity, torque, command, reference;  ///< 原始编码值
        uint8_t phase;                                      ///< 是否处于停机衰减阶段
    };
    Struct_Trace_Sample run_trace[TRACE_CAPACITY]{};
    unsigned trace_head{}, trace_count{}, trace_sent{};
    uint16_t trace_wire_code{};
    uint32_t trace_last_upload{}, trace_div{}, trace_frames{};
    bool trace_ready{};

    char rx_line[64]{}, tx_line[240]{};  ///< 串口接收行与发送行缓冲
    uint32_t rx_length{};
    bool track_hold{}, track_large{};    ///< 保持工况 / 大角度演示工况标志
    float demo_speed_filtered{};         ///< 演示工况滤波后的速度

    // 位置解卷绕状态
    float pos_unwrapped{}, pos_raw_last{};
    bool unwrap_ready{};
    uint32_t wrap_events{};

    // 默认正弦轨迹参数与常用数学常量
    static constexpr float amplitude = DM_TRACK_AMPLITUDE_RAD;
    static constexpr float frequency = 1.256637061f; /* 0.2 Hz */

    // 协议编解码

    // 报文封装与发送
    static void Pack_Torque(float torque_nm, float limit_nm, uint8_t b[8]);  ///< 力矩模式帧
    static void Pack_MIT(float position, float velocity, float kp, float kd, float torque, uint8_t b[8]);  ///< MIT 帧
    bool Send_Frame(bsp_canfd_message_t *msg);  ///< 发送并累计 tx_count
    bool Special(uint8_t code);                 ///< 发送特殊命令帧（使能/使能前清零等）
    bool Torque(float value);                   ///< 输出力矩并回读实际指令
    bool Velocity(float v, float kd);           ///< 通过 MIT 帧让驱动器内部闭环控速

    // 状态机与控制
    float Unwrap_Position(float raw);           ///< 单圈角度解卷绕
    void Stop(uint32_t reason);                 ///< 停机：清零控制器、记录原因、发送禁能帧
    static const char *Parse_Number(const char *s, float *out);  ///< 从命令串解析浮点数
    void Start_Run(uint32_t mode, uint32_t now); ///< 校验条件并启动一次运行
    void Command(uint32_t now);                  ///< 解析并执行上位机命令
    void Serial_Poll(uint32_t now);              ///< 串口收发与遥测上传
    void Close_Loop(float dt);                   ///< 位置闭环：选择滑模或 PID
    void Bench_Step(uint32_t elapsed_ms, float dt);  ///< 台架辨识模式的轨迹发生
};

#endif
