/**
 * @file dvc_motor_dm6248.h
 * @brief 达妙 DM6248 电机状态和控制接口。
 */

#ifndef DVC_MOTOR_DM6248_H
#define DVC_MOTOR_DM6248_H

#include "alg_pid.h"
#include "alg_smc.h"
#include "dm6248_config.h"
#include "drv_can.h"

typedef struct {
    uint32_t can_ready, rx_count, tx_count, fault, last_rx_ms;
    float position_rad, speed_rad_s, torque_nm, command_nm, reference_rad;
    uint32_t mos_temp, rotor_temp;
    uint32_t state, mode, stop_reason, uptime_ms, motor_timeout_ticks;
} dm6248_status_t;

class Class_DM6248
{
public:
    void Init();
    void Process(uint32_t now);

    // 保留原有调试符号。
    static volatile dm6248_status_t dm6248_status asm("dm6248_status");

private:
    Class_PID pid;
    Class_SMC smc;
    float last_torque{};
    float origin{};
    uint32_t last_tick{}, last_disable{}, last_log{}, host_ping{}, start_ms{}, arm_ms{};
    uint32_t enable_rx_count{}, last_timeout_setup{};
    uint32_t ramp_last_rx{}, ramp_motion_samples{}, decay_start_ms{};
    /* Limits for the run in progress. Legacy modes keep their historical values,
     * bench modes take the host configuration (clamped to the ABSMAX ceilings). */
    float lim_torque{}, lim_position{}, lim_speed{}, lim_slew{};
    uint32_t lim_duration{};
    // 上位机配置由本板的单个电机任务共用，独立存放以使采样缓冲区留在 .bss。
    static float cfg_torque, cfg_slew, cfg_position, cfg_speed;
    static uint32_t cfg_duration;
    bool cfg_user{};
    float arg_a{}, arg_b{}, arg_c{};
    float ref_speed_current{};
    enum { TRACE_CAPACITY = 2048, TRACE_AFTER_MS = 70 };
    struct Struct_Trace_Sample
    {
        uint32_t ms;
        uint16_t position, velocity, torque, command, reference;
        uint8_t phase;
    };
    Struct_Trace_Sample run_trace[TRACE_CAPACITY]{};
    unsigned trace_head{}, trace_count{}, trace_sent{};
    uint16_t trace_wire_code{};
    uint32_t trace_last_upload{}, trace_div{}, trace_frames{};
    bool trace_ready{};
    char rx_line[64]{}, tx_line[240]{};
    uint32_t rx_length{};
    bool track_hold{}, track_large{};
    float demo_speed_filtered{};
    float pos_unwrapped{}, pos_raw_last{};
    bool unwrap_ready{};
    uint32_t wrap_events{};
    static constexpr float amplitude = DM_TRACK_AMPLITUDE_RAD;
    static constexpr float frequency = 1.256637061f; /* 0.2 Hz */
    static constexpr float two_pi = 6.283185307f;
    static constexpr float pi = 3.14159265f;

    static float Clamp(float x, float lo, float hi);
    static float Decode(uint32_t x, float range, uint32_t bits);
    static uint16_t Encode16(float x, float range);
    static uint32_t Encode(float x, float range, uint32_t bits);
    static uint32_t Encode_Positive(float x, float maximum, uint32_t bits);
    static void Pack_Torque(float torque_nm, float limit_nm, uint8_t b[8]);
    static void Pack_MIT(float position, float velocity, float kp, float kd, float torque, uint8_t b[8]);
    bool Send_Frame(bsp_canfd_message_t *msg);
    bool Special(uint8_t code);
    bool Torque(float value);
    bool Velocity(float v, float kd);
    float Unwrap_Position(float raw);
    void Stop(uint32_t reason);
    static const char *Parse_Number(const char *s, float *out);
    void Start_Run(uint32_t mode, uint32_t now);
    void Command(uint32_t now);
    void Serial_Poll(uint32_t now);
    void Close_Loop(float dt);
    void Bench_Step(uint32_t elapsed_ms, float dt);
};

#endif
