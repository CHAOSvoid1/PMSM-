/**
 * @file dvc_motor_dm6248.cpp
 * @brief DM6248 协议、运行状态机和上位机通信。
 */

#include "dvc_motor_dm6248.h"

#include "drv_usart.h"
#include "alg_math.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* 运行状态：0 未使能（安全状态，不输出力矩），1 使能中（已发出使能指令，等待驱动器回报），
 * 2 运行中（按所选模式输出开环或闭环指令）。
 * 传统模式：1 PID 位置环，2 超螺旋滑模（STSMC）位置环，3~6 开环力矩脉冲，
 * 7~8 启动斜坡力矩，9~10 近零力矩自由衰减。
 * 台架辨识模式：11 力矩阶跃，12 静摩擦突破斜坡，13 三角波力矩，
 * 14 正弦力矩，15 驱动器内部速度保持，16 位置正弦跟踪，17 位置阶跃，
 * 18 半余弦位置移动，19 分档速度扫描，20 位置斜坡后力矩保持。
 * 停机原因：0 正常完成或收到 STOP 指令，1 反馈数据过期，2 运动范围（位置/速度）越界，
 * 3 驱动器故障或温度过高，4 上位机心跳丢失，5 CAN 发送失败，
 * 6 控制周期异常，7 START 前未收到有效的未使能状态反馈，8 检测到转子意外转动。
 */
volatile dm6248_status_t Class_DM6248::dm6248_status;
float Class_DM6248::cfg_torque = DM_TORQUE_LIMIT_NM;
float Class_DM6248::cfg_slew = DM_TORQUE_SLEW_NM_S;
float Class_DM6248::cfg_position = DM_TRACK_POSITION_LIMIT_RAD;
float Class_DM6248::cfg_speed = DM_TRACK_SPEED_LIMIT_RAD_S;
uint32_t Class_DM6248::cfg_duration = DM_RUN_DURATION_MS;

/** @brief 封装力矩控制帧：p=0、v=0、Kp=0、Kd=0，仅下发限幅后的力矩。 */
void Class_DM6248::Pack_Torque(float torque_nm, float limit_nm, uint8_t b[8])
{
    const uint32_t p = alg_math::Encode(0.0f, 12.566f, 16U);
    const uint32_t v = alg_math::Encode(0.0f, 20.0f, 12U);
    /* 调试初期刻意采用保守的力矩限幅，与驱动器的 TMAX 设置相互独立，
     * 避免在参数尚未整定前输出过大力矩。 */
    const uint32_t t = alg_math::Encode(isfinite(torque_nm) ? alg_math::Clamp(torque_nm, -limit_nm, limit_nm) : 0.0f, 120.0f, 12U);
    b[0] = (uint8_t)(p >> 8);
    b[1] = (uint8_t)p;
    b[2] = (uint8_t)(v >> 4);
    b[3] = (uint8_t)((v & 15U) << 4); /* Kp=0：位置环比例增益置零，仅依靠力矩指令控制 */
    b[4] = 0U;
    b[5] = 0U;                       /* Kd=0：速度误差增益置零，避免额外阻尼 */
    b[6] = (uint8_t)(t >> 8);
    b[7] = (uint8_t)t;
}

/**
 * @brief 封装完整 MIT 帧：p_des(16) v_des(12) Kp(12) Kd(12) t_ff(12)。
 * @details 帧布局遵循 V1.4 手册，与 Pack_Torque 编码一致；Kp∈[0,500]、Kd∈[0,5]
 *          是驱动器内部增益，与上位控制器参数无关。
 */
void Class_DM6248::Pack_MIT(float position, float velocity, float kp, float kd,
                     float torque, uint8_t b[8])
{
    const uint32_t p = alg_math::Encode(position, 12.566f, 16U);
    const uint32_t v = alg_math::Encode(velocity, 20.0f, 12U);
    const uint32_t kg = alg_math::Encode_Positive(kp, 500.0f, 12U);
    const uint32_t dg = alg_math::Encode_Positive(kd, 5.0f, 12U);
    const uint32_t t = alg_math::Encode(isfinite(torque) ? torque : 0.0f, 120.0f, 12U);
    b[0] = (uint8_t)(p >> 8);
    b[1] = (uint8_t)p;
    b[2] = (uint8_t)(v >> 4);
    b[3] = (uint8_t)(((v & 15U) << 4) | (kg >> 8));
    b[4] = (uint8_t)kg;
    b[5] = (uint8_t)(dg >> 4);
    b[6] = (uint8_t)(((dg & 15U) << 4) | (t >> 8));
    b[7] = (uint8_t)t;
}

/** @brief 发送一帧到电机 CAN，并累计发送计数；返回是否发送成功。 */
bool Class_DM6248::Send_Frame(bsp_canfd_message_t *msg)
{
    if (!CAN.Transmit(BSP_CANFD_PORT_1, msg)) return false;
    dm6248_status.tx_count++;
    return true;
}

/** @brief 发送特殊命令帧：前 7 字节 0xFF，最后一字节为命令码（如 0xFC/0xFD）。 */
bool Class_DM6248::Special(uint8_t code)
{
    bsp_canfd_message_t msg{};
    msg.identifier = 1U; msg.length = 8U;
    memset(msg.data, 0xff, 8U); msg.data[7] = code;
    return Send_Frame(&msg);
}

/** @brief 输出力矩指令，并把发送码值在本地解码为 command_nm 供遥测使用。 */
bool Class_DM6248::Torque(float value)
{
    bsp_canfd_message_t msg{};
    msg.identifier = 1U; msg.length = 8U;
    Pack_Torque(value, lim_torque, msg.data);
    if (!Send_Frame(&msg)) return false;
    const uint32_t code = ((uint32_t)(msg.data[6] & 15U) << 8) | msg.data[7];
    trace_wire_code = (uint16_t)code;
    dm6248_status.command_nm = alg_math::Decode(code, 120.0f, 12U);
    return true;
}
/**
 * @brief 让驱动器内部闭环控速：发送 Kp=0 的 MIT 帧，仅用 v_des 与 Kd。
 * @param v 期望速度（rad/s），限幅到 ±ABS_MAX_SPEED
 * @param kd 驱动器速度环微分增益，限幅到 [0,5]
 */
bool Class_DM6248::Velocity(float v, float kd)
{
    bsp_canfd_message_t msg{};
    msg.identifier = 1U; msg.length = 8U;
    Pack_MIT(0.0f, alg_math::Clamp(v, -DM_ABS_MAX_SPEED_RAD_S, DM_ABS_MAX_SPEED_RAD_S),
                    0.0f, alg_math::Clamp(kd, 0.0f, 5.0f), 0.0f, msg.data);
    trace_wire_code = 2048U;
    dm6248_status.command_nm = 0.0f;
    return Send_Frame(&msg);
}
/**
 * @brief 按相邻反馈的角度增量展开位置，累计跨圈运动。
 * @param raw 驱动器原始角度（rad）
 * @return 连续展开后的角度（rad）
 * @note 按 2π 将跨界增量折回。展开依赖相邻采样之间实际转动小于半圈，位置保护仍使用展开角度。
 */
float Class_DM6248::Unwrap_Position(float raw)
{
    if (!unwrap_ready) {
        pos_unwrapped = raw; pos_raw_last = raw; unwrap_ready = true;
        return raw;
    }
    float d = raw - pos_raw_last;
    if (d > alg_math::pi || d < -alg_math::pi) {
        d = alg_math::Wrap_Angle_Delta(d);
        wrap_events++;
    }
    pos_unwrapped += d; pos_raw_last = raw;
    return pos_unwrapped;
}
/** @brief 停机：记录原因、清零控制器与力矩、标记轨迹可上传并发送禁能帧。 */
void Class_DM6248::Stop(uint32_t reason)
{
    dm6248_status.state = 0U;
    dm6248_status.stop_reason = reason;
    if (reason != 8U) dm6248_status.command_nm = 0.0f;
    smc.Reset();
    pid.Reset();
    last_torque = 0.0f;
    if (trace_count) { trace_ready = true; trace_sent = 0U; }
    Special(0xfd);
}
/**
 * @brief 从命令串中解析一个浮点数，跳过前导空格和逗号。
 * @param s 待解析字符串
 * @param[out] out 解析结果
 * @return 指向数字之后的字符；无有效数字时返回 0
 */
const char *Class_DM6248::Parse_Number(const char *s, float *out)
{
    while (*s == ' ' || *s == ',') ++s;
    float sign = 1.0f, value = 0.0f;
    bool any = false;
    if (*s == '-') { sign = -1.0f; ++s; } else if (*s == '+') ++s;
    while (*s >= '0' && *s <= '9') { value = value * 10.0f + (float)(*s - '0'); ++s; any = true; }
    if (*s == '.') {
        float scale = 0.1f; ++s;
        while (*s >= '0' && *s <= '9') { value += (float)(*s - '0') * scale; scale *= 0.1f; ++s; any = true; }
    }
    if (!any) return 0;
    *out = sign * value;
    return s;
}
/**
 * @brief 校验前置条件并启动一次运行。
 * @param mode 运行模式编号（见文件头模式表）
 * @param now 当前毫秒时基
 * @details 根据模式选择限制值与轨迹采样分频，记录起点并复位控制器，最后发送使能帧。
 */
void Class_DM6248::Start_Run(uint32_t mode, uint32_t now)
{
    if (dm6248_status.state) return;
    decay_start_ms = 0U;
    trace_head = trace_count = trace_sent = 0U;
    trace_frames = 0U;
    trace_wire_code = 2048U;
    trace_ready = false;
    trace_div = 1U;
    if (mode == 11U) trace_div = 2U;
    else if (mode == 12U) trace_div = 10U;
    else if (mode == 13U || mode == 14U) trace_div = 5U;
    else if (mode == 15U || mode == 19U) trace_div = 50U;
    else if (mode == 20U) trace_div = 10U;
    else if (mode >= 16U) trace_div = 15U;
    ramp_last_rx = dm6248_status.rx_count;
    ramp_motion_samples = 0U;
    if (!dm6248_status.rx_count || now - dm6248_status.last_rx_ms > 100U ||
        dm6248_status.fault != 0U || dm6248_status.motor_timeout_ticks != 1000U ||
        dm6248_status.mos_temp >= 60U || dm6248_status.rotor_temp >= 60U) {
        dm6248_status.stop_reason = 7U; return;
    }
    if (mode >= 11U) {
        lim_position = cfg_position; lim_speed = cfg_speed;
        lim_torque = cfg_torque; lim_slew = cfg_slew; lim_duration = cfg_duration;
        if (mode == 11U) lim_duration = (uint32_t)alg_math::Clamp(arg_b + 2500.0f, 500.0f, (float)DM_ABS_MAX_DURATION_MS);
        if (mode == 15U && arg_c > 0.0f)
            lim_duration = (uint32_t)alg_math::Clamp(arg_c, 200.0f, (float)DM_ABS_MAX_DURATION_MS);
        if (mode == 19U) lim_duration = 9U * 2000U + 1000U;
        if (mode == 20U) lim_duration = (uint32_t)alg_math::Clamp(arg_b + 8000.0f, 5000.0f, 30000.0f);
    } else if (mode >= 3U) {
        lim_position = DM_POSITION_AMPLITUDE_RAD; lim_speed = DM_SPEED_LIMIT_RAD_S;
        lim_torque = DM_TORQUE_LIMIT_NM; lim_slew = DM_TORQUE_SLEW_NM_S;
        lim_duration = DM_RUN_DURATION_MS;
    } else {
        lim_position = track_large ? DM_DEMO_POSITION_LIMIT_RAD : DM_TRACK_POSITION_LIMIT_RAD;
        lim_speed = track_large ? DM_DEMO_SPEED_LIMIT_RAD_S : DM_TRACK_SPEED_LIMIT_RAD_S;
        lim_torque = track_large ? DM_DEMO_TORQUE_LIMIT_NM : DM_TRACK_TORQUE_LIMIT_NM; lim_slew = DM_TRACK_TORQUE_SLEW_NM_S;
        lim_duration = track_hold ? 26000U : DM_TRACK_DURATION_MS;
    }
    dm6248_status.mode = mode;
    dm6248_status.reference_rad = dm6248_status.position_rad;
    origin = dm6248_status.position_rad;
    smc.Reset();
    pid.Reset();
    last_torque = 0.0f;
    host_ping = now; arm_ms = now;
    enable_rx_count = dm6248_status.rx_count;
    dm6248_status.stop_reason = 0U;
    if (Special(0xfc)) dm6248_status.state = 1U;
    else Stop(5U);
}
/**
 * @brief 解析并执行一行上位机命令。
 * @param now 当前毫秒时基，用于更新时间戳
 * @details 支持 STOP/PING/STATUS、C 配置参数、M 带参模式及传统文本模式名。
 */
void Class_DM6248::Command(uint32_t now)
{
    if (!strcmp(rx_line, "STOP")) { Stop(0U); return; }
    if (!strcmp(rx_line, "PING") || !strcmp(rx_line, "STATUS")) { host_ping = now; return; }
    if ((rx_line[0] == 'C' || rx_line[0] == 'c') && (rx_line[1] == ',' || rx_line[1] == ' ')) {
        float a = 0.0f, b = 0.0f, c = 0.0f, d = 0.0f, e = 0.0f;
        const char *s = Parse_Number(rx_line + 1, &a);
        if (s) s = Parse_Number(s, &b);
        if (s) s = Parse_Number(s, &c);
        if (s) s = Parse_Number(s, &d);
        if (s) s = Parse_Number(s, &e);
        if (a > 0.0f) cfg_torque = alg_math::Clamp(a, 0.05f, DM_ABS_MAX_TORQUE_NM);
        if (b > 0.0f) cfg_position = alg_math::Clamp(b, 0.05f, DM_ABS_MAX_POSITION_RAD);
        if (c > 0.0f) cfg_speed = alg_math::Clamp(c, 0.02f, DM_ABS_MAX_SPEED_RAD_S);
        if (d > 0.0f) cfg_duration = (uint32_t)alg_math::Clamp(d, 200.0f, (float)DM_ABS_MAX_DURATION_MS);
        if (e > 0.0f) cfg_slew = alg_math::Clamp(e, 0.5f, DM_ABS_MAX_SLEW_NM_S);
        cfg_user = true;
        return;
    }
    if ((rx_line[0] == 'M' || rx_line[0] == 'm') && (rx_line[1] == ',' || rx_line[1] == ' ')) {
        float m = 0.0f;
        const char *s = Parse_Number(rx_line + 1, &m);
        const uint32_t mode = s ? (uint32_t)(m + 0.5f) : 0U;
        arg_a = arg_b = arg_c = 0.0f;
        if (s) s = Parse_Number(s, &arg_a);
        if (s) s = Parse_Number(s, &arg_b);
        if (s) s = Parse_Number(s, &arg_c);
        if (mode >= 11U && mode <= 20U) Start_Run(mode, now);
        return;
    }
    uint32_t mode = !strcmp(rx_line, "FINAL_PID") ? 1U : !strcmp(rx_line, "FINAL_SMC") ? 2U : 0U;
    if (!strcmp(rx_line, "IDP")) mode = 3U;
    if (!strcmp(rx_line, "IDN")) mode = 4U;
    if (!strcmp(rx_line, "IDP9")) mode = 5U;
    if (!strcmp(rx_line, "IDN9")) mode = 6U;
    if (!strcmp(rx_line, "RAMP_P")) mode = 7U;
    if (!strcmp(rx_line, "RAMP_N")) mode = 8U;
    if (!strcmp(rx_line, "COAST_P")) mode = 9U;
    if (!strcmp(rx_line, "COAST_N")) mode = 10U;
    const bool legacy_hold = !strcmp(rx_line, "TRACK_HOLD");
    const bool pid_hold = !strcmp(rx_line, "FINAL_PID_HOLD");
    const bool smc_hold = !strcmp(rx_line, "FINAL_SMC_HOLD");
    const bool hold_requested = legacy_hold || pid_hold || smc_hold;
    if (legacy_hold || pid_hold) mode = 1U;
    if (smc_hold) mode = 2U;
    const bool large_pid = !strcmp(rx_line, "DEMO_V2_PID");
    const bool large_smc = !strcmp(rx_line, "DEMO_V2_SMC");
    if (large_pid) mode = 1U;
    if (large_smc) mode = 2U;
    if (!mode || dm6248_status.state) return;
    track_large = large_pid || large_smc;
    track_hold = hold_requested;
    arg_a = arg_b = arg_c = 0.0f;
    Start_Run(mode, now);
}
/**
 * @brief 串口轮询：接收命令、优先上传轨迹采样，其次上传周期状态。
 * @param now 当前毫秒时基，用于控制上传节奏
 */
void Class_DM6248::Serial_Poll(uint32_t now)
{
    uint8_t ch;
    const Class_USART uart(mx_usart1_uart_gethandle());
    for (uint32_t n = 0U; n < 32U; ++n) {
        if (!uart.Receive_Byte(ch)) break;
        if (ch == '\n' || ch == '\r') {
            rx_line[rx_length] = 0; Command(now); rx_length = 0U;
        } else if (rx_length < sizeof(rx_line) - 1U) {
            rx_line[rx_length++] = (char)ch;
        } else rx_length = 0U;
    }
    if (!uart.Tx_Idle()) return;
    if (trace_ready && now - last_log < 20U && now - trace_last_upload >= 8U) {
        int size;
        if (trace_sent < trace_count) {
            const unsigned first = (trace_head + TRACE_CAPACITY - trace_count) % TRACE_CAPACITY;
            const Struct_Trace_Sample *sample = &run_trace[(first + trace_sent) % TRACE_CAPACITY];
            size = snprintf(tx_line, sizeof(tx_line), "H,%lu,%u,%u,%u,%u,%u,%u\r\n",
                (unsigned long)sample->ms, (unsigned)sample->position, (unsigned)sample->velocity,
                (unsigned)sample->torque, (unsigned)sample->command,
                (unsigned)sample->reference, (unsigned)sample->phase);
        } else {
            size = snprintf(tx_line, sizeof(tx_line), "HEND,%u,%lu\r\n",
                trace_count, (unsigned long)decay_start_ms);
        }
        if (size > 0 && (uint32_t)size < sizeof(tx_line) &&
            uart.Transmit_DMA(tx_line, (uint32_t)size)) {
            trace_last_upload = now;
            if (trace_sent == trace_count) trace_ready = false;
            else trace_sent++;
        }
        return;
    }
    const uint32_t log_period_ms = dm6248_status.state == 2U &&
                                   dm6248_status.mode <= 2U ? 10U : 20U;
    if (now - last_log < log_period_ms) return;
    last_log = now;
    int size = snprintf(tx_line, sizeof(tx_line),
        "D,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%lu,%lu,%lu,%lu,%lu\r\n",
        (unsigned long)now, (unsigned long)dm6248_status.state,
        (unsigned long)dm6248_status.mode, (unsigned long)dm6248_status.stop_reason,
        (unsigned long)dm6248_status.rx_count,
        (long)(dm6248_status.position_rad * 1000000.0f),
        (long)(dm6248_status.reference_rad * 1000000.0f),
        (long)(dm6248_status.speed_rad_s * 1000000.0f),
        (long)(dm6248_status.command_nm * 1000000.0f),
        (long)(dm6248_status.torque_nm * 1000000.0f),
        (unsigned long)dm6248_status.fault, (unsigned long)dm6248_status.mos_temp,
        (unsigned long)dm6248_status.rotor_temp, (unsigned long)dm6248_status.motor_timeout_ticks,
        (unsigned long)wrap_events);
    if (size > 0 && (uint32_t)size < sizeof(tx_line))
        (void)uart.Transmit_DMA(tx_line, (uint32_t)size);
}
/**
 * @brief 共用位置闭环：模式 2 走超螺旋滑模，其余走 PID 基准控制。
 * @param dt 控制周期（s）
 * @details 两种算法共用位置误差、速度前馈与力矩限幅状态；发送失败则停机。
 */
void Class_DM6248::Close_Loop(float dt)
{
    float value;
    if (dm6248_status.mode == 2U) {
        float speed = dm6248_status.speed_rad_s;
        if (track_large) {
            const float alpha = dt / (DM_DEMO_SPEED_FILTER_S + dt);
            demo_speed_filtered += alpha * (speed - demo_speed_filtered);
            value = smc.Step_Demo(last_torque, dm6248_status.reference_rad, ref_speed_current,
                dm6248_status.position_rad, demo_speed_filtered, dt, lim_torque, lim_slew);
        } else {
            value = smc.Step(last_torque, dm6248_status.reference_rad, ref_speed_current,
                dm6248_status.position_rad, speed, dt, lim_torque, lim_slew);
        }
    } else {
        const float error = dm6248_status.reference_rad - dm6248_status.position_rad;
        value = pid.Step(error, ref_speed_current - dm6248_status.speed_rad_s,
                         dt, lim_torque, lim_slew, last_torque);
    }
    if (!Torque(value)) Stop(5U);
}
/**
 * @brief 台架辨识轨迹发生：力矩类模式直接输出，位置类模式设参考后走闭环。
 * @param elapsed_ms 自运行开始经过的毫秒数
 * @param dt 控制周期（s）
 */
void Class_DM6248::Bench_Step(uint32_t elapsed_ms, float dt)
{
    const float t = elapsed_ms * 0.001f;
    switch (dm6248_status.mode) {
    case 11U: {  // 力矩阶跃：输出 arg_a N·m 持续 arg_b ms
        const float target = (t * 1000.0f < arg_b) ? arg_a : 0.0f;
        last_torque += alg_math::Clamp(target - last_torque, -lim_slew * dt, lim_slew * dt);
        if (!Torque(last_torque)) Stop(5U);
        return;
    }
    case 12U: {  // 静摩擦突破斜坡：arg_a 斜率、arg_b 力矩上限、arg_c 方向
        /* 缓慢增大力矩以测量静摩擦突破点；连续三帧反馈的位移达到三个位置码格才停机。 */
        if (ramp_last_rx != dm6248_status.rx_count) {
            ramp_last_rx = dm6248_status.rx_count;
            if (fabsf(dm6248_status.position_rad - origin) >= 3.0f * 25.132f / 65535.0f)
                ramp_motion_samples++;
            else
                ramp_motion_samples = 0U;
            if (ramp_motion_samples >= 3U) { Stop(8U); return; }
        }
        const float dir = (arg_c < 0.0f) ? -1.0f : 1.0f;
        if (!Torque(dir * fminf(arg_a * t, arg_b))) Stop(5U);
        return;
    }
    case 13U: {  // 三角波力矩：幅值 arg_a（N·m），频率 arg_b（Hz）
        const float period = 1.0f / fmaxf(arg_b, 1.0e-3f);
        const float triangle = alg_math::Unit_Triangle(t / period);
        if (!Torque(arg_a * triangle)) Stop(5U);
        return;
    }
    case 14U: {  // 正弦力矩：幅值 arg_a（N·m），频率 arg_b（Hz）
        if (!Torque(arg_a * sinf(alg_math::two_pi * fmaxf(arg_b, 1.0e-3f) * t))) Stop(5U);
        return;
    }
    case 15U: {  // 速度保持：目标速度 arg_a（rad/s），驱动器 Kd 为 arg_b
        dm6248_status.reference_rad = arg_a;
        if (!Velocity(arg_a, arg_b)) Stop(5U);
        return;
    }
    case 19U: {  // 分档速度扫描：每 2 s 切换一档，共 9 档，方向由 arg_c 决定
        static const float levels[9] = {0.05f, 0.1f, 0.2f, 0.4f, 0.7f, 1.0f, 1.5f, 2.0f, 3.0f};
        const uint32_t index = elapsed_ms / 2000U;
        const float dir = (arg_c < 0.0f) ? -1.0f : 1.0f;
        const float v = (index < 9U) ? dir * levels[index] : 0.0f;
        dm6248_status.reference_rad = v;
        if (!Velocity(v, arg_b)) Stop(5U);
        return;
    }
    case 20U: {  // 位置斜坡滑动 + 恒力矩保持，用于评估负载保持能力
        /* 先以 arg_a rad/s 的速度做位置斜坡滑动 arg_b ms（与模式 17 共用同一条 PID 通路），
         * 随后将力矩爬升至 arg_c N·m 并保持，并记录转子是被锁住还是继续滑动，
         * 用于评估负载保持能力。 */
        const float ramp_s = alg_math::Clamp(arg_b, 200.0f, 8000.0f) * 0.001f;
        const float rate = fmaxf(arg_a, 0.02f);
        if (t < ramp_s) {
            dm6248_status.reference_rad += rate * dt;
            ref_speed_current = rate;
            Close_Loop(dt);
            return;
        }
        const float hold = arg_c;
        const float step = lim_slew * (t - ramp_s);
        const float target = (hold >= 0.0f) ? fminf(step, hold) : fmaxf(-step, hold);
        if (!Torque(target)) Stop(5U);
        return;
    }
    case 16U: {  // 位置正弦跟踪：幅值 arg_a（rad），频率 arg_b（Hz）
        const float w = alg_math::two_pi * fmaxf(arg_b, 1.0e-3f);
        dm6248_status.reference_rad = origin + arg_a * sinf(w * t);
        ref_speed_current = arg_a * w * cosf(w * t);
        Close_Loop(dt);
        return;
    }
    case 17U: {  // 位置阶跃：以 arg_b rad/s 限速趋向 origin+arg_a
        const float rate = fmaxf(arg_b, 0.02f);
        const float target = origin + arg_a;
        const float error = target - dm6248_status.reference_rad;
        dm6248_status.reference_rad += alg_math::Clamp(error, -rate * dt, rate * dt);
        ref_speed_current = alg_math::Clamp(error, -rate, rate);
        Close_Loop(dt);
        return;
    }
    case 18U: {  // 半余弦位置移动：arg_a 为位移（rad），arg_b 用于计算运动时长
        const float vmax = fmaxf(arg_b, 0.02f);
        const float span = fminf(fmaxf(alg_math::pi * fabsf(arg_a) / (2.0f * vmax), 1.0f), 60.0f);
        const float ratio = alg_math::Clamp(t / span, 0.0f, 1.0f);
        dm6248_status.reference_rad = origin + arg_a * 0.5f * (1.0f - cosf(alg_math::pi * ratio));
        ref_speed_current = arg_a * 0.5f * alg_math::pi / span * sinf(alg_math::pi * ratio);
        Close_Loop(dt);
        return;
    }
    default:
        Stop(0U);
        return;
    }
}
/**
 * @brief 初始化电机接口：置位控制引脚、配置经典 1Mbps CAN 并启动，记录就绪状态。
 */
void Class_DM6248::Init()
{
    HAL_GPIO_WritePin(HAL_GPIOC, HAL_GPIO_PIN_14, HAL_GPIO_PIN_SET);
    HAL_GPIO_WritePin(HAL_GPIOC, HAL_GPIO_PIN_15, HAL_GPIO_PIN_RESET);
    dm6248_status.can_ready = CAN.Configure(BSP_CANFD_PORT_1,
        BSP_CANFD_PRESET_CLASSIC_1Mbps, BSP_CANFD_MODE_NORMAL) &&
        CAN.Start(BSP_CANFD_PORT_1);
    if (!dm6248_status.can_ready) dm6248_status.stop_reason = 5U;
}
/**
 * @brief 主状态机：解析反馈、记录轨迹、执行保护、按模式生成轨迹并输出力矩。
 * @param now 当前毫秒时基（HAL_GetTick()）
 * @details 未使能时周期性发送禁能帧；使能中等待驱动器回报；运行中检查心跳、故障、
 *          运动包络与超时，再分派到台架模式、开环模式或位置闭环模式。
 */
void Class_DM6248::Process(uint32_t now)
{
    dm6248_status.uptime_ms = now;
    bsp_canfd_message_t msg;
    if (!dm6248_status.can_ready) { Serial_Poll(now); return; }
    while (CAN.Receive(BSP_CANFD_PORT_1, &msg)) {
        // 超时时间配置帧：单独识别，不计入常规反馈
        if (msg.identifier == 0U && msg.length == 8U && msg.data[0] == 1U &&
            msg.data[1] == 0U && (msg.data[2] == 0x33U || msg.data[2] == 0x55U) &&
            msg.data[3] == 9U) {
            memcpy((void *)&dm6248_status.motor_timeout_ticks, &msg.data[4], 4U);
            continue;
        }
        // 常规状态帧过滤：ID=0、8 字节、经典帧、低 4 位为 1
        if (msg.identifier != 0U || msg.length != 8U || msg.fd_frame ||
            (msg.data[0] & 15U) != 1U) continue;
        // 解析故障码、位置/速度/力矩与温度
        dm6248_status.fault = msg.data[0] >> 4;
        const uint16_t pos_code = (uint16_t)(((uint16_t)msg.data[1] << 8) | msg.data[2]);
        const uint16_t vel_code = (uint16_t)(((uint16_t)msg.data[3] << 4) | (msg.data[4] >> 4));
        const uint16_t tq_code = (uint16_t)(((uint16_t)(msg.data[4] & 15U) << 8) | msg.data[5]);
        dm6248_status.position_rad = Unwrap_Position(alg_math::Decode(pos_code, 12.566f, 16U));
        dm6248_status.speed_rad_s = alg_math::Decode(vel_code, 20.0f, 12U);
        dm6248_status.torque_nm = alg_math::Decode(tq_code, 120.0f, 12U);
        dm6248_status.mos_temp = msg.data[6]; dm6248_status.rotor_temp = msg.data[7];
        dm6248_status.last_rx_ms = now; dm6248_status.rx_count++;
        // 运行中按分频记录轨迹；停机衰减阶段额外保留一段
        if (dm6248_status.state == 2U) {
            const bool decaying = decay_start_ms != 0U;
            bool keep;
            if (decaying) keep = now - decay_start_ms <= TRACE_AFTER_MS;
            else if (trace_div <= 1U) keep = true;
            else { keep = (trace_frames % trace_div) == 0U; trace_frames++; }
            if (keep && trace_count < TRACE_CAPACITY) {
                Struct_Trace_Sample *sample = &run_trace[trace_head];
                sample->ms = now;
                sample->position = pos_code;
                sample->velocity = vel_code;
                sample->torque = tq_code;
                sample->command = trace_wire_code;
                sample->reference = alg_math::Encode16(dm6248_status.reference_rad, 12.566f);
                sample->phase = decaying;
                trace_head = (trace_head + 1U) % TRACE_CAPACITY;
                trace_count++;
            }
        }
    }
    Serial_Poll(now);
    // 未使能：周期性发送禁能帧，并按需设置驱动器反馈超时
    if (!dm6248_status.state) {
        if (dm6248_status.fault == 0U && now - last_timeout_setup >= 500U &&
            dm6248_status.motor_timeout_ticks != 1000U) {
            last_timeout_setup = now;
            bsp_canfd_message_t setup{};
            setup.identifier = 0x7ffU; setup.length = 8U;
            setup.data[0] = 1U; setup.data[2] = 0x55U; setup.data[3] = 9U;
            setup.data[4] = 0xe8U; setup.data[5] = 0x03U;
            Send_Frame(&setup);
        }
        if (now - last_disable >= 100U) { last_disable = now; Special(0xfd); }
        last_tick = now; return;
    }
    // 运行中的安全保护：上位机心跳、驱动器故障/温度、运动包络
    if (now - host_ping > 500U) { Stop(4U); return; }
    if (dm6248_status.fault > 1U || dm6248_status.mos_temp >= 60U ||
        dm6248_status.rotor_temp >= 60U) { Stop(3U); return; }
    if (fabsf(dm6248_status.position_rad - origin) > lim_position ||
        fabsf(dm6248_status.speed_rad_s) > lim_speed) { Stop(2U); return; }
    // 使能中：等待驱动器进入使能状态的新反馈，期间持续发零力矩
    if (dm6248_status.state == 1U) {
        if (now - arm_ms > 100U) { Stop(1U); return; }
        if (dm6248_status.rx_count > enable_rx_count && dm6248_status.fault == 1U) {
            dm6248_status.state = 2U; start_ms = now; last_tick = now;
            demo_speed_filtered = dm6248_status.speed_rad_s;
        } else if (now != last_tick) {
            last_tick = now; if (!Torque(0.0f)) Stop(5U);
        }
        return;
    }
    // 运行中通用检查：反馈新鲜度、驱动状态、运行时长、控制周期
    if (now - dm6248_status.last_rx_ms > 20U) { Stop(1U); return; }
    if (dm6248_status.fault != 1U) { Stop(3U); return; }
    if (now - start_ms >= lim_duration) { Stop(0U); return; }
    if (now == last_tick) return;
    const float dt = (now - last_tick) * 0.001f; last_tick = now;
    if (dt > 0.005f) { Stop(6U); return; }
    const uint32_t elapsed_ms = now - start_ms;
    // 模式分派：台架模式 → 开环模式 → 位置闭环
    if (dm6248_status.mode >= 11U) { Bench_Step(elapsed_ms, dt); return; }
    const float t = elapsed_ms * 0.001f;
    if (dm6248_status.mode >= 7U) {  // 启动斜坡 / 近零力矩衰减
        if (decay_start_ms != 0U) {
            if (now - decay_start_ms >= 500U) { Stop(0U); return; }
            if (!Torque(0.0f)) Stop(5U);
            return;
        }
        if (ramp_last_rx != dm6248_status.rx_count) {
            ramp_last_rx = dm6248_status.rx_count;
            if (fabsf(dm6248_status.position_rad - origin) >= 3.0f * 25.132f / 65535.0f)
                ramp_motion_samples++;
            else
                ramp_motion_samples = 0U;
            if (ramp_motion_samples >= 3U) {
                if (dm6248_status.mode < 9U) { Stop(8U); return; }
                decay_start_ms = now;
                if (!Torque(0.0f)) Stop(5U);
                return;
            }
        }
        const float ramp_time = elapsed_ms > 750U ? (elapsed_ms - 750U) * 0.001f : 0.0f;
        const float direction = (dm6248_status.mode & 1U) ? 1.0f : -1.0f;
        const float value = direction * fminf(0.25f * ramp_time, fminf(0.9f, lim_torque));
        if (!Torque(value)) Stop(5U);
        return;
    }
    if (dm6248_status.mode >= 3U) {  // 开环力矩脉冲：750~2250 ms 内施加受限的脉冲目标
        const float magnitude = dm6248_status.mode < 5U ? 0.5f : 0.9f;
        const float direction = (dm6248_status.mode & 1U) ? 1.0f : -1.0f;
        const float target = (elapsed_ms >= 750U && elapsed_ms < 2250U)
                           ? direction * fminf(magnitude, lim_torque) : 0.0f;
        const float step = lim_slew * dt;
        last_torque += alg_math::Clamp(target - last_torque, -step, step);
        if (!Torque(last_torque)) Stop(5U);
        return;
    }
    // 位置闭环轨迹：默认小幅正弦，可切换大角度演示或多段保持
    float ref = origin + amplitude * sinf(frequency * t);
    float ref_speed = amplitude * frequency * cosf(frequency * t);
    if (track_large) {
        const unsigned segment = elapsed_ms < 5000U ? 0U : elapsed_ms < 10000U ? 1U : 2U;
        const float start = segment == 1U ? alg_math::half_pi : 0.0f;
        const float delta = segment == 0U ? alg_math::half_pi : segment == 1U ? -alg_math::half_pi : alg_math::two_pi;
        const float phase = alg_math::pi_per_five_seconds * (t - 5.0f * (float)segment);
        ref = origin + start + 0.5f * delta * (1.0f - cosf(phase));
        ref_speed = alg_math::half_pi_per_five_seconds * delta * sinf(phase);
    } else if (track_hold) {
        static const float times[] = {0.0f, 3.0f, 5.0f, 11.0f, 13.0f, 16.0f, 26.0f};
        static const float positions[] = {0.0f, 0.34906585f, 0.34906585f, -0.34906585f,
                                          -0.34906585f, 0.0f, 0.0f};
        unsigned i = 0U;
        while (i < 5U && t >= times[i + 1U]) ++i;
        const float span = times[i + 1U] - times[i];
        const float delta = positions[i + 1U] - positions[i];
        const float phase = alg_math::pi * (t - times[i]) / span;
        ref = origin + positions[i] + 0.5f * delta * (1.0f - cosf(phase));
        ref_speed = 0.5f * delta * alg_math::pi / span * sinf(phase);
    }
    dm6248_status.reference_rad = ref;
    if (dm6248_status.mode == 2U) {
        ref_speed_current = ref_speed;
        Close_Loop(dt);
    } else {
        const float error = ref - dm6248_status.position_rad;
        const float value = pid.Step(error, ref_speed - dm6248_status.speed_rad_s,
                                     dt, lim_torque, lim_slew, last_torque);
        if (!Torque(value)) Stop(5U);
    }
}
