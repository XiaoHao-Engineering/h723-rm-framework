/**
 * @file dm4310_demo.c
 * @brief 达妙 4310 V1.1 V2 一拖四双环平滑调参 Demo
 *
 * 架构与安全设计：
 *   1. 控制律全部运行在 1kHz StartMOTORTASK (通过 DM1to4RegisterOutputHook)，
 *      且 MotorTask 是唯一的 0x3FE 发送者，串口与按键只置原子锁存/命令标志。
 *   2. 控制内部统一 SI 单位 (rad, rad/s, A, s)，只在串口遥测与命令入口转换 deg。
 *   3. 跨上下文通信全部使用短临界区完整结构体快照，避免多字段撕裂。
 *   4. USART1 DMA+IDLE 接收写入环形字节缓冲，按 '\n' 切分完整命令，支持拆包/粘包；
 *      USART1 发送缓冲放在 DMA_BUFFER (非 Cache AXI SRAM)，经 USARTIsReady() 非阻塞发送。
 *   5. 速度环切位置双环、在线改 PID 时采用无扰切换（反算速度积分 + 当前位置为正弦中心），
 *      并配合反算抗饱和（back-calculation）+ 斜率限幅 + 2.5s smoothstep 软启动。
 */

#include "dm4310_demo.h"

#if DEMO_DM4310_1TO4_ENABLE

#include "dm_motor_1to4.h"
#include "bsp_board.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "bsp_usart.h"
#include "bsp_ws2812.h"
#include "cmsis_os2.h"
#include "tb_bench.h"

#if DM4310_DEMO_RC_ENABLE
#include "remote_control.h"
#endif

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DM_TWO_PI       6.283185307179586f
#define DM_DEG_TO_RAD   0.017453292519943295f
#define DM_RAD_TO_DEG   57.29577951308232f
#define DM_DT_S         0.001f /* 严格 1kHz 控制周期 */

typedef enum
{
    DM_MODE_STOP = 0,
    DM_MODE_VEL_SINE = 1,
    DM_MODE_POS_SINE = 2,
    DM_MODE_POS_HOLD = 3,
} DM_DemoMode_e;

typedef enum
{
    DM_FAULT_NONE = 0,
    DM_FAULT_OFFLINE = 1,
    DM_FAULT_OVERSPEED = 2,
    DM_FAULT_OVERTEMP = 3,
    DM_FAULT_OVERERR = 4,
    DM_FAULT_ESTOP = 5,
    DM_FAULT_NAN = 6,
} DM_DemoFault_e;

typedef struct
{
    uint8_t mode;
    float vel_kp, vel_ki, vel_kd;
    float pos_kp, pos_ki, pos_kd, vel_limit;
    float vel_amp, vel_freq;
    float pos_amp_deg, pos_freq;
    float cur_limit_a;
    float hold_target_deg;
    float vel_ff;
} DM_Params_s;

typedef struct
{
    float target_pos_deg;
    float actual_pos_deg;
    float target_vel_rads;
    float actual_vel_rads;
    float cmd_current_a;
    float actual_current_a;
    float pos_err_deg;
    float temp_rotor_c;
    uint8_t mode;
    uint8_t enabled;
    uint8_t fault;
    uint8_t online;
    uint8_t rc_active;
} DM_Telemetry_s;

/* 命令同步标志位 */
#define DM_REQ_MODE_CHANGED  (1u << 0)
#define DM_REQ_VPID_CHANGED  (1u << 1)
#define DM_REQ_ZERO_POS      (1u << 2)
#define DM_REQ_CLEAR_FAULT   (1u << 3)

static DM1to4Instance *dm_motor = NULL;
static USARTInstance *dm_uart = NULL;
#if DM4310_DEMO_RC_ENABLE
static RC_ctrl_t *dm_rc = NULL;
#endif

/* 共享配置（短临界区保护） */
static DM_Params_s shared_cfg;
static volatile uint32_t shared_req_flags = 0;
static volatile uint8_t estop_latched = 0;
static volatile uint8_t rc_estop_only = 0u; /* 1=仅由遥控拨杆下触发的急停，拨回中位可自动清锁 */
static volatile uint8_t rc_override_mode = 0; /* 1=遥控器右拨杆上接管定点 */
static volatile float rc_target_vel_rad_s = 0.0f;

/* 1kHz 控制任务私有状态 */
static DM_Params_s ctrl_cfg;
static uint8_t ctrl_ready = 0;
static uint8_t ctrl_fault = DM_FAULT_NONE;
static float pos_zero_rad = 0.0f;
static float pos_center_rad = 0.0f;
static float pos_ramp_rad = 0.0f;
static float ramp_vel_rads = 0.0f;
static float wave_phase = 0.0f;
static float soft_time_s = 0.0f;
static float omega_filt_rads = 0.0f;
static float prev_omega_filt = 0.0f;
static float vel_integ_a = 0.0f;
static float pos_integ_rads = 0.0f;
static float last_current_a = 0.0f;
static float vel_sine_ref_pos_rad = 0.0f; /* 速度正弦时的理论积分位置，便于示波观察 */

/* 遥测快照（短临界区保护） */
static DM_Telemetry_s shared_telem;

/* USART1 DMA+IDLE 环形接收缓冲（ISR 写 head，RobotTask 读 tail） */
#define DM_RX_RING_SIZE 512u
static uint8_t rx_ring[DM_RX_RING_SIZE];
static volatile uint16_t rx_head = 0;
static uint16_t rx_tail = 0;
static char cmd_line[256];
static uint16_t cmd_len = 0;
static uint8_t cmd_overflow = 0;

/* USART1 DMA 发送缓冲（放入非 Cache AXI SRAM） */
static char tx_dma_buf[256] DMA_BUFFER;
static volatile uint8_t stat_reply_pending = 0;
static char ack_msg_buf[48];
static volatile uint8_t ack_pending = 0;
static volatile uint8_t ack_is_err = 0;

/* TUNEBENCH 2.9.6 · 1 kHz 自动激励辨识引擎（96 KB 放进 RAM_D1，避免挤占 DTCMRAM） */
static TbBench dm_tb_bench DMA_BUFFER;
static volatile uint8_t tb_mode_active = 0;
static float tb_pos_zero_rad = 0.0f;
static TbBenchState tb_prev_state = TB_STATE_IDLE;
static float tb_last_key_s = 0.0f;

static float ClampF(float x, float lo, float hi);

static void TbReadSensors(TbSensorSample *out)
{
    if (out == NULL || dm_motor == NULL)
        return;
    DM1to4_Measure_s m;
    DM1to4GetMeasure(dm_motor, &m);
    uint8_t online = DM1to4IsOnline(dm_motor);
    out->speed_rpm = m.omega_rad_s * (60.0f / DM_TWO_PI);
    out->current_A = m.current_a;
    out->pos_deg = m.angle_rad * DM_RAD_TO_DEG;
    out->actual_drive = m.current_a / 10.261194f;
    out->motor_fault = (!online || m.temp_rotor > DM4310_MAX_TEMP_C || m.temp_mos > DM4310_MAX_TEMP_C) ? 1u : 0u;
}

static float TbApplyDrive(float drive_norm)
{
    if (dm_motor == NULL)
        return 0.0f;
    float d = ClampF(drive_norm, -TB_HARD_MAX_DRIVE, TB_HARD_MAX_DRIVE);
    float current_a = d * 10.261194f;
    DM1to4SetSoftLimit(dm_motor, TB_HARD_MAX_CURRENT_A);
    DM1to4SetCurrent(dm_motor, current_a);
    return current_a / 10.261194f;
}

static uint32_t TbNowUs(void)
{
    static uint32_t last_cyc = 0u;
    static uint64_t total_cyc = 0u;
    static uint8_t inited = 0u;

    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    uint32_t now = DWT->CYCCNT;
    if (!inited)
    {
        last_cyc = now;
        inited = 1u;
    }
    else
    {
        total_cyc += (uint32_t)(now - last_cyc);
        last_cyc = now;
    }
    uint64_t snap = total_cyc;
    __set_PRIMASK(pm);

    uint32_t mhz = SystemCoreClock / 1000000u;
    if (mhz == 0u)
        mhz = 275u;
    return (uint32_t)(snap / mhz);
}

static uint32_t TbNowMs(void)
{
    return HAL_GetTick();
}

static int TbUartTxReady(void)
{
    return (dm_uart != NULL && USARTIsReady(dm_uart)) ? 1 : 0;
}

static int TbUartTxSend(const char *data, size_t len)
{
    if (dm_uart == NULL || data == NULL || len == 0u || len >= sizeof(tx_dma_buf))
        return -1;
    uint32_t t0 = HAL_GetTick();
    while (!USARTIsReady(dm_uart))
    {
        if ((HAL_GetTick() - t0) >= 20u)
            return -1;
        osDelay(1);
    }
    memcpy(tx_dma_buf, data, len);
    USARTSend(dm_uart, (uint8_t *)tx_dma_buf, (uint16_t)len, USART_TRANSFER_DMA);
    return 0;
}

static const TbBenchHal tb_hal = {
    .read_sensors = TbReadSensors,
    .apply_drive = TbApplyDrive,
    .now_us = TbNowUs,
    .now_ms = TbNowMs,
    .uart_tx_ready = TbUartTxReady,
    .uart_tx_send = TbUartTxSend,
};

static float ClampF(float x, float lo, float hi)
{
    if (x < lo)
        return lo;
    if (x > hi)
        return hi;
    return x;
}

static float SmoothStep01(float t)
{
    float k = ClampF(t, 0.0f, 1.0f);
    return k * k * (3.0f - 2.0f * k);
}

static float SmoothStepDot01(float k, float duration_s)
{
    if (k <= 0.0f || k >= 1.0f || duration_s <= 0.0f)
        return 0.0f;
    return (6.0f * k * (1.0f - k)) / duration_s;
}

static void ResetControllerState(float actual_pos_rad, float actual_omega_rads)
{
    vel_integ_a = 0.0f;
    pos_integ_rads = 0.0f;
    last_current_a = 0.0f;
    soft_time_s = 0.0f;
    wave_phase = 0.0f;
    pos_center_rad = actual_pos_rad;
    pos_ramp_rad = actual_pos_rad;
    ramp_vel_rads = 0.0f;
    vel_sine_ref_pos_rad = actual_pos_rad;
    omega_filt_rads = actual_omega_rads;
    prev_omega_filt = actual_omega_rads;
}

/* USART1 DMA+IDLE 回调（中断上下文：仅搬运字节到环形缓冲） */
static void DM4310UartRxCallback(void)
{
    if (dm_uart == NULL)
        return;
    uint16_t n = dm_uart->recv_len;
    if (n > dm_uart->recv_buff_size)
        n = dm_uart->recv_buff_size;

    uint16_t h = rx_head;
    for (uint16_t i = 0; i < n; ++i)
    {
        uint16_t next = (uint16_t)((h + 1u) % DM_RX_RING_SIZE);
        if (next == rx_tail)
            break; /* 缓冲满丢弃尾字节，不踩坏已有数据 */
        rx_ring[h] = dm_uart->recv_buff[i];
        h = next;
    }
    rx_head = h;
}

static void QueueAck(uint8_t is_err, const char *msg)
{
    ack_is_err = is_err;
    snprintf(ack_msg_buf, sizeof(ack_msg_buf), "%s", msg ? msg : "ok");
    ack_pending = 1;
    stat_reply_pending = 1;
}

static int ParseFloatStrict(const char *tok, float *out)
{
    if (tok == NULL || *tok == '\0')
        return 0;
    char *end = NULL;
    float v = strtof(tok, &end);
    if (end == tok || *end != '\0' || !isfinite(v))
        return 0;
    *out = v;
    return 1;
}

static void HandleCommandLine(char *line)
{
    /* 去除首尾空白 */
    while (*line && isspace((unsigned char)*line))
        line++;
    size_t len = strlen(line);
    while (len > 0 && isspace((unsigned char)line[len - 1]))
        line[--len] = '\0';
    if (len == 0)
        return;

    /* 优先路由 TUNEBENCH 2.9.6 @TB 1 kHz 辨识协议 */
    if (strncmp(line, "@TB", 3) == 0)
    {
        tb_mode_active = 1u;
        tb_bench_rx_bytes(&dm_tb_bench, (const uint8_t *)line, len);
        const uint8_t lf = '\n';
        tb_bench_rx_bytes(&dm_tb_bench, &lf, 1u);
        tb_bench_poll(&dm_tb_bench);
        return;
    }

    /* 只处理 @DM 协议行；仅在辨识引擎处于 IDLE/FAULT 时允许切回 @DM 模式 */
    if (strncmp(line, "@DM", 3) != 0)
        return;
    TbBenchState tbs = tb_bench_state(&dm_tb_bench);
    if (tbs != TB_STATE_IDLE && tbs != TB_STATE_FAULT)
        return;
    tb_mode_active = 0u;
    char *p = line + 3;
    while (*p && isspace((unsigned char)*p))
        p++;

    char *tokens[8] = {0};
    int argc = 0;
    while (*p && argc < 8)
    {
        tokens[argc++] = p;
        while (*p && !isspace((unsigned char)*p))
            p++;
        if (*p)
        {
            *p = '\0';
            p++;
            while (*p && isspace((unsigned char)*p))
                p++;
        }
    }
    if (argc == 0)
        return;

    const char *cmd = tokens[0];

    if (strcmp(cmd, "STOP") == 0)
    {
        estop_latched = 1;
        rc_estop_only = 0u;
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_cfg.mode = DM_MODE_STOP;
        shared_req_flags |= DM_REQ_MODE_CHANGED;
        __set_PRIMASK(pm);
        QueueAck(0, "ESTOP");
        return;
    }

    if (strcmp(cmd, "PING") == 0)
    {
        stat_reply_pending = 1;
        return;
    }

    if (strcmp(cmd, "CLEAR") == 0)
    {
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        estop_latched = 0;
        shared_cfg.mode = DM_MODE_STOP;
        shared_req_flags |= (DM_REQ_CLEAR_FAULT | DM_REQ_MODE_CHANGED);
        __set_PRIMASK(pm);
        QueueAck(0, "CLEARED");
        return;
    }

    if (strcmp(cmd, "ZERO") == 0)
    {
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_req_flags |= DM_REQ_ZERO_POS;
        shared_cfg.hold_target_deg = 0.0f;
        __set_PRIMASK(pm);
        QueueAck(0, "ZEROED");
        return;
    }

    if (strcmp(cmd, "MODE") == 0 && argc >= 2)
    {
        float mf = 0.0f;
        if (!ParseFloatStrict(tokens[1], &mf))
        {
            QueueAck(1, "bad_mode");
            return;
        }
        int m = (int)lroundf(mf);
        if (m < 0 || m > 3)
        {
            QueueAck(1, "mode_range");
            return;
        }
        if (m != DM_MODE_STOP && (estop_latched || ctrl_fault != DM_FAULT_NONE))
        {
            QueueAck(1, "fault_latched_need_CLEAR");
            return;
        }
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_cfg.mode = (uint8_t)m;
        shared_req_flags |= DM_REQ_MODE_CHANGED;
        __set_PRIMASK(pm);
        QueueAck(0, "MODE_OK");
        return;
    }

    if (strcmp(cmd, "VPID") == 0 && argc >= 4)
    {
        float kp, ki, kd;
        if (!ParseFloatStrict(tokens[1], &kp) ||
            !ParseFloatStrict(tokens[2], &ki) ||
            !ParseFloatStrict(tokens[3], &kd) ||
            kp < 0.0f || kp > 5.0f ||
            ki < 0.0f || ki > 15.0f ||
            kd < 0.0f || kd > 1.0f)
        {
            QueueAck(1, "vpid_range");
            return;
        }
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_cfg.vel_kp = kp;
        shared_cfg.vel_ki = ki;
        shared_cfg.vel_kd = kd;
        shared_req_flags |= DM_REQ_VPID_CHANGED;
        __set_PRIMASK(pm);
        QueueAck(0, "VPID_OK");
        return;
    }

    if (strcmp(cmd, "PPID") == 0 && argc >= 5)
    {
        float kp, ki, kd, vlim;
        if (!ParseFloatStrict(tokens[1], &kp) ||
            !ParseFloatStrict(tokens[2], &ki) ||
            !ParseFloatStrict(tokens[3], &kd) ||
            !ParseFloatStrict(tokens[4], &vlim) ||
            kp < 0.0f || kp > 30.0f ||
            ki < 0.0f || ki > 10.0f ||
            kd < 0.0f || kd > 5.0f ||
            vlim < 0.2f || vlim > 10.0f)
        {
            QueueAck(1, "ppid_range");
            return;
        }
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_cfg.pos_kp = kp;
        shared_cfg.pos_ki = ki;
        shared_cfg.pos_kd = kd;
        shared_cfg.vel_limit = vlim;
        __set_PRIMASK(pm);
        QueueAck(0, "PPID_OK");
        return;
    }

    if (strcmp(cmd, "WAVE") == 0 && argc >= 3)
    {
        float amp, freq;
        if (!ParseFloatStrict(tokens[1], &amp) ||
            !ParseFloatStrict(tokens[2], &freq) ||
            amp < 0.0f || freq < 0.02f || freq > 2.0f)
        {
            QueueAck(1, "wave_range");
            return;
        }
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        if (shared_cfg.mode == DM_MODE_POS_SINE)
        {
            shared_cfg.pos_amp_deg = ClampF(amp, 0.0f, 180.0f);
            shared_cfg.pos_freq = freq;
        }
        else
        {
            shared_cfg.vel_amp = ClampF(amp, 0.0f, 6.0f);
            shared_cfg.vel_freq = freq;
        }
        __set_PRIMASK(pm);
        QueueAck(0, "WAVE_OK");
        return;
    }

    if (strcmp(cmd, "ILIM") == 0 && argc >= 2)
    {
        float ilim;
        if (!ParseFloatStrict(tokens[1], &ilim) || ilim < 0.2f || ilim > DM4310_HARD_CUR_LIMIT)
        {
            QueueAck(1, "ilim_range");
            return;
        }
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_cfg.cur_limit_a = ilim;
        __set_PRIMASK(pm);
        QueueAck(0, "ILIM_OK");
        return;
    }

    if (strcmp(cmd, "TARGET") == 0 && argc >= 2)
    {
        float tdeg;
        if (!ParseFloatStrict(tokens[1], &tdeg) || fabsf(tdeg) > 720.0f)
        {
            QueueAck(1, "target_range");
            return;
        }
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_cfg.hold_target_deg = tdeg;
        __set_PRIMASK(pm);
        QueueAck(0, "TARGET_OK");
        return;
    }

    if (strcmp(cmd, "VFF") == 0 && argc >= 2)
    {
        float vff;
        if (!ParseFloatStrict(tokens[1], &vff) || vff < 0.0f || vff > 1.2f)
        {
            QueueAck(1, "vff_range");
            return;
        }
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_cfg.vel_ff = vff;
        __set_PRIMASK(pm);
        QueueAck(0, "VFF_OK");
        return;
    }

    QueueAck(1, "unknown_cmd");
}

static void PollUartCommands(void)
{
    while (rx_tail != rx_head)
    {
        uint8_t ch = rx_ring[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1u) % DM_RX_RING_SIZE);

        if (ch == '\r')
            continue;
        if (ch == '\n')
        {
            if (!cmd_overflow)
            {
                cmd_line[cmd_len] = '\0';
                if (cmd_len > 0)
                    HandleCommandLine(cmd_line);
            }
            cmd_len = 0;
            cmd_overflow = 0;
        }
        else if (cmd_overflow)
        {
            continue;
        }
        else if (cmd_len < sizeof(cmd_line) - 1u)
        {
            cmd_line[cmd_len++] = (char)ch;
        }
        else
        {
            /* 超长非法行整行丢弃，直至换行符才恢复 */
            cmd_len = 0;
            cmd_overflow = 1;
        }
    }
}

/* ======================== 1kHz 核心控制钩子 ======================== */
static void DM4310DemoControlHook(void)
{
    if (dm_motor == NULL)
        return;

    /* 1. 原子拉取完整反馈帧与共享配置快照 */
    DM1to4_Measure_s meas;
    DM1to4GetMeasure(dm_motor, &meas);
    uint8_t online = DM1to4IsOnline(dm_motor);

    /* TUNEBENCH 2.9.6 @TB 1 kHz 自动辨识模式独占电机控制权 */
    if (tb_mode_active)
    {
        tb_prev_state = tb_bench_state(&dm_tb_bench);
        tb_bench_tick_1khz(&dm_tb_bench);
        return;
    }
    tb_prev_state = TB_STATE_IDLE;

    DM_Params_s next_cfg;
    uint32_t req = 0;
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    next_cfg = shared_cfg;
    req = shared_req_flags;
    shared_req_flags = 0;
    __set_PRIMASK(pm);

    float actual_pos_rad = meas.angle_rad - pos_zero_rad;

    /* 2. 处理归零与清故障请求 */
    if (req & DM_REQ_CLEAR_FAULT)
    {
        ctrl_fault = DM_FAULT_NONE;
        ResetControllerState(actual_pos_rad, meas.omega_rad_s);
    }
    if (req & DM_REQ_ZERO_POS)
    {
        pos_zero_rad = meas.angle_rad;
        actual_pos_rad = 0.0f;
        pos_center_rad = 0.0f;
        pos_ramp_rad = 0.0f;
        vel_sine_ref_pos_rad = 0.0f;
    }

    /* 3. 离线 / 首帧基准建立检查 */
    if (!online || !meas.encoder_inited || meas.rx_count < 10u)
    {
        DM1to4SetCurrent(dm_motor, 0.0f);
        last_current_a = 0.0f;
        vel_integ_a = 0.0f;
        pos_integ_rads = 0.0f;
        ctrl_ready = 0;

        DM_Telemetry_s snap = {
            .target_pos_deg = 0.0f,
            .actual_pos_deg = actual_pos_rad * DM_RAD_TO_DEG,
            .target_vel_rads = 0.0f,
            .actual_vel_rads = meas.omega_rad_s,
            .cmd_current_a = 0.0f,
            .actual_current_a = meas.current_a,
            .pos_err_deg = 0.0f,
            .temp_rotor_c = (float)meas.temp_rotor,
            .mode = next_cfg.mode,
            .enabled = 0,
            .fault = ctrl_fault,
            .online = online,
            .rc_active = rc_override_mode,
        };
        pm = __get_PRIMASK();
        __disable_irq();
        shared_telem = snap;
        __set_PRIMASK(pm);
        return;
    }

    if (!ctrl_ready)
    {
        pos_zero_rad = meas.angle_rad;
        actual_pos_rad = 0.0f;
        ctrl_cfg = next_cfg;
        ResetControllerState(0.0f, meas.omega_rad_s);
        ctrl_ready = 1;
        LOGINFO("[dm4310] online! rx=%lu zero established, start smooth mode=%u",
                (unsigned long)meas.rx_count, (unsigned)ctrl_cfg.mode);
    }

    /* 4. 速度反馈一阶低通滤波 (fc = 35Hz) */
    const float rc_lpf = 1.0f / (DM_TWO_PI * DM4310_VEL_LPF_HZ);
    const float alpha_v = DM_DT_S / (rc_lpf + DM_DT_S);
    prev_omega_filt = omega_filt_rads;
    omega_filt_rads += alpha_v * (meas.omega_rad_s - omega_filt_rads);

    /* 5. 安全检查：急停锁存 / 超速 / 过温 */
    if (estop_latched)
        ctrl_fault = DM_FAULT_ESTOP;
    else if (fabsf(meas.omega_rad_s) > DM4310_MAX_OMEGA_RAD_S)
        ctrl_fault = DM_FAULT_OVERSPEED;
    else if (meas.temp_rotor > DM4310_MAX_TEMP_C || meas.temp_mos > DM4310_MAX_TEMP_C)
        ctrl_fault = DM_FAULT_OVERTEMP;

    /* 6. 模式无扰切换 & 在线改参无扰反算 */
    uint8_t prev_mode = ctrl_cfg.mode;
    uint8_t mode_changed = (uint8_t)((req & DM_REQ_MODE_CHANGED) || (next_cfg.mode != prev_mode));
    uint8_t vpid_changed = (uint8_t)((req & DM_REQ_VPID_CHANGED) != 0u);
    ctrl_cfg = next_cfg;

    if (mode_changed)
    {
        wave_phase = 0.0f;
        soft_time_s = 0.0f;
        pos_integ_rads = 0.0f;
        pos_center_rad = actual_pos_rad;
        pos_ramp_rad = actual_pos_rad;
        ramp_vel_rads = 0.0f;
        vel_sine_ref_pos_rad = actual_pos_rad;
        if (ctrl_cfg.mode == DM_MODE_POS_HOLD)
        {
            /* 切到定点模式时以当前位置为起点，防止瞬间大阶跃 */
            pm = __get_PRIMASK();
            __disable_irq();
            shared_cfg.hold_target_deg = actual_pos_rad * DM_RAD_TO_DEG;
            __set_PRIMASK(pm);
            ctrl_cfg.hold_target_deg = actual_pos_rad * DM_RAD_TO_DEG;
        }
        /* 反算速度环积分保持输出连续 */
        float ilim = ClampF(ctrl_cfg.cur_limit_a, 0.2f, DM4310_HARD_CUR_LIMIT);
        vel_integ_a = ClampF(last_current_a, -ilim, ilim);
    }

    /* 7. 急停 / 故障 / 停机：绕过斜率限幅直接归零撤力 */
    if (ctrl_fault != DM_FAULT_NONE || ctrl_cfg.mode == DM_MODE_STOP)
    {
        vel_integ_a = 0.0f;
        pos_integ_rads = 0.0f;
        ramp_vel_rads = 0.0f;
        last_current_a = 0.0f;
        soft_time_s = 0.0f;
        DM1to4SetCurrent(dm_motor, 0.0f);

        DM_Telemetry_s snap = {
            .target_pos_deg = actual_pos_rad * DM_RAD_TO_DEG,
            .actual_pos_deg = actual_pos_rad * DM_RAD_TO_DEG,
            .target_vel_rads = 0.0f,
            .actual_vel_rads = omega_filt_rads,
            .cmd_current_a = 0.0f,
            .actual_current_a = meas.current_a,
            .pos_err_deg = 0.0f,
            .temp_rotor_c = (float)meas.temp_rotor,
            .mode = ctrl_cfg.mode,
            .enabled = 0,
            .fault = ctrl_fault,
            .online = online,
            .rc_active = rc_override_mode,
        };
        pm = __get_PRIMASK();
        __disable_irq();
        shared_telem = snap;
        __set_PRIMASK(pm);
        return;
    }

    /* 8. 软启动包络 */
    soft_time_s += DM_DT_S;
    const float soft = SmoothStep01(soft_time_s / DM4310_SOFT_START_S);
    const float i_lim_cfg = ClampF(ctrl_cfg.cur_limit_a, 0.2f, DM4310_HARD_CUR_LIMIT);
    DM1to4SetSoftLimit(dm_motor, i_lim_cfg);

    float target_pos_rad = actual_pos_rad;
    float target_vel_rads = 0.0f;
    float target_vel_ff = 0.0f;
    float pos_err_rad = 0.0f;

    /* 9. 按当前模式生成参考量与外环位置控制 */
    if (ctrl_cfg.mode == DM_MODE_VEL_SINE)
    {
        wave_phase += ctrl_cfg.vel_freq * DM_DT_S;
        if (wave_phase >= 1.0f)
            wave_phase -= 1.0f;

        target_vel_rads = (ctrl_cfg.vel_amp * soft) * sinf(DM_TWO_PI * wave_phase);
        vel_sine_ref_pos_rad += target_vel_rads * DM_DT_S;
        target_pos_rad = vel_sine_ref_pos_rad;
        pos_err_rad = target_pos_rad - actual_pos_rad;
    }
    else
    {
        if (ctrl_cfg.mode == DM_MODE_POS_SINE)
        {
            wave_phase += ctrl_cfg.pos_freq * DM_DT_S;
            if (wave_phase >= 1.0f)
                wave_phase -= 1.0f;
            float k_soft = ClampF(soft_time_s / DM4310_SOFT_START_S, 0.0f, 1.0f);
            float soft_dot = SmoothStepDot01(k_soft, DM4310_SOFT_START_S);
            float a0 = ctrl_cfg.pos_amp_deg * DM_DEG_TO_RAD;
            float amp_rad = a0 * soft;
            float ang = DM_TWO_PI * wave_phase;
            target_pos_rad = pos_center_rad + amp_rad * sinf(ang);
            /* 零噪声解析速度前馈（含软启动包络导数，起步全程平滑无滞后） */
            target_vel_ff = a0 * soft_dot * sinf(ang) + amp_rad * (DM_TWO_PI * ctrl_cfg.pos_freq) * cosf(ang);
        }
        else /* DM_MODE_POS_HOLD / 遥控（带 4.0 rad/s² 平滑加减速） */
        {
            const float max_acc = 4.0f;
            const float max_dv = max_acc * DM_DT_S;
            float prev_ramp = pos_ramp_rad;
            if (rc_override_mode)
            {
                float target_v = rc_target_vel_rad_s;
                if (target_v > ramp_vel_rads + max_dv)
                    ramp_vel_rads += max_dv;
                else if (target_v < ramp_vel_rads - max_dv)
                    ramp_vel_rads -= max_dv;
                else
                    ramp_vel_rads = target_v;

                pos_ramp_rad += ramp_vel_rads * DM_DT_S;
                const float pos_lim = 4.0f * DM_TWO_PI;
                if (pos_ramp_rad > pos_lim)
                {
                    pos_ramp_rad = pos_lim;
                    ramp_vel_rads = 0.0f;
                }
                else if (pos_ramp_rad < -pos_lim)
                {
                    pos_ramp_rad = -pos_lim;
                    ramp_vel_rads = 0.0f;
                }
                target_vel_ff = ramp_vel_rads;
            }
            else
            {
                float goal_rad = ctrl_cfg.hold_target_deg * DM_DEG_TO_RAD;
                float dist = goal_rad - pos_ramp_rad;
                float abs_d = fabsf(dist);
                float v_des = 0.0f;
                if (abs_d >= 0.002f)
                {
                    float sign = (dist > 0.0f) ? 1.0f : -1.0f;
                    v_des = ClampF(sign * sqrtf(2.0f * max_acc * abs_d),
                                   -DM4310_TARGET_SLEW_RADS, DM4310_TARGET_SLEW_RADS);
                }
                if (v_des > ramp_vel_rads + max_dv)
                    ramp_vel_rads += max_dv;
                else if (v_des < ramp_vel_rads - max_dv)
                    ramp_vel_rads -= max_dv;
                else
                    ramp_vel_rads = v_des;

                float next_pos = pos_ramp_rad + ramp_vel_rads * DM_DT_S;
                if ((dist > 0.0f && next_pos >= goal_rad) ||
                    (dist < 0.0f && next_pos <= goal_rad) ||
                    abs_d < 0.002f)
                {
                    pos_ramp_rad = goal_rad;
                    ramp_vel_rads = 0.0f;
                }
                else
                {
                    pos_ramp_rad = next_pos;
                }
                target_vel_ff = (pos_ramp_rad - prev_ramp) / DM_DT_S;
            }
            target_pos_rad = pos_ramp_rad;
        }

        pos_err_rad = target_pos_rad - actual_pos_rad;

        /* 位置超差安全保护 */
        if (fabsf(pos_err_rad) > DM4310_MAX_POS_ERR_RAD)
        {
            ctrl_fault = DM_FAULT_OVERERR;
            vel_integ_a = 0.0f;
            pos_integ_rads = 0.0f;
            last_current_a = 0.0f;
            DM1to4SetCurrent(dm_motor, 0.0f);
            return;
        }

        /* 外环：位置环 (rad -> rad/s)，微分先行 + 解析速度前馈 + 反算抗饱和 */
        const float vlim = ClampF(ctrl_cfg.vel_limit, 0.2f, 10.0f);
        float pos_d = -ctrl_cfg.pos_kd * omega_filt_rads;
        float v_raw = ctrl_cfg.pos_kp * pos_err_rad + pos_integ_rads + pos_d + ctrl_cfg.vel_ff * target_vel_ff;
        float v_sat = ClampF(v_raw, -vlim, vlim);

        if (ctrl_cfg.pos_ki > 0.0f)
        {
            pos_integ_rads += (ctrl_cfg.pos_ki * pos_err_rad + 4.0f * (v_sat - v_raw)) * DM_DT_S;
            pos_integ_rads = ClampF(pos_integ_rads, -vlim * 0.5f, vlim * 0.5f);
        }
        else
        {
            pos_integ_rads = 0.0f;
        }
        target_vel_rads = v_sat;
    }

    /* 10. 内环：速度环 PI (rad/s -> A)，无扰改参 + 反算抗饱和 + 斜率限幅 */
    const float vel_err = target_vel_rads - omega_filt_rads;
    if (vpid_changed)
    {
        vel_integ_a = ClampF(last_current_a - ctrl_cfg.vel_kp * vel_err, -i_lim_cfg, i_lim_cfg);
    }

    const float vel_d = -ctrl_cfg.vel_kd * (omega_filt_rads - prev_omega_filt) / DM_DT_S;
    const float u0 = ctrl_cfg.vel_kp * vel_err + vel_integ_a + vel_d;

    /* 软启动期间同步缓升电流限幅，保证起步丝滑 */
    const float dyn_lim = i_lim_cfg * (0.25f + 0.75f * soft);
    float us = ClampF(u0, -dyn_lim, dyn_lim);

    /* 斜率限幅防电流阶跃引起机械冲击 */
    const float max_di = DM4310_CUR_SLEW_A_S * DM_DT_S;
    float u = ClampF(us, last_current_a - max_di, last_current_a + max_di);
    /* 最终按配置限流再钳位一次，确保在线调低限流立即生效 */
    u = ClampF(u, -i_lim_cfg, i_lim_cfg);

    if (!isfinite(u))
    {
        ctrl_fault = DM_FAULT_NAN;
        u = 0.0f;
        vel_integ_a = 0.0f;
    }
    else
    {
        vel_integ_a += (ctrl_cfg.vel_ki * vel_err + DM4310_ANTI_WINDUP_KAW * (u - u0)) * DM_DT_S;
        vel_integ_a = ClampF(vel_integ_a, -i_lim_cfg, i_lim_cfg);
    }

    /* 11. 最终提交前再次核查原子急停，彻底杜绝中断竞态 */
    if (estop_latched || ctrl_fault != DM_FAULT_NONE)
    {
        u = 0.0f;
        vel_integ_a = 0.0f;
    }

    last_current_a = u;
    DM1to4SetCurrent(dm_motor, u);

    /* 12. 发布完整无撕裂遥测快照给 100Hz 任务 */
    DM_Telemetry_s snap = {
        .target_pos_deg = target_pos_rad * DM_RAD_TO_DEG,
        .actual_pos_deg = actual_pos_rad * DM_RAD_TO_DEG,
        .target_vel_rads = target_vel_rads,
        .actual_vel_rads = omega_filt_rads,
        .cmd_current_a = u,
        .actual_current_a = meas.current_a,
        .pos_err_deg = pos_err_rad * DM_RAD_TO_DEG,
        .temp_rotor_c = (float)meas.temp_rotor,
        .mode = ctrl_cfg.mode,
        .enabled = 1,
        .fault = ctrl_fault,
        .online = online,
        .rc_active = rc_override_mode,
    };
    pm = __get_PRIMASK();
    __disable_irq();
    shared_telem = snap;
    __set_PRIMASK(pm);
}

/* ======================== 初始化与 100Hz 任务 ======================== */
void DM4310DemoInit(void)
{
    memset(&shared_cfg, 0, sizeof(shared_cfg));
    shared_cfg.mode = DM4310_INIT_MODE;
    shared_cfg.vel_kp = DM4310_INIT_VEL_KP;
    shared_cfg.vel_ki = DM4310_INIT_VEL_KI;
    shared_cfg.vel_kd = DM4310_INIT_VEL_KD;
    shared_cfg.pos_kp = DM4310_INIT_POS_KP;
    shared_cfg.pos_ki = DM4310_INIT_POS_KI;
    shared_cfg.pos_kd = DM4310_INIT_POS_KD;
    shared_cfg.vel_limit = DM4310_INIT_VEL_LIMIT;
    shared_cfg.vel_amp = DM4310_INIT_VEL_AMP;
    shared_cfg.vel_freq = DM4310_INIT_VEL_FREQ;
    shared_cfg.pos_amp_deg = DM4310_INIT_POS_AMP_DEG;
    shared_cfg.pos_freq = DM4310_INIT_POS_FREQ;
    shared_cfg.cur_limit_a = DM4310_INIT_CUR_LIMIT;
    shared_cfg.hold_target_deg = 0.0f;
    shared_cfg.vel_ff = DM4310_INIT_VEL_FF;
    ctrl_cfg = shared_cfg;

    estop_latched = 0;
    rc_estop_only = 0u;
    ramp_vel_rads = 0.0f;
    ctrl_fault = DM_FAULT_NONE;
    ctrl_ready = 0;

    /* 注册达妙 4310 V1.1 V2 一拖四电机 (CAN1, ID=0x01) */
    DM1to4_Init_Config_s mcfg = {
        .can_handle = DM4310_DEMO_CAN,
        .motor_id = DM4310_DEMO_ID,
        .model = DM_1TO4_MODEL_4310_V1_1_V2,
        .soft_limit_a = DM4310_INIT_CUR_LIMIT,
    };
    dm_motor = DM1to4Init(&mcfg);
    DM1to4RegisterOutputHook(DM4310DemoControlHook);

    /* 注册 USART1 DMA+IDLE 双向调参串口 (115200 8N1) */
    USART_Init_Config_s ucfg = {
        .recv_buff_size = 256,
        .usart_handle = DM4310_DEMO_UART,
        .module_callback = DM4310UartRxCallback,
    };
    dm_uart = USARTRegister(&ucfg);

#if DM4310_DEMO_RC_ENABLE
    dm_rc = RemoteControlInit(BOARD_UART5);
#endif

    tb_mode_active = 0u;
    tb_pos_zero_rad = 0.0f;
    tb_prev_state = TB_STATE_IDLE;
    tb_bench_init(&dm_tb_bench, &tb_hal);

    stat_reply_pending = 1;
    LOGINFO("[dm4310] demo init done: CAN1 ID=1 (1-to-4), USART1 115200 FireWater+@DM+@TB(2.9.6)");
}

static void UpdateRemoteControl(void)
{
#if DM4310_DEMO_RC_ENABLE
    static uint8_t stable_sw = 0;
    static uint8_t cand_sw = 0;
    static uint8_t cand_cnt = 0;

    if (dm_rc == NULL || !RemoteControlIsOnline())
    {
        rc_override_mode = 0;
        rc_target_vel_rad_s = 0.0f;
        stable_sw = 0;
        cand_sw = 0;
        cand_cnt = 0;
        return;
    }

    /* 3 拍 (30 ms) 稳态消抖，过滤拨杆切换瞬间的机械抖动或误滑过 */
    uint8_t raw_sw = dm_rc->rc.switch_right;
    if (raw_sw != cand_sw)
    {
        cand_sw = raw_sw;
        cand_cnt = 1u;
    }
    else if (cand_cnt < 3u)
    {
        cand_cnt++;
    }
    if (cand_cnt < 3u)
        return;

    uint8_t prev_sw = stable_sw;
    stable_sw = cand_sw;

    if (switch_is_down(stable_sw))
    {
        /* 右拨杆下：急停撤力 */
        if (!estop_latched)
        {
            estop_latched = 1;
            rc_estop_only = 1u;
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            shared_cfg.mode = DM_MODE_STOP;
            shared_req_flags |= DM_REQ_MODE_CHANGED;
            __set_PRIMASK(pm);
            stat_reply_pending = 1;
        }
        rc_override_mode = 0;
        rc_target_vel_rad_s = 0.0f;
    }
    else if (switch_is_up(stable_sw))
    {
        /* 右拨杆上：遥控器右摇杆控制位置平滑转动 */
        if (prev_sw != RC_SW_UP && !estop_latched && ctrl_fault == DM_FAULT_NONE)
        {
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            shared_cfg.mode = DM_MODE_POS_HOLD;
            shared_req_flags |= DM_REQ_MODE_CHANGED;
            __set_PRIMASK(pm);
            stat_reply_pending = 1;
        }
        rc_override_mode = 1;
        float stick = (float)dm_rc->rc.rocker_r_ / 660.0f;
        if (fabsf(stick) < 0.05f)
            stick = 0.0f;
        rc_target_vel_rad_s = ClampF(stick, -1.0f, 1.0f) * 2.0f;
    }
    else
    {
        /* 右拨杆中：切出遥控档时锁死当前实际位置，避免回跳旧目标 0° */
        if (prev_sw == RC_SW_UP)
        {
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            shared_cfg.hold_target_deg = shared_telem.actual_pos_deg;
            rc_override_mode = 0;
            rc_target_vel_rad_s = 0.0f;
            __set_PRIMASK(pm);
            stat_reply_pending = 1;
        }
        else
        {
            rc_override_mode = 0;
            rc_target_vel_rad_s = 0.0f;
        }

        /* 从遥控急停拨回中位时自动清遥控急停锁存，保持 DM_MODE_STOP 安全原地待机 */
        if (prev_sw == RC_SW_DOWN && rc_estop_only && ctrl_fault == DM_FAULT_ESTOP)
        {
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            estop_latched = 0;
            rc_estop_only = 0u;
            shared_cfg.mode = DM_MODE_STOP;
            shared_req_flags |= (DM_REQ_CLEAR_FAULT | DM_REQ_MODE_CHANGED);
            __set_PRIMASK(pm);
            stat_reply_pending = 1;
        }
    }
#endif
}

static char *AppendStr(char *p, char *end, const char *s)
{
    while (*s && p < end)
        *p++ = *s++;
    return p;
}

static char *AppendU32(char *p, char *end, uint32_t v)
{
    char tmp[12];
    int n = 0;
    do
    {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    } while (v > 0u);
    while (n > 0 && p < end)
        *p++ = tmp[--n];
    return p;
}

/* 兼容 --specs=nano.specs（不依赖 -u _printf_float）的轻量定点浮点格式化 */
static char *AppendFixed(char *p, char *end, float val, uint8_t dec)
{
    if (!isfinite(val))
        return AppendStr(p, end, "0");
    if (val < 0.0f)
    {
        if (p < end)
            *p++ = '-';
        val = -val;
    }
    uint32_t scale = 1u;
    for (uint8_t i = 0; i < dec; ++i)
        scale *= 10u;
    uint32_t scaled = (uint32_t)llroundf(val * (float)scale);
    uint32_t ip = scaled / scale;
    uint32_t fp = scaled % scale;
    p = AppendU32(p, end, ip);
    if (dec > 0u)
    {
        if (p < end)
            *p++ = '.';
        uint32_t div = scale / 10u;
        while (div > 0u && p < end)
        {
            *p++ = (char)('0' + (fp / div) % 10u);
            div /= 10u;
        }
    }
    return p;
}

static char *AppendKVFixed(char *p, char *end, const char *key, float val, uint8_t dec)
{
    p = AppendStr(p, end, key);
    return AppendFixed(p, end, val, dec);
}

static void SendUartTelemetryOrStat(void)
{
    if (dm_uart == NULL || !USARTIsReady(dm_uart))
        return;

    DM_Telemetry_s t;
    DM_Params_s cfg;
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    t = shared_telem;
    cfg = shared_cfg;
    __set_PRIMASK(pm);

    char *p = tx_dma_buf;
    char *end = tx_dma_buf + sizeof(tx_dma_buf) - 2u;

    if (ack_pending)
    {
        ack_pending = 0;
        p = AppendStr(p, end, ack_is_err ? "@DM ERR msg=" : "@DM ACK msg=");
        p = AppendStr(p, end, ack_msg_buf);
        *p++ = '\n';
        USARTSend(dm_uart, (uint8_t *)tx_dma_buf, (uint16_t)(p - tx_dma_buf), USART_TRANSFER_DMA);
        return;
    }

    if (stat_reply_pending)
    {
        stat_reply_pending = 0;
        p = AppendStr(p, end, "@DM STAT mode=");
        p = AppendU32(p, end, t.mode);
        p = AppendStr(p, end, " en=");
        p = AppendU32(p, end, t.enabled);
        p = AppendStr(p, end, " fault=");
        p = AppendU32(p, end, t.fault);
        p = AppendStr(p, end, " online=");
        p = AppendU32(p, end, t.online);
        p = AppendStr(p, end, " rc=");
        p = AppendU32(p, end, t.rc_active);
        p = AppendKVFixed(p, end, " vkp=", cfg.vel_kp, 3);
        p = AppendKVFixed(p, end, " vki=", cfg.vel_ki, 3);
        p = AppendKVFixed(p, end, " vkd=", cfg.vel_kd, 3);
        p = AppendKVFixed(p, end, " pkp=", cfg.pos_kp, 3);
        p = AppendKVFixed(p, end, " pki=", cfg.pos_ki, 3);
        p = AppendKVFixed(p, end, " pkd=", cfg.pos_kd, 3);
        p = AppendKVFixed(p, end, " vlim=", cfg.vel_limit, 2);
        p = AppendKVFixed(p, end, " ilim=", cfg.cur_limit_a, 2);
        p = AppendKVFixed(p, end, " vamp=", cfg.vel_amp, 2);
        p = AppendKVFixed(p, end, " vfreq=", cfg.vel_freq, 2);
        p = AppendKVFixed(p, end, " pamp=", cfg.pos_amp_deg, 1);
        p = AppendKVFixed(p, end, " pfreq=", cfg.pos_freq, 2);
        p = AppendKVFixed(p, end, " tpos=", cfg.hold_target_deg, 1);
        p = AppendKVFixed(p, end, " vff=", cfg.vel_ff, 2);
        *p++ = '\n';
        USARTSend(dm_uart, (uint8_t *)tx_dma_buf, (uint16_t)(p - tx_dma_buf), USART_TRANSFER_DMA);
        return;
    }

    /* 8 通道 FireWater：
     * CH1 目标位置(deg), CH2 实际位置(deg), CH3 目标速度(rad/s), CH4 实际速度(rad/s),
     * CH5 电流指令(A),   CH6 实际电流(A),   CH7 位置误差(deg),   CH8 转子温度(°C) */
    p = AppendFixed(p, end, t.target_pos_deg, 2);
    *p++ = ',';
    p = AppendFixed(p, end, t.actual_pos_deg, 2);
    *p++ = ',';
    p = AppendFixed(p, end, t.target_vel_rads, 3);
    *p++ = ',';
    p = AppendFixed(p, end, t.actual_vel_rads, 3);
    *p++ = ',';
    p = AppendFixed(p, end, t.cmd_current_a, 3);
    *p++ = ',';
    p = AppendFixed(p, end, t.actual_current_a, 3);
    *p++ = ',';
    p = AppendFixed(p, end, t.pos_err_deg, 2);
    *p++ = ',';
    p = AppendFixed(p, end, t.temp_rotor_c, 1);
    *p++ = '\n';
    USARTSend(dm_uart, (uint8_t *)tx_dma_buf, (uint16_t)(p - tx_dma_buf), USART_TRANSFER_DMA);
}

void DM4310DemoTask(void)
{
    static uint8_t div_50hz = 0;
    static uint8_t div_1hz = 0;

    /* 1. 串口命令解析（同时路由 @TB 与 @DM） */
    PollUartCommands();

    /* TUNEBENCH 2.9.6 辨识模式：暂停 8 通道 @DM 遥测，由 tb_bench_poll 独占串口与按键 */
    if (tb_mode_active)
    {
        float now_s = DWT_GetTimeline_s();
        if (BoardKeyPressed() && (now_s - tb_last_key_s > 0.4f))
        {
            tb_last_key_s = now_s;
            TbBenchState st = tb_bench_state(&dm_tb_bench);
            if (st == TB_STATE_ARMED)
            {
                tb_bench_confirm_button(&dm_tb_bench);
                LOGINFO("[dm4310] board key pressed -> TB CONFIRM START");
            }
            else if (st == TB_STATE_RUNNING)
            {
                tb_bench_estop(&dm_tb_bench, "KEY_ESTOP");
                LOGWARNING("[dm4310] board key pressed -> TB ESTOP");
            }
        }
        tb_bench_poll(&dm_tb_bench);
        return;
    }

    /* 2. 板载按键 (PA15) 一键急停 */
    float now_s = DWT_GetTimeline_s();
    if (BoardKeyPressed() && (now_s - tb_last_key_s > 0.4f))
    {
        tb_last_key_s = now_s;
        estop_latched = 1;
        rc_estop_only = 0u;
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_cfg.mode = DM_MODE_STOP;
        shared_req_flags |= DM_REQ_MODE_CHANGED;
        __set_PRIMASK(pm);
        QueueAck(0, "KEY_ESTOP");
        LOGWARNING("[dm4310] board key pressed -> ESTOP");
    }

    /* 3. 遥控器状态检查（可选） */
    UpdateRemoteControl();

    /* 4. 50Hz 非阻塞 DMA 上行遥测，每 1s 附带一次状态同步 */
    if (++div_1hz >= 100u)
    {
        div_1hz = 0;
        stat_reply_pending = 1;

        DM_Telemetry_s t;
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        t = shared_telem;
        __set_PRIMASK(pm);
        LOGINFO("[dm4310] m=%u on=%u flt=%u pos=%d/%d(x10) vel=%d/%d(x100) i=%d/%d(mA) T=%dC",
                (unsigned)t.mode, (unsigned)t.online, (unsigned)t.fault,
                (int)(t.target_pos_deg * 10.0f), (int)(t.actual_pos_deg * 10.0f),
                (int)(t.target_vel_rads * 100.0f), (int)(t.actual_vel_rads * 100.0f),
                (int)(t.cmd_current_a * 1000.0f), (int)(t.actual_current_a * 1000.0f),
                (int)t.temp_rotor_c);
    }

    if (++div_50hz >= 2u)
    {
        div_50hz = 0;
        SendUartTelemetryOrStat();
    }
}

#endif /* DEMO_DM4310_1TO4_ENABLE */
