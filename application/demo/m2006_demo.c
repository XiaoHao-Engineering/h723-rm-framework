/**
 * @file m2006_demo.c
 * @brief DJI M2006 (C610 电调, CAN1 ID=3, 36:1 减速比) 1 kHz 辨识与双环慢速位控 Demo
 *
 * 架构与安全设计：
 *   1. 控制律全部运行在 1 kHz StartMOTORTASK (通过 DJIMotorRegisterOutputHook)，
 *      且 DJIMotorControl 是唯一的 0x200 发送者，串口/按键/遥控只在 100 Hz 任务置原子标志。
 *   2. 电机按 OPEN_LOOP 注册到 dji_motor 模块，避免模块内置 PID 与本 Demo 双重计算；
 *      停机/故障/离线时同时将 current_cmd 清零并调用 DJIMotorStop()，确保 CAN 发送槽位显式发 0。
 *   3. 所有控制量与遥测统一换算到【输出轴】(36:1 减速比)：
 *      - @TB 协议：drive ∈ [-1, 1] (1.0 = 10.0 A = 10000 counts), speed(输出轴 rpm), pos(输出轴 deg), current(A)
 *      - @DM/示波：内部 SI 单位 (rad, rad/s, A, s)，串口入口/遥测位置以 deg 交互。
 *   4. 上电默认停机撤力 (MODE=0)；任何模式下按 PA15 或遥控右拨杆下均立即触发硬件急停撤力。
 */

#include "m2006_demo.h"

#if DEMO_M2006_TB_ENABLE

#include "dji_motor.h"
#include "bsp_board.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "bsp_usart.h"
#include "cmsis_os2.h"
#include "daemon.h"
#include "tb_bench.h"

#if M2006_DEMO_RC_ENABLE
#include "remote_control.h"
#endif

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define M2006_TWO_PI        6.283185307179586f
#define M2006_DEG_TO_RAD    0.017453292519943295f
#define M2006_RAD_TO_DEG    57.29577951308232f
#define M2006_DT_S          0.001f /* 严格 1 kHz 控制周期 */
#define M2006_APS_TO_OUTRPM (1.0f / (6.0f * M2006_GEAR_RATIO)) /* 1 / 216 */

typedef enum
{
    M2006_MODE_STOP = 0,
    M2006_MODE_VEL_SINE = 1,
    M2006_MODE_POS_SINE = 2,
    M2006_MODE_POS_HOLD = 3,
} M2006_DemoMode_e;

typedef enum
{
    M2006_FAULT_NONE = 0,
    M2006_FAULT_OFFLINE = 1,
    M2006_FAULT_OVERSPEED = 2,
    M2006_FAULT_OVERCURR = 3,
    M2006_FAULT_OVERERR = 4,
    M2006_FAULT_ESTOP = 5,
    M2006_FAULT_NAN = 6,
} M2006_DemoFault_e;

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
    float fric_ff_a;
} M2006_Params_s;

typedef struct
{
    float target_pos_deg;
    float actual_pos_deg;
    float target_vel_rads;
    float actual_vel_rads;
    float cmd_current_a;
    float actual_current_a;
    float pos_err_deg;
    float temp_c;
    uint8_t mode;
    uint8_t enabled;
    uint8_t fault;
    uint8_t online;
    uint8_t rc_active;
} M2006_Telemetry_s;

/* 命令同步标志位 */
#define M2006_REQ_MODE_CHANGED  (1u << 0)
#define M2006_REQ_VPID_CHANGED  (1u << 1)
#define M2006_REQ_ZERO_POS      (1u << 2)
#define M2006_REQ_CLEAR_FAULT   (1u << 3)

static DJIMotorInstance *m2006_motor = NULL;
static USARTInstance *m2006_uart = NULL;
#if M2006_DEMO_RC_ENABLE
static RC_ctrl_t *m2006_rc = NULL;
#endif

/* 共享配置（短临界区保护） */
static M2006_Params_s shared_cfg;
static volatile uint32_t shared_req_flags = 0u;
static volatile uint8_t estop_latched = 0u;
static volatile uint8_t rc_estop_only = 0u;
static volatile uint8_t rc_switch_down_estop = 0u;
static volatile uint8_t rc_override_mode = 0u;
static volatile float rc_target_vel_rad_s = 0.0f;

/* 1 kHz 控制任务私有状态 */
static M2006_Params_s ctrl_cfg;
static uint8_t ctrl_ready = 0u;
static uint8_t online_stable_cnt = 0u;
static uint8_t ctrl_fault = M2006_FAULT_NONE;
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
static float vel_sine_ref_pos_rad = 0.0f;

/* 遥测快照（短临界区保护） */
static M2006_Telemetry_s shared_telem;

/* USART1 DMA+IDLE 环形接收缓冲（ISR 写 head，RobotTask 读 tail） */
#define M2006_RX_RING_SIZE 512u
static uint8_t rx_ring[M2006_RX_RING_SIZE];
static volatile uint16_t rx_head = 0u;
static volatile uint16_t rx_tail = 0u;
static char cmd_line[256];
static uint16_t cmd_len = 0u;
static uint8_t cmd_overflow = 0u;

/* USART1 DMA 发送缓冲（放入非 Cache AXI SRAM） */
static char tx_dma_buf[256] DMA_BUFFER;
static volatile uint8_t stat_reply_pending = 0u;
static char ack_msg_buf[48];
static volatile uint8_t ack_pending = 0u;
static volatile uint8_t ack_is_err = 0u;

/* TUNEBENCH 1 kHz 自动激励辨识引擎（~96 KB 放入 RAM_D1 的 .dma_buffer） */
static TbBench m2006_tb_bench DMA_BUFFER;
static volatile uint8_t tb_mode_active = 0u;
static uint8_t tb_was_active = 0u;
static float tb_pos_zero_deg = 0.0f;
static uint8_t tb_zero_inited = 0u;
static uint8_t key_prev_pressed = 0u;
static float tb_last_confirm_key_s = -1.0f;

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

/* 原子读取 DJI M2006 反馈快照，防止与 FDCAN RX ISR 发生多字段撕裂 */
static uint8_t ReadMotorSnapshot(DJI_Motor_Measure_s *out_meas)
{
    if (m2006_motor == NULL || out_meas == NULL)
        return 0u;

    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    *out_meas = m2006_motor->measure;
    uint8_t online = (m2006_motor->daemon != NULL && DaemonIsOnline(m2006_motor->daemon)) ? 1u : 0u;
    __set_PRIMASK(pm);
    return online;
}

/* 安全写入 C610 电流指令（counts），0 或非有限数时显式置 MOTOR_STOP */
static float ApplyCurrentCountsSafe(float current_a, float max_abs_a)
{
    if (m2006_motor == NULL)
        return 0.0f;

    if (!isfinite(current_a) || !isfinite(max_abs_a) || max_abs_a <= 0.0f || fabsf(current_a) < 1e-6f)
    {
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        m2006_motor->current_cmd = 0.0f;
        DJIMotorStop(m2006_motor);
        __set_PRIMASK(pm);
        return 0.0f;
    }

    float lim = ClampF(max_abs_a, 0.0f, M2006_HARD_CUR_LIMIT);
    float cur = ClampF(current_a, -lim, lim);
    /* 向零截断（而非四舍五入），确保 |actual_drive| <= |raw_u| 恒成立，满足上位机规划器一致性检查 */
    int32_t counts = (int32_t)(cur * M2006_COUNTS_PER_A);
    int32_t max_counts = (int32_t)(lim * M2006_COUNTS_PER_A);
    if (counts > max_counts)
        counts = max_counts;
    if (counts < -max_counts)
        counts = -max_counts;

    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    if (counts == 0)
    {
        m2006_motor->current_cmd = 0.0f;
        DJIMotorStop(m2006_motor);
    }
    else
    {
        m2006_motor->current_cmd = (float)counts;
        DJIMotorEnable(m2006_motor);
    }
    __set_PRIMASK(pm);

    return (float)counts * M2006_A_PER_COUNT;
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

/* ======================== TUNEBENCH @TB HAL 适配 ======================== */
static void TbReadSensors(TbSensorSample *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (m2006_motor == NULL)
    {
        out->motor_fault = 1u;
        return;
    }

    DJI_Motor_Measure_s meas;
    uint8_t online = ReadMotorSnapshot(&meas);
    float raw_out_deg = meas.total_angle / M2006_GEAR_RATIO;
    if (!tb_zero_inited && online && meas.ecd_inited)
    {
        tb_pos_zero_deg = raw_out_deg;
        tb_zero_inited = 1u;
    }

    float out_rpm = meas.speed_aps * M2006_APS_TO_OUTRPM;
    float cur_a = (float)meas.real_current * M2006_A_PER_COUNT;

    out->speed_rpm = out_rpm;
    out->current_A = cur_a;
    out->pos_deg = raw_out_deg - tb_pos_zero_deg;
    out->actual_drive = cur_a / M2006_KT_DRIVE_TO_A;
    out->motor_fault = (!online || !meas.ecd_inited || m2006_motor->runaway_latch != 0u) ? 1u : 0u;
}

static float TbApplyDrive(float drive_norm)
{
    /* 最终提交前复核统一急停门控，急停锁存期间绝不施力 */
    if (m2006_motor == NULL || estop_latched || rc_switch_down_estop ||
        !isfinite(drive_norm) || fabsf(drive_norm) < 1e-7f)
    {
        (void)ApplyCurrentCountsSafe(0.0f, 0.0f);
        return 0.0f;
    }

    float hard_u = TB_HARD_MAX_DRIVE;
    float hard_u_by_a = TB_HARD_MAX_CURRENT_A / M2006_KT_DRIVE_TO_A;
    if (hard_u_by_a < hard_u)
        hard_u = hard_u_by_a;

    float d = ClampF(drive_norm, -hard_u, hard_u);
    float applied_a = ApplyCurrentCountsSafe(d * M2006_KT_DRIVE_TO_A, TB_HARD_MAX_CURRENT_A);
    return applied_a / M2006_KT_DRIVE_TO_A;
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
    return (m2006_uart != NULL && USARTIsReady(m2006_uart)) ? 1 : 0;
}

static int TbUartTxSend(const char *data, size_t len)
{
    if (m2006_uart == NULL || data == NULL || len == 0u || len >= sizeof(tx_dma_buf))
        return -1;
    uint32_t t0 = HAL_GetTick();
    while (!USARTIsReady(m2006_uart))
    {
        if ((HAL_GetTick() - t0) >= 20u)
            return -1;
        osDelay(1);
    }
    memcpy(tx_dma_buf, data, len);
    USARTSend(m2006_uart, (uint8_t *)tx_dma_buf, (uint16_t)len, USART_TRANSFER_DMA);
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

/* ======================== USART1 双向命令解析 ======================== */
static void M2006UartRxCallback(void)
{
    if (m2006_uart == NULL)
        return;
    uint16_t n = m2006_uart->recv_len;
    if (n > m2006_uart->recv_buff_size)
        n = m2006_uart->recv_buff_size;

    uint16_t h = rx_head;
    for (uint16_t i = 0; i < n; ++i)
    {
        uint16_t next = (uint16_t)((h + 1u) % M2006_RX_RING_SIZE);
        if (next == rx_tail)
            break;
        rx_ring[h] = m2006_uart->recv_buff[i];
        h = next;
    }
    __DMB();
    rx_head = h;
}

static void QueueAck(uint8_t is_err, const char *msg)
{
    ack_is_err = is_err;
    snprintf(ack_msg_buf, sizeof(ack_msg_buf), "%s", msg ? msg : "ok");
    ack_pending = 1u;
    stat_reply_pending = 1u;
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
    while (*line && isspace((unsigned char)*line))
        line++;
    size_t len = strlen(line);
    while (len > 0 && isspace((unsigned char)line[len - 1]))
        line[--len] = '\0';
    if (len == 0)
        return;

    /* 优先路由 TUNEBENCH @TB 1 kHz 辨识与双环验收协议 */
    if (strncmp(line, "@TB", 3) == 0)
    {
        if (!tb_mode_active)
        {
            /* 切入 @TB 前把普通闭环强制切回 STOP 并原子刷新 @TB 角度基准，避免半更新撕裂 */
            DJI_Motor_Measure_s meas;
            uint8_t online = ReadMotorSnapshot(&meas);
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            shared_cfg.mode = M2006_MODE_STOP;
            shared_req_flags |= M2006_REQ_MODE_CHANGED;
            if (online && meas.ecd_inited)
            {
                tb_pos_zero_deg = meas.total_angle / M2006_GEAR_RATIO;
                tb_zero_inited = 1u;
            }
            tb_mode_active = 1u;
            __set_PRIMASK(pm);
        }
        tb_bench_rx_bytes(&m2006_tb_bench, (const uint8_t *)line, len);
        const uint8_t lf = '\n';
        tb_bench_rx_bytes(&m2006_tb_bench, &lf, 1u);
        tb_bench_poll(&m2006_tb_bench);
        return;
    }

    /* 兼容上位机实时示波在线调参面板的 @DM 协议行 */
    if (strncmp(line, "@DM", 3) != 0)
        return;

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

    /* @DM STOP 拥有全模式最高急停优先级：即使 @TB 正在运行/装填也立即急停撤力 */
    if (strcmp(cmd, "STOP") == 0)
    {
        estop_latched = 1u;
        rc_estop_only = 0u;
        if (tb_mode_active)
            tb_bench_estop(&m2006_tb_bench, "DM_STOP");
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_cfg.mode = M2006_MODE_STOP;
        shared_req_flags |= M2006_REQ_MODE_CHANGED;
        __set_PRIMASK(pm);
        (void)ApplyCurrentCountsSafe(0.0f, 0.0f);
        QueueAck(0u, "ESTOP");
        return;
    }

    /* 其余 @DM 命令仅在 @TB 处于 IDLE/FAULT 时允许切回普通模式 */
    TbBenchState tbs = tb_bench_state(&m2006_tb_bench);
    if (tbs != TB_STATE_IDLE && tbs != TB_STATE_FAULT)
        return;

    if (tb_mode_active)
    {
        /* 从 @TB 切回 @DM 时保持安全停机 */
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_cfg.mode = M2006_MODE_STOP;
        shared_req_flags |= M2006_REQ_MODE_CHANGED;
        tb_mode_active = 0u;
        __set_PRIMASK(pm);
    }

    if (strcmp(cmd, "PING") == 0)
    {
        stat_reply_pending = 1u;
        return;
    }

    if (strcmp(cmd, "CLEAR") == 0)
    {
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        estop_latched = 0u;
        rc_estop_only = 0u;
        shared_cfg.mode = M2006_MODE_STOP;
        shared_req_flags |= (M2006_REQ_CLEAR_FAULT | M2006_REQ_MODE_CHANGED);
        __set_PRIMASK(pm);
        QueueAck(0u, "CLEARED");
        return;
    }

    if (strcmp(cmd, "ZERO") == 0)
    {
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_req_flags |= M2006_REQ_ZERO_POS;
        shared_cfg.hold_target_deg = 0.0f;
        __set_PRIMASK(pm);
        QueueAck(0u, "ZEROED");
        return;
    }

    if (strcmp(cmd, "MODE") == 0 && argc >= 2)
    {
        float mf = 0.0f;
        if (!ParseFloatStrict(tokens[1], &mf))
        {
            QueueAck(1u, "BAD_MODE");
            return;
        }
        int m = (int)lroundf(mf);
        if (m < 0 || m > 3)
        {
            QueueAck(1u, "MODE_RANGE");
            return;
        }
        if (m != 0 && (estop_latched || ctrl_fault != M2006_FAULT_NONE))
        {
            QueueAck(1u, "FAULT_LATCHED");
            return;
        }
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_cfg.mode = (uint8_t)m;
        shared_req_flags |= M2006_REQ_MODE_CHANGED;
        __set_PRIMASK(pm);
        QueueAck(0u, "MODE_OK");
        return;
    }

    if (strcmp(cmd, "VPID") == 0 && argc >= 4)
    {
        float kp, ki, kd;
        if (!ParseFloatStrict(tokens[1], &kp) ||
            !ParseFloatStrict(tokens[2], &ki) ||
            !ParseFloatStrict(tokens[3], &kd))
        {
            QueueAck(1u, "BAD_VPID");
            return;
        }
        kp = ClampF(kp, 0.0f, 5.0f);
        ki = ClampF(ki, 0.0f, 30.0f);
        kd = ClampF(kd, 0.0f, 0.5f);
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_cfg.vel_kp = kp;
        shared_cfg.vel_ki = ki;
        shared_cfg.vel_kd = kd;
        shared_req_flags |= M2006_REQ_VPID_CHANGED;
        __set_PRIMASK(pm);
        QueueAck(0u, "VPID_OK");
        return;
    }

    if (strcmp(cmd, "PPID") == 0 && argc >= 5)
    {
        float kp, ki, kd, vlim;
        if (!ParseFloatStrict(tokens[1], &kp) ||
            !ParseFloatStrict(tokens[2], &ki) ||
            !ParseFloatStrict(tokens[3], &kd) ||
            !ParseFloatStrict(tokens[4], &vlim))
        {
            QueueAck(1u, "BAD_PPID");
            return;
        }
        kp = ClampF(kp, 0.0f, 30.0f);
        ki = ClampF(ki, 0.0f, 10.0f);
        kd = ClampF(kd, 0.0f, 2.0f);
        vlim = ClampF(vlim, 0.2f, 8.0f);
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_cfg.pos_kp = kp;
        shared_cfg.pos_ki = ki;
        shared_cfg.pos_kd = kd;
        shared_cfg.vel_limit = vlim;
        __set_PRIMASK(pm);
        QueueAck(0u, "PPID_OK");
        return;
    }

    if (strcmp(cmd, "VFF") == 0 && argc >= 2)
    {
        float vff;
        if (!ParseFloatStrict(tokens[1], &vff))
        {
            QueueAck(1u, "BAD_VFF");
            return;
        }
        vff = ClampF(vff, 0.0f, 1.2f);
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_cfg.vel_ff = vff;
        __set_PRIMASK(pm);
        QueueAck(0u, "VFF_OK");
        return;
    }

    if (strcmp(cmd, "FRIC") == 0 && argc >= 2)
    {
        float fric;
        if (!ParseFloatStrict(tokens[1], &fric))
        {
            QueueAck(1u, "BAD_FRIC");
            return;
        }
        fric = ClampF(fric, 0.0f, M2006_MAX_FRIC_FF_A);
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_cfg.fric_ff_a = fric;
        __set_PRIMASK(pm);
        QueueAck(0u, "FRIC_OK");
        return;
    }

    if (strcmp(cmd, "ILIM") == 0 && argc >= 2)
    {
        float ilim;
        if (!ParseFloatStrict(tokens[1], &ilim))
        {
            QueueAck(1u, "BAD_ILIM");
            return;
        }
        ilim = ClampF(ilim, 0.2f, M2006_HARD_CUR_LIMIT);
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_cfg.cur_limit_a = ilim;
        __set_PRIMASK(pm);
        QueueAck(0u, "ILIM_OK");
        return;
    }

    if (strcmp(cmd, "WAVE") == 0 && argc >= 3)
    {
        float amp, freq;
        if (!ParseFloatStrict(tokens[1], &amp) || !ParseFloatStrict(tokens[2], &freq))
        {
            QueueAck(1u, "BAD_WAVE");
            return;
        }
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        if (shared_cfg.mode == M2006_MODE_POS_SINE)
        {
            /* 慢速正弦联合限幅：限制峰值参考速度 <= 2.5 rad/s (约 23.9 rpm)，并平滑重建基准防瞬跳 */
            amp = ClampF(amp, 5.0f, 120.0f);
            freq = ClampF(freq, 0.05f, 0.40f);
            float max_freq = 2.5f / (amp * M2006_DEG_TO_RAD * M2006_TWO_PI);
            if (freq > max_freq)
                freq = ClampF(max_freq, 0.05f, 0.40f);
            shared_cfg.pos_amp_deg = amp;
            shared_cfg.pos_freq = freq;
        }
        else
        {
            shared_cfg.vel_amp = ClampF(amp, 0.2f, 3.0f);
            shared_cfg.vel_freq = ClampF(freq, 0.05f, 0.50f);
        }
        shared_req_flags |= M2006_REQ_MODE_CHANGED;
        __set_PRIMASK(pm);
        QueueAck(0u, "WAVE_OK");
        return;
    }

    if (strcmp(cmd, "TARGET") == 0 && argc >= 2)
    {
        float deg;
        if (!ParseFloatStrict(tokens[1], &deg))
        {
            QueueAck(1u, "BAD_TARGET");
            return;
        }
        deg = ClampF(deg, -720.0f, 720.0f);
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        shared_cfg.hold_target_deg = deg;
        __set_PRIMASK(pm);
        QueueAck(0u, "TARGET_OK");
        return;
    }

    QueueAck(1u, "UNKNOWN_CMD");
}

static void PollUartCommands(void)
{
    while (rx_tail != rx_head)
    {
        uint8_t ch = rx_ring[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1u) % M2006_RX_RING_SIZE);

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
            cmd_len = 0u;
            cmd_overflow = 0u;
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
            cmd_len = 0u;
            cmd_overflow = 1u;
        }
    }
}

/* ======================== 1 kHz 核心控制钩子 ======================== */
static void M2006DemoControlHook(void)
{
    if (m2006_motor == NULL)
        return;

    /* 1. 原子读取反馈快照 */
    DJI_Motor_Measure_s meas;
    uint8_t online = ReadMotorSnapshot(&meas);

    /* 2. TUNEBENCH @TB 1 kHz 辨识/验收模式独占电机控制权 */
    if (tb_mode_active)
    {
        if (!tb_was_active)
        {
            /* 刚切入 @TB 时清理普通闭环状态、显式发一帧零电流后立即返回 */
            vel_integ_a = 0.0f;
            pos_integ_rads = 0.0f;
            last_current_a = 0.0f;
            soft_time_s = 0.0f;
            ramp_vel_rads = 0.0f;
            (void)ApplyCurrentCountsSafe(0.0f, 0.0f);
            tb_was_active = 1u;
            return;
        }
        /* 统一急停门控：任何来源的急停锁存或遥控下位均在 1 kHz 实时层硬拦截并撤力 */
        if (rc_switch_down_estop || estop_latched)
        {
            TbBenchState st = tb_bench_state(&m2006_tb_bench);
            if (st == TB_STATE_RUNNING || st == TB_STATE_ARMED || st == TB_STATE_CONFIGURING)
                tb_bench_estop(&m2006_tb_bench, rc_switch_down_estop ? "RC_ESTOP" : "ESTOP_LATCHED");
            (void)ApplyCurrentCountsSafe(0.0f, 0.0f);
            return;
        }
        tb_bench_tick_1khz(&m2006_tb_bench);
        return;
    }
    if (tb_was_active)
    {
        /* 刚从 @TB 退出时确保至少完整发一帧零电流并复位控制状态 */
        tb_was_active = 0u;
        ctrl_ready = 0u;
        (void)ApplyCurrentCountsSafe(0.0f, 0.0f);
        return;
    }

    M2006_Params_s next_cfg;
    uint32_t req = 0u;
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    next_cfg = shared_cfg;
    req = shared_req_flags;
    shared_req_flags = 0u;
    __set_PRIMASK(pm);

    /* 全部换算到输出轴 (36:1 减速比) */
    const float raw_pos_rad = (meas.total_angle / M2006_GEAR_RATIO) * M2006_DEG_TO_RAD;
    const float raw_omega_rads = (meas.speed_aps / M2006_GEAR_RATIO) * M2006_DEG_TO_RAD;
    const float actual_current_a = (float)meas.real_current * M2006_A_PER_COUNT;
    float actual_pos_rad = raw_pos_rad - pos_zero_rad;

    /* 3. 处理归零与清故障请求 */
    if (req & M2006_REQ_CLEAR_FAULT)
    {
        ctrl_fault = M2006_FAULT_NONE;
        DJIMotorClearFault(m2006_motor);
        ResetControllerState(actual_pos_rad, raw_omega_rads);
    }
    if (req & M2006_REQ_ZERO_POS)
    {
        pos_zero_rad = raw_pos_rad;
        actual_pos_rad = 0.0f;
        pos_center_rad = 0.0f;
        pos_ramp_rad = 0.0f;
        vel_sine_ref_pos_rad = 0.0f;
    }

    /* 4. 离线 / 首帧基准建立检查（运行中离线锁存 OFFLINE 并强制切 STOP，恢复后需 CLEAR） */
    if (!online || !meas.ecd_inited)
    {
        if (ctrl_ready && ctrl_cfg.mode != M2006_MODE_STOP)
        {
            ctrl_fault = M2006_FAULT_OFFLINE;
            pm = __get_PRIMASK();
            __disable_irq();
            shared_cfg.mode = M2006_MODE_STOP;
            __set_PRIMASK(pm);
            ctrl_cfg.mode = M2006_MODE_STOP;
            next_cfg.mode = M2006_MODE_STOP;
        }
        online_stable_cnt = 0u;
        ctrl_ready = 0u;
        vel_integ_a = 0.0f;
        pos_integ_rads = 0.0f;
        last_current_a = 0.0f;
        (void)ApplyCurrentCountsSafe(0.0f, 0.0f);

        M2006_Telemetry_s snap = {
            .target_pos_deg = 0.0f,
            .actual_pos_deg = actual_pos_rad * M2006_RAD_TO_DEG,
            .target_vel_rads = 0.0f,
            .actual_vel_rads = raw_omega_rads,
            .cmd_current_a = 0.0f,
            .actual_current_a = actual_current_a,
            .pos_err_deg = 0.0f,
            .temp_c = (float)meas.temperature,
            .mode = next_cfg.mode,
            .enabled = 0u,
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

    if (online_stable_cnt < 10u)
    {
        online_stable_cnt++;
        (void)ApplyCurrentCountsSafe(0.0f, 0.0f);
        return;
    }

    if (!ctrl_ready)
    {
        pos_zero_rad = raw_pos_rad;
        actual_pos_rad = 0.0f;
        ctrl_cfg = next_cfg;
        ResetControllerState(0.0f, raw_omega_rads);
        ctrl_ready = 1u;
        LOGINFO("[m2006] CAN1 ID=%u online! zero established, mode=%u (0=STOP safe)",
                (unsigned)M2006_DEMO_ID, (unsigned)ctrl_cfg.mode);
    }

    /* 5. 速度反馈一阶低通滤波 (fc = 35 Hz) */
    const float rc_lpf = 1.0f / (M2006_TWO_PI * M2006_VEL_LPF_HZ);
    const float alpha_v = M2006_DT_S / (rc_lpf + M2006_DT_S);
    prev_omega_filt = omega_filt_rads;
    omega_filt_rads += alpha_v * (raw_omega_rads - omega_filt_rads);

    /* 6. 实时安全检查：急停 / 超速 / 过流 */
    if (estop_latched)
        ctrl_fault = M2006_FAULT_ESTOP;
    else if (fabsf(raw_omega_rads) > M2006_MAX_OMEGA_RAD_S)
        ctrl_fault = M2006_FAULT_OVERSPEED;
    else if (fabsf(actual_current_a) > (M2006_HARD_CUR_LIMIT + 0.5f))
        ctrl_fault = M2006_FAULT_OVERCURR;

    /* 7. 模式无扰切换 & 在线改参无扰反算 */
    uint8_t prev_mode = ctrl_cfg.mode;
    uint8_t mode_changed = (uint8_t)((req & M2006_REQ_MODE_CHANGED) || (next_cfg.mode != prev_mode));
    uint8_t vpid_changed = (uint8_t)((req & M2006_REQ_VPID_CHANGED) != 0u);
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
        if (ctrl_cfg.mode == M2006_MODE_POS_HOLD)
        {
            pm = __get_PRIMASK();
            __disable_irq();
            shared_cfg.hold_target_deg = actual_pos_rad * M2006_RAD_TO_DEG;
            __set_PRIMASK(pm);
            ctrl_cfg.hold_target_deg = actual_pos_rad * M2006_RAD_TO_DEG;
        }
        float ilim = ClampF(ctrl_cfg.cur_limit_a, 0.2f, M2006_HARD_CUR_LIMIT);
        vel_integ_a = ClampF(last_current_a, -ilim, ilim);
    }

    /* 8. 急停 / 故障 / 停机：绕过斜率限幅直接归零撤力 */
    if (ctrl_fault != M2006_FAULT_NONE || ctrl_cfg.mode == M2006_MODE_STOP)
    {
        vel_integ_a = 0.0f;
        pos_integ_rads = 0.0f;
        ramp_vel_rads = 0.0f;
        last_current_a = 0.0f;
        soft_time_s = 0.0f;
        (void)ApplyCurrentCountsSafe(0.0f, 0.0f);

        M2006_Telemetry_s snap = {
            .target_pos_deg = actual_pos_rad * M2006_RAD_TO_DEG,
            .actual_pos_deg = actual_pos_rad * M2006_RAD_TO_DEG,
            .target_vel_rads = 0.0f,
            .actual_vel_rads = omega_filt_rads,
            .cmd_current_a = 0.0f,
            .actual_current_a = actual_current_a,
            .pos_err_deg = 0.0f,
            .temp_c = (float)meas.temperature,
            .mode = ctrl_cfg.mode,
            .enabled = 0u,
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

    /* 9. 软启动包络 */
    soft_time_s += M2006_DT_S;
    const float soft = SmoothStep01(soft_time_s / M2006_SOFT_START_S);
    const float i_lim_cfg = ClampF(ctrl_cfg.cur_limit_a, 0.2f, M2006_HARD_CUR_LIMIT);

    float target_pos_rad = actual_pos_rad;
    float target_vel_rads = 0.0f;
    float target_vel_ff = 0.0f;
    float pos_err_rad = 0.0f;

    /* 10. 按模式生成平滑参考轨迹与外环位置控制 */
    if (ctrl_cfg.mode == M2006_MODE_VEL_SINE)
    {
        wave_phase += ctrl_cfg.vel_freq * M2006_DT_S;
        if (wave_phase >= 1.0f)
            wave_phase -= 1.0f;

        target_vel_rads = (ctrl_cfg.vel_amp * soft) * sinf(M2006_TWO_PI * wave_phase);
        vel_sine_ref_pos_rad += target_vel_rads * M2006_DT_S;
        target_pos_rad = vel_sine_ref_pos_rad;
        pos_err_rad = target_pos_rad - actual_pos_rad;
    }
    else
    {
        if (ctrl_cfg.mode == M2006_MODE_POS_SINE)
        {
            wave_phase += ctrl_cfg.pos_freq * M2006_DT_S;
            if (wave_phase >= 1.0f)
                wave_phase -= 1.0f;
            float k_soft = ClampF(soft_time_s / M2006_SOFT_START_S, 0.0f, 1.0f);
            float soft_dot = SmoothStepDot01(k_soft, M2006_SOFT_START_S);
            float a0 = ctrl_cfg.pos_amp_deg * M2006_DEG_TO_RAD;
            float amp_rad = a0 * soft;
            float ang = M2006_TWO_PI * wave_phase;
            target_pos_rad = pos_center_rad + amp_rad * sinf(ang);
            /* 零噪声解析速度前馈（含软启动包络导数，起步平滑无滞后） */
            target_vel_ff = a0 * soft_dot * sinf(ang) + amp_rad * (M2006_TWO_PI * ctrl_cfg.pos_freq) * cosf(ang);
        }
        else /* M2006_MODE_POS_HOLD / 遥控（带平滑加减速） */
        {
            const float max_acc = M2006_RC_ACC_RAD_S2;
            const float max_dv = max_acc * M2006_DT_S;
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

                pos_ramp_rad += ramp_vel_rads * M2006_DT_S;
                const float pos_lim = 6.0f * M2006_TWO_PI;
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
                float goal_rad = ctrl_cfg.hold_target_deg * M2006_DEG_TO_RAD;
                float dist = goal_rad - pos_ramp_rad;
                float abs_d = fabsf(dist);
                float v_des = 0.0f;
                if (abs_d >= 0.002f)
                {
                    float sign = (dist > 0.0f) ? 1.0f : -1.0f;
                    v_des = ClampF(sign * sqrtf(2.0f * max_acc * abs_d),
                                   -M2006_TARGET_SLEW_RADS, M2006_TARGET_SLEW_RADS);
                }
                if (v_des > ramp_vel_rads + max_dv)
                    ramp_vel_rads += max_dv;
                else if (v_des < ramp_vel_rads - max_dv)
                    ramp_vel_rads -= max_dv;
                else
                    ramp_vel_rads = v_des;

                float next_pos = pos_ramp_rad + ramp_vel_rads * M2006_DT_S;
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
                target_vel_ff = (pos_ramp_rad - prev_ramp) / M2006_DT_S;
            }
            target_pos_rad = pos_ramp_rad;
        }

        pos_err_rad = target_pos_rad - actual_pos_rad;

        /* 位置超差安全保护 */
        if (fabsf(pos_err_rad) > M2006_MAX_POS_ERR_RAD)
        {
            ctrl_fault = M2006_FAULT_OVERERR;
            vel_integ_a = 0.0f;
            pos_integ_rads = 0.0f;
            last_current_a = 0.0f;
            (void)ApplyCurrentCountsSafe(0.0f, 0.0f);
            M2006_Telemetry_s snap = {
                .target_pos_deg = target_pos_rad * M2006_RAD_TO_DEG,
                .actual_pos_deg = actual_pos_rad * M2006_RAD_TO_DEG,
                .target_vel_rads = 0.0f,
                .actual_vel_rads = omega_filt_rads,
                .cmd_current_a = 0.0f,
                .actual_current_a = actual_current_a,
                .pos_err_deg = pos_err_rad * M2006_RAD_TO_DEG,
                .temp_c = (float)meas.temperature,
                .mode = ctrl_cfg.mode,
                .enabled = 0u,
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

        /* 外环：位置环 (rad -> rad/s)，微分先行 + 解析速度前馈 + 反算抗饱和 */
        const float vlim = ClampF(ctrl_cfg.vel_limit, 0.2f, 8.0f);
        float pos_d = -ctrl_cfg.pos_kd * omega_filt_rads;
        float v_raw = ctrl_cfg.pos_kp * pos_err_rad + pos_integ_rads + pos_d + ctrl_cfg.vel_ff * target_vel_ff;
        float v_sat = ClampF(v_raw, -vlim, vlim);

        if (ctrl_cfg.pos_ki > 0.0f)
        {
            pos_integ_rads += (ctrl_cfg.pos_ki * pos_err_rad + 4.0f * (v_sat - v_raw)) * M2006_DT_S;
            pos_integ_rads = ClampF(pos_integ_rads, -vlim * 0.5f, vlim * 0.5f);
        }
        else
        {
            pos_integ_rads = 0.0f;
        }
        target_vel_rads = v_sat;
    }

    /* 11. 内环：速度环 PI (rad/s -> A) + 纯开环参考速度平滑库仑摩擦前馈 + 无扰改参 + 反算抗饱和 + 斜率限幅 */
    const float fric_ref_vel = (ctrl_cfg.mode == M2006_MODE_VEL_SINE) ? target_vel_rads : target_vel_ff;
    const float fric_amp = ClampF(ctrl_cfg.fric_ff_a, 0.0f, M2006_MAX_FRIC_FF_A);
    const float fric_ff_a = (fric_amp > 0.0f && fabsf(fric_ref_vel) > 1e-5f)
                            ? (fric_amp * soft * tanhf(fric_ref_vel / M2006_FRIC_FF_W0))
                            : 0.0f;

    const float vel_err = target_vel_rads - omega_filt_rads;
    if (vpid_changed)
    {
        vel_integ_a = ClampF(last_current_a - ctrl_cfg.vel_kp * vel_err - fric_ff_a, -i_lim_cfg, i_lim_cfg);
    }

    const float vel_d = -ctrl_cfg.vel_kd * (omega_filt_rads - prev_omega_filt) / M2006_DT_S;
    const float u0 = ctrl_cfg.vel_kp * vel_err + vel_integ_a + vel_d + fric_ff_a;

    const float dyn_lim = i_lim_cfg * (0.25f + 0.75f * soft);
    float us = ClampF(u0, -dyn_lim, dyn_lim);

    const float max_di = M2006_CUR_SLEW_A_S * M2006_DT_S;
    float u = ClampF(us, last_current_a - max_di, last_current_a + max_di);
    /* 软启动动态限流与静态限流双重钳位，确保动态限流优先于降流斜率 */
    u = ClampF(u, -dyn_lim, dyn_lim);
    u = ClampF(u, -i_lim_cfg, i_lim_cfg);

    if (!isfinite(u))
    {
        ctrl_fault = M2006_FAULT_NAN;
        u = 0.0f;
        vel_integ_a = 0.0f;
    }
    else
    {
        vel_integ_a += (ctrl_cfg.vel_ki * vel_err + M2006_ANTI_WINDUP_KAW * (u - u0)) * M2006_DT_S;
        vel_integ_a = ClampF(vel_integ_a, -i_lim_cfg, i_lim_cfg);
    }

    /* 12. 最终提交前再次核查原子急停 */
    if (estop_latched || ctrl_fault != M2006_FAULT_NONE)
    {
        u = 0.0f;
        vel_integ_a = 0.0f;
    }

    last_current_a = ApplyCurrentCountsSafe(u, i_lim_cfg);

    /* 13. 发布无撕裂遥测快照给 100 Hz 任务 */
    M2006_Telemetry_s snap = {
        .target_pos_deg = target_pos_rad * M2006_RAD_TO_DEG,
        .actual_pos_deg = actual_pos_rad * M2006_RAD_TO_DEG,
        .target_vel_rads = target_vel_rads,
        .actual_vel_rads = omega_filt_rads,
        .cmd_current_a = last_current_a,
        .actual_current_a = actual_current_a,
        .pos_err_deg = pos_err_rad * M2006_RAD_TO_DEG,
        .temp_c = (float)meas.temperature,
        .mode = ctrl_cfg.mode,
        .enabled = 1u,
        .fault = ctrl_fault,
        .online = online,
        .rc_active = rc_override_mode,
    };
    pm = __get_PRIMASK();
    __disable_irq();
    shared_telem = snap;
    __set_PRIMASK(pm);
}

/* ======================== 初始化与 100 Hz 任务 ======================== */
void M2006DemoInit(void)
{
    memset(&shared_cfg, 0, sizeof(shared_cfg));
    shared_cfg.mode = M2006_INIT_MODE; /* 默认 0=停机撤力 */
    shared_cfg.vel_kp = M2006_INIT_VEL_KP;
    shared_cfg.vel_ki = M2006_INIT_VEL_KI;
    shared_cfg.vel_kd = M2006_INIT_VEL_KD;
    shared_cfg.pos_kp = M2006_INIT_POS_KP;
    shared_cfg.pos_ki = M2006_INIT_POS_KI;
    shared_cfg.pos_kd = M2006_INIT_POS_KD;
    shared_cfg.vel_limit = M2006_INIT_VEL_LIMIT;
    shared_cfg.vel_amp = M2006_INIT_VEL_AMP;
    shared_cfg.vel_freq = M2006_INIT_VEL_FREQ;
    shared_cfg.pos_amp_deg = M2006_INIT_POS_AMP_DEG;
    shared_cfg.pos_freq = M2006_INIT_POS_FREQ;
    shared_cfg.cur_limit_a = M2006_INIT_CUR_LIMIT;
    shared_cfg.hold_target_deg = 0.0f;
    shared_cfg.vel_ff = M2006_INIT_VEL_FF;
    shared_cfg.fric_ff_a = M2006_INIT_FRIC_FF_A;
    ctrl_cfg = shared_cfg;

    estop_latched = 0u;
    rc_estop_only = 0u;
    rc_switch_down_estop = 0u;
    ramp_vel_rads = 0.0f;
    ctrl_fault = M2006_FAULT_NONE;
    ctrl_ready = 0u;
    online_stable_cnt = 0u;

    /* 注册 CAN1 ID=3 的 M2006（OPEN_LOOP，由 1 kHz 钩子直接输出安全限幅后的电流 counts） */
    Motor_Init_Config_s mcfg = {
        .motor_type = M2006,
        .can_init_config = {
            .can_handle = M2006_DEMO_CAN,
            .tx_id = M2006_DEMO_ID,
            .rx_id = 0, /* DJIMotorInit 自动算成 0x200 + ID = 0x203 */
            .nominal_bitrate = 1000000,
        },
        .controller_setting_init_config = {
            .outer_loop_type = OPEN_LOOP,
            .close_loop_type = OPEN_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .feedforward_flag = FEEDFORWARD_NONE,
        },
        .controller_param_init_config = {
            .current_PID = {.Improve = PID_IMPROVE_NONE, .MaxOut = M2006_HARD_CUR_LIMIT * M2006_COUNTS_PER_A},
            .speed_PID = {.Improve = PID_IMPROVE_NONE, .MaxOut = M2006_HARD_CUR_LIMIT * M2006_COUNTS_PER_A},
            .angle_PID = {.Improve = PID_IMPROVE_NONE, .MaxOut = M2006_HARD_CUR_LIMIT * M2006_COUNTS_PER_A},
        },
    };
    m2006_motor = DJIMotorInit(&mcfg);
    if (m2006_motor != NULL)
    {
        DJIMotorStop(m2006_motor);
        DJIMotorRegisterOutputHook(M2006DemoControlHook);
    }

    /* 注册 USART1 DMA+IDLE 双向调参串口 (115200 8N1) */
    USART_Init_Config_s ucfg = {
        .recv_buff_size = 256,
        .usart_handle = M2006_DEMO_UART,
        .module_callback = M2006UartRxCallback,
    };
    m2006_uart = USARTRegister(&ucfg);

#if M2006_DEMO_RC_ENABLE
    m2006_rc = RemoteControlInit(BOARD_UART5);
#endif

    tb_mode_active = 0u;
    tb_was_active = 0u;
    tb_pos_zero_deg = 0.0f;
    tb_zero_inited = 0u;
    key_prev_pressed = 0u;
    tb_last_confirm_key_s = -1.0f;
    tb_bench_init(&m2006_tb_bench, &tb_hal);

    stat_reply_pending = 1u;
    LOGINFO("[m2006] demo init done: CAN1 ID=%u (36:1 output-axis), USART1 115200 FireWater+@DM+@TB",
            (unsigned)M2006_DEMO_ID);
}

static void UpdateRemoteControl(void)
{
#if M2006_DEMO_RC_ENABLE
    static uint8_t stable_sw = 0u;
    static uint8_t cand_sw = 0u;
    static uint8_t cand_cnt = 0u;

    if (m2006_rc == NULL || !RemoteControlIsOnline())
    {
        /* 若是在遥控主动控位接管期间掉线，立即切 STOP 并锁存急停，绝不回跳旧 hold_target_deg */
        if (rc_override_mode)
        {
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            shared_cfg.hold_target_deg = shared_telem.actual_pos_deg;
            shared_cfg.mode = M2006_MODE_STOP;
            shared_req_flags |= M2006_REQ_MODE_CHANGED;
            estop_latched = 1u;
            rc_estop_only = 0u;
            rc_override_mode = 0u;
            rc_target_vel_rad_s = 0.0f;
            __set_PRIMASK(pm);
            (void)ApplyCurrentCountsSafe(0.0f, 0.0f);
            stat_reply_pending = 1u;
            LOGWARNING("[m2006] RC lost during active override -> ESTOP");
        }
        rc_switch_down_estop = 0u;
        rc_override_mode = 0u;
        rc_target_vel_rad_s = 0.0f;
        stable_sw = 0u;
        cand_sw = 0u;
        cand_cnt = 0u;
        return;
    }

    uint8_t raw_sw = m2006_rc->rc.switch_right;

    /* 急停零延迟：右拨杆下首帧即刻锁存急停撤力，仅解除急停/切其他档位时做 3 拍消抖 */
    if (switch_is_down(raw_sw))
    {
        stable_sw = raw_sw;
        cand_sw = raw_sw;
        cand_cnt = 3u;
        rc_switch_down_estop = 1u;
        if (tb_mode_active)
        {
            TbBenchState st = tb_bench_state(&m2006_tb_bench);
            if (st == TB_STATE_RUNNING || st == TB_STATE_ARMED || st == TB_STATE_CONFIGURING)
            {
                tb_bench_estop(&m2006_tb_bench, "RC_ESTOP");
                LOGWARNING("[m2006] RC switch down -> TB ESTOP");
            }
        }
        if (!estop_latched)
        {
            estop_latched = 1u;
            rc_estop_only = 1u;
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            shared_cfg.mode = M2006_MODE_STOP;
            shared_req_flags |= M2006_REQ_MODE_CHANGED;
            __set_PRIMASK(pm);
            stat_reply_pending = 1u;
        }
        (void)ApplyCurrentCountsSafe(0.0f, 0.0f);
        rc_override_mode = 0u;
        rc_target_vel_rad_s = 0.0f;
        return;
    }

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

    if (tb_mode_active)
    {
        /* @TB 辨识模式下，遥控器非下位仅在由下位回中时清除遥控专属急停锁存 */
        rc_switch_down_estop = 0u;
        if (prev_sw == RC_SW_DOWN && rc_estop_only)
        {
            estop_latched = 0u;
            rc_estop_only = 0u;
        }
        rc_override_mode = 0u;
        rc_target_vel_rad_s = 0.0f;
    }
    else if (switch_is_up(stable_sw))
    {
        rc_switch_down_estop = 0u;
        if (prev_sw != RC_SW_UP && !estop_latched && ctrl_fault == M2006_FAULT_NONE)
        {
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            shared_cfg.mode = M2006_MODE_POS_HOLD;
            shared_req_flags |= M2006_REQ_MODE_CHANGED;
            __set_PRIMASK(pm);
            stat_reply_pending = 1u;
        }
        rc_override_mode = 1u;
        float stick = (float)m2006_rc->rc.rocker_r_ / 660.0f;
        if (fabsf(stick) < 0.05f)
            stick = 0.0f;
        /* 遥控最高转速自动跟随外环限速 (留 15% 位置纠偏余量) 且不超过 M2006_RC_MAX_VEL_RADS */
        float rc_cap = ClampF(shared_cfg.vel_limit * 0.85f, 0.5f, M2006_RC_MAX_VEL_RADS);
        rc_target_vel_rad_s = ClampF(stick, -1.0f, 1.0f) * rc_cap;
    }
    else
    {
        rc_switch_down_estop = 0u;
        if (prev_sw == RC_SW_UP)
        {
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            shared_cfg.hold_target_deg = shared_telem.actual_pos_deg;
            rc_override_mode = 0u;
            rc_target_vel_rad_s = 0.0f;
            __set_PRIMASK(pm);
            stat_reply_pending = 1u;
        }
        else
        {
            rc_override_mode = 0u;
            rc_target_vel_rad_s = 0.0f;
        }

        if (prev_sw == RC_SW_DOWN && rc_estop_only && ctrl_fault == M2006_FAULT_ESTOP)
        {
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            estop_latched = 0u;
            rc_estop_only = 0u;
            shared_cfg.mode = M2006_MODE_STOP;
            shared_req_flags |= (M2006_REQ_CLEAR_FAULT | M2006_REQ_MODE_CHANGED);
            __set_PRIMASK(pm);
            stat_reply_pending = 1u;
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
    if (m2006_uart == NULL || !USARTIsReady(m2006_uart))
        return;

    M2006_Telemetry_s t;
    M2006_Params_s cfg;
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    t = shared_telem;
    cfg = shared_cfg;
    __set_PRIMASK(pm);

    char *p = tx_dma_buf;
    char *end = tx_dma_buf + sizeof(tx_dma_buf) - 2u;

    if (ack_pending)
    {
        ack_pending = 0u;
        p = AppendStr(p, end, ack_is_err ? "@DM ERR msg=" : "@DM ACK msg=");
        p = AppendStr(p, end, ack_msg_buf);
        *p++ = '\n';
        USARTSend(m2006_uart, (uint8_t *)tx_dma_buf, (uint16_t)(p - tx_dma_buf), USART_TRANSFER_DMA);
        return;
    }

    if (stat_reply_pending)
    {
        stat_reply_pending = 0u;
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
        USARTSend(m2006_uart, (uint8_t *)tx_dma_buf, (uint16_t)(p - tx_dma_buf), USART_TRANSFER_DMA);
        return;
    }

    /* 8 通道 FireWater（全部输出轴单位）：
     * CH1 目标位置(deg), CH2 实际位置(deg), CH3 目标速度(rad/s), CH4 实际速度(rad/s),
     * CH5 电流指令(A),   CH6 实际电流(A),   CH7 位置误差(deg),   CH8 温度(°C, M2006恒0) */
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
    p = AppendFixed(p, end, t.temp_c, 1);
    *p++ = '\n';
    USARTSend(m2006_uart, (uint8_t *)tx_dma_buf, (uint16_t)(p - tx_dma_buf), USART_TRANSFER_DMA);
}

void M2006DemoTask(void)
{
    static uint8_t div_50hz = 0u;
    static uint8_t div_1hz = 0u;

    /* 1. 最高优先级安全输入检查（置于串口处理前）：遥控器急停 + PA15 按键独立边沿检测 */
    UpdateRemoteControl();

    uint8_t key_now = BoardKeyPressed() ? 1u : 0u;
    uint8_t key_rising = (uint8_t)(key_now && !key_prev_pressed);
    key_prev_pressed = key_now;
    float now_s = DWT_GetTimeline_s();

    if (key_rising)
    {
        if (tb_mode_active)
        {
            TbBenchState st = tb_bench_state(&m2006_tb_bench);
            if (st == TB_STATE_RUNNING)
            {
                /* 急停零冷却：任何时候按下沿立即急停撤力 */
                tb_bench_estop(&m2006_tb_bench, "KEY_ESTOP");
                (void)ApplyCurrentCountsSafe(0.0f, 0.0f);
                LOGWARNING("[m2006] board key pressed -> TB ESTOP");
            }
            else if (st == TB_STATE_ARMED && !estop_latched && !rc_switch_down_estop)
            {
                /* 确认启动独立 400 ms 防误触冷却，不阻塞后续急停 */
                if ((now_s - tb_last_confirm_key_s) >= 0.4f)
                {
                    tb_last_confirm_key_s = now_s;
                    tb_bench_confirm_button(&m2006_tb_bench);
                    LOGINFO("[m2006] board key pressed -> TB CONFIRM START");
                }
            }
        }
        else
        {
            /* 普通模式一键急停零冷却 */
            estop_latched = 1u;
            rc_estop_only = 0u;
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            shared_cfg.mode = M2006_MODE_STOP;
            shared_req_flags |= M2006_REQ_MODE_CHANGED;
            __set_PRIMASK(pm);
            (void)ApplyCurrentCountsSafe(0.0f, 0.0f);
            QueueAck(0u, "KEY_ESTOP");
            LOGWARNING("[m2006] board key pressed -> ESTOP");
        }
    }

    /* 2. 串口命令解析（同时路由 @TB 与 @DM） */
    PollUartCommands();

    /* 3. TUNEBENCH @TB 辨识模式：暂停 8 通道遥测，由 tb_bench_poll 独占串口 */
    if (tb_mode_active)
    {
        tb_bench_poll(&m2006_tb_bench);
        return;
    }

    /* 4. 50 Hz 非阻塞 DMA 上行遥测，每 1 s 附带一次状态同步 */
    if (++div_1hz >= 100u)
    {
        div_1hz = 0u;
        stat_reply_pending = 1u;

        M2006_Telemetry_s t;
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        t = shared_telem;
        __set_PRIMASK(pm);
        LOGINFO("[m2006] m=%u on=%u flt=%u pos=%d/%d(x10) vel=%d/%d(x100) i=%d/%d(mA)",
                (unsigned)t.mode, (unsigned)t.online, (unsigned)t.fault,
                (int)(t.target_pos_deg * 10.0f), (int)(t.actual_pos_deg * 10.0f),
                (int)(t.target_vel_rads * 100.0f), (int)(t.actual_vel_rads * 100.0f),
                (int)(t.cmd_current_a * 1000.0f), (int)(t.actual_current_a * 1000.0f));
    }

    if (++div_50hz >= 2u)
    {
        div_50hz = 0u;
        SendUartTelemetryOrStat();
    }
}

#endif /* DEMO_M2006_TB_ENABLE */
