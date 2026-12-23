/**
 * @file dm_motor_1to4.c
 * @brief 达妙(DAMIAO) 电机一拖四固件驱动实现
 */

#include "dm_motor_1to4.h"
#include "bsp_board.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define DM_1TO4_ENC_PER_ROUND 8192
#define DM_1TO4_TWO_PI        6.283185307179586f
#define DM_1TO4_RAD_TO_DEG    57.29577951308232f
#define DM_1TO4_OMEGA_SCALE   0.00104719755f /* 0.01 rpm -> rad/s */

static uint8_t dm1to4_idx = 0;
static DM1to4Instance *dm1to4_instances[DM_1TO4_MOTOR_CNT] = {NULL};
static DM1to4OutputHook dm1to4_output_hook = NULL;

/* 3 条 CAN 总线 × 2 个控制组 (0x3FE / 0x4FE) */
static CANInstance dm1to4_sender[DEVICE_CAN_CNT * 2] = {
    [0] = {.can_handle = BOARD_CAN1,
           .txconf = {.Identifier = 0x3FE, .IdType = FDCAN_STANDARD_ID,
                      .TxFrameType = FDCAN_DATA_FRAME, .DataLength = FDCAN_DLC_BYTES_8,
                      .ErrorStateIndicator = FDCAN_ESI_ACTIVE, .BitRateSwitch = FDCAN_BRS_OFF,
                      .FDFormat = FDCAN_CLASSIC_CAN, .TxEventFifoControl = FDCAN_NO_TX_EVENTS},
           .tx_len = 8, .tx_id = 0x3FE},
    [1] = {.can_handle = BOARD_CAN1,
           .txconf = {.Identifier = 0x4FE, .IdType = FDCAN_STANDARD_ID,
                      .TxFrameType = FDCAN_DATA_FRAME, .DataLength = FDCAN_DLC_BYTES_8,
                      .ErrorStateIndicator = FDCAN_ESI_ACTIVE, .BitRateSwitch = FDCAN_BRS_OFF,
                      .FDFormat = FDCAN_CLASSIC_CAN, .TxEventFifoControl = FDCAN_NO_TX_EVENTS},
           .tx_len = 8, .tx_id = 0x4FE},
    [2] = {.can_handle = BOARD_CAN2,
           .txconf = {.Identifier = 0x3FE, .IdType = FDCAN_STANDARD_ID,
                      .TxFrameType = FDCAN_DATA_FRAME, .DataLength = FDCAN_DLC_BYTES_8,
                      .ErrorStateIndicator = FDCAN_ESI_ACTIVE, .BitRateSwitch = FDCAN_BRS_OFF,
                      .FDFormat = FDCAN_CLASSIC_CAN, .TxEventFifoControl = FDCAN_NO_TX_EVENTS},
           .tx_len = 8, .tx_id = 0x3FE},
    [3] = {.can_handle = BOARD_CAN2,
           .txconf = {.Identifier = 0x4FE, .IdType = FDCAN_STANDARD_ID,
                      .TxFrameType = FDCAN_DATA_FRAME, .DataLength = FDCAN_DLC_BYTES_8,
                      .ErrorStateIndicator = FDCAN_ESI_ACTIVE, .BitRateSwitch = FDCAN_BRS_OFF,
                      .FDFormat = FDCAN_CLASSIC_CAN, .TxEventFifoControl = FDCAN_NO_TX_EVENTS},
           .tx_len = 8, .tx_id = 0x4FE},
    [4] = {.can_handle = BOARD_CAN3,
           .txconf = {.Identifier = 0x3FE, .IdType = FDCAN_STANDARD_ID,
                      .TxFrameType = FDCAN_DATA_FRAME, .DataLength = FDCAN_DLC_BYTES_8,
                      .ErrorStateIndicator = FDCAN_ESI_ACTIVE, .BitRateSwitch = FDCAN_BRS_OFF,
                      .FDFormat = FDCAN_CLASSIC_CAN, .TxEventFifoControl = FDCAN_NO_TX_EVENTS},
           .tx_len = 8, .tx_id = 0x3FE},
    [5] = {.can_handle = BOARD_CAN3,
           .txconf = {.Identifier = 0x4FE, .IdType = FDCAN_STANDARD_ID,
                      .TxFrameType = FDCAN_DATA_FRAME, .DataLength = FDCAN_DLC_BYTES_8,
                      .ErrorStateIndicator = FDCAN_ESI_ACTIVE, .BitRateSwitch = FDCAN_BRS_OFF,
                      .FDFormat = FDCAN_CLASSIC_CAN, .TxEventFifoControl = FDCAN_NO_TX_EVENTS},
           .tx_len = 8, .tx_id = 0x4FE},
};

static uint8_t dm1to4_sender_en[DEVICE_CAN_CNT * 2] = {0};

static inline uint16_t ReadBE_U16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static inline int16_t ReadBE_I16(const uint8_t *p)
{
    return (int16_t)ReadBE_U16(p);
}

static uint8_t DM1to4BusIndex(FDCAN_HandleTypeDef *handle)
{
    if (handle == BOARD_CAN1)
        return 0;
    if (handle == BOARD_CAN2)
        return 1;
    if (handle == BOARD_CAN3)
        return 2;
    return 0xFF;
}

static void DecodeDM1to4Motor(CANInstance *can_ins)
{
    DM1to4Instance *motor = (DM1to4Instance *)can_ins->id;
    if (motor == NULL)
        return;

    DM1to4_Measure_s *m = &motor->measure;
    const uint8_t *d = can_ins->rx_buff;

    DaemonReload(motor->daemon);
    motor->dt = DWT_GetDeltaT(&motor->feed_cnt);

    uint16_t ecd = ReadBE_U16(&d[0]);
    if (ecd >= DM_1TO4_ENC_PER_ROUND)
        ecd %= DM_1TO4_ENC_PER_ROUND;

    m->encoder = ecd;
    if (!m->encoder_inited)
    {
        m->prev_encoder = ecd;
        m->total_encoder = 0;
        m->encoder_inited = 1;
    }
    else
    {
        int32_t delta = (int32_t)ecd - (int32_t)m->prev_encoder;
        if (delta > (DM_1TO4_ENC_PER_ROUND / 2))
            delta -= DM_1TO4_ENC_PER_ROUND;
        else if (delta < -(DM_1TO4_ENC_PER_ROUND / 2))
            delta += DM_1TO4_ENC_PER_ROUND;
        m->total_encoder += delta;
        m->prev_encoder = ecd;
    }

    m->angle_rad = (float)m->total_encoder * (DM_1TO4_TWO_PI / (float)DM_1TO4_ENC_PER_ROUND);
    m->angle_deg = (float)m->total_encoder * (360.0f / (float)DM_1TO4_ENC_PER_ROUND);

    int16_t omega_raw = ReadBE_I16(&d[2]);
    m->omega_rad_s = (float)omega_raw * DM_1TO4_OMEGA_SCALE;
    m->omega_dps = m->omega_rad_s * DM_1TO4_RAD_TO_DEG;

    int16_t current_raw = ReadBE_I16(&d[4]);
    m->current_a = (float)current_raw * 0.001f;

    m->temp_rotor = d[6];
    m->temp_mos = d[7];

    m->rx_count++;
    m->last_rx_ms = DWT_GetTimeline_ms();
}

static void DM1to4LostCallback(void *motor_ptr)
{
    static float last_log_ms = 0.0f;
    DM1to4Instance *motor = (DM1to4Instance *)motor_ptr;
    float now = DWT_GetTimeline_ms();

    if (now - last_log_ms >= 2000.0f)
    {
        last_log_ms = now;
        LOGWARNING("[dm_1to4] motor id=%d offline (expect RX 0x%03X)",
                   (int)motor->motor_id, (unsigned)(0x300u + motor->motor_id));
    }
}

DM1to4Instance *DM1to4Init(const DM1to4_Init_Config_s *config)
{
    if (config == NULL || config->can_handle == NULL ||
        config->motor_id < 1 || config->motor_id > 8 ||
        dm1to4_idx >= DM_1TO4_MOTOR_CNT)
    {
        LOGERROR("[dm_1to4] invalid init config");
        return NULL;
    }

    uint8_t bus = DM1to4BusIndex(config->can_handle);
    if (bus >= DEVICE_CAN_CNT)
    {
        LOGERROR("[dm_1to4] invalid CAN handle");
        return NULL;
    }

    DM1to4Instance *ins = (DM1to4Instance *)malloc(sizeof(DM1to4Instance));
    if (ins == NULL)
        return NULL;
    memset(ins, 0, sizeof(DM1to4Instance));

    ins->motor_id = config->motor_id;
    ins->model = config->model;

    uint8_t id0 = (uint8_t)(config->motor_id - 1u);
    uint8_t group_local = (uint8_t)(id0 / 4u);
    ins->slot_index = (uint8_t)(id0 % 4u);
    ins->sender_group = (uint8_t)(bus * 2u + group_local);

    float dir = 1.0f;
    switch (config->model)
    {
    case DM_1TO4_MODEL_4310_V1_2_V4:
        ins->max_current_a = 20.522388f;
        ins->current_to_torque = 0.9272f;
        dir = -1.0f;
        break;
    case DM_1TO4_MODEL_4310P_V4:
        ins->max_current_a = 20.522388f;
        ins->current_to_torque = 0.9357f;
        dir = -1.0f;
        break;
    case DM_1TO4_MODEL_4310_V1_1_V2:
    default:
        ins->max_current_a = 10.261194f;
        ins->current_to_torque = 1.029f;
        dir = 1.0f;
        break;
    }

    ins->current_to_out = dir * 16384.0f / ins->max_current_a;
    ins->soft_limit_a = (config->soft_limit_a > 0.0f) ? config->soft_limit_a : 2.0f;
    if (ins->soft_limit_a > ins->max_current_a)
        ins->soft_limit_a = ins->max_current_a;

    CAN_Init_Config_s can_cfg;
    memset(&can_cfg, 0, sizeof(can_cfg));
    can_cfg.can_handle = config->can_handle;
    can_cfg.tx_id = (group_local == 0u) ? 0x3FEu : 0x4FEu;
    can_cfg.rx_id = 0x300u + config->motor_id;
    can_cfg.nominal_bitrate = 1000000;
    can_cfg.is_fd = 0;
    can_cfg.brs = 0;
    can_cfg.can_module_callback = DecodeDM1to4Motor;
    can_cfg.id = ins;

    ins->can_ins = CANRegister(&can_cfg);

    Daemon_Init_Config_s d_cfg = {
        .callback = DM1to4LostCallback,
        .owner_id = ins,
        .reload_count = 10, /* 100ms 无反馈判离线 */
    };
    ins->daemon = DaemonRegister(&d_cfg);

    CANSetDLC(&dm1to4_sender[ins->sender_group], 8);
    dm1to4_sender_en[ins->sender_group] = 1;

    ins->stop_flag = MOTOR_ENALBED;
    ins->target_current_a = 0.0f;
    dm1to4_instances[dm1to4_idx++] = ins;

    LOGINFO("[dm_1to4] id=%d registered on CAN%d (RX=0x%03X TX=0x%03X)",
            (int)ins->motor_id, (int)(bus + 1),
            (unsigned)can_cfg.rx_id, (unsigned)can_cfg.tx_id);
    return ins;
}

void DM1to4RegisterOutputHook(DM1to4OutputHook hook)
{
    dm1to4_output_hook = hook;
}

void DM1to4SetCurrent(DM1to4Instance *motor, float current_a)
{
    if (motor == NULL)
        return;
    motor->target_current_a = current_a;
}

void DM1to4SetSoftLimit(DM1to4Instance *motor, float limit_a)
{
    if (motor == NULL || !isfinite(limit_a) || limit_a <= 0.0f)
        return;
    if (limit_a > motor->max_current_a)
        limit_a = motor->max_current_a;
    motor->soft_limit_a = limit_a;
}

void DM1to4Stop(DM1to4Instance *motor)
{
    if (motor == NULL)
        return;
    motor->stop_flag = MOTOR_STOP;
    motor->target_current_a = 0.0f;
}

void DM1to4Enable(DM1to4Instance *motor)
{
    if (motor == NULL)
        return;
    motor->stop_flag = MOTOR_ENALBED;
}

void DM1to4GetMeasure(const DM1to4Instance *motor, DM1to4_Measure_s *out)
{
    if (motor == NULL || out == NULL)
        return;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out = motor->measure;
    __set_PRIMASK(primask);
}

uint8_t DM1to4IsOnline(const DM1to4Instance *motor)
{
    if (motor == NULL || motor->daemon == NULL)
        return 0;
    return DaemonIsOnline(motor->daemon) ? 1u : 0u;
}

void DM1to4Control(void)
{
    if (dm1to4_idx == 0)
        return;

    /* 先运行上层 1kHz 控制钩子（计算各电机 target_current_a） */
    if (dm1to4_output_hook != NULL)
        dm1to4_output_hook();

    /* 清空所有启用分组的发送缓存，再填入本拍各电机电流 */
    for (uint8_t g = 0; g < DEVICE_CAN_CNT * 2; ++g)
    {
        if (dm1to4_sender_en[g])
            memset(dm1to4_sender[g].tx_buff, 0, 8);
    }

    for (uint8_t i = 0; i < dm1to4_idx; ++i)
    {
        DM1to4Instance *m = dm1to4_instances[i];
        if (m == NULL)
            continue;

        float cmd_a = 0.0f;
        if (m->stop_flag == MOTOR_ENALBED &&
            DM1to4IsOnline(m) &&
            isfinite(m->target_current_a))
        {
            cmd_a = m->target_current_a;
            float lim = m->soft_limit_a;
            if (lim > m->max_current_a)
                lim = m->max_current_a;
            if (cmd_a > lim)
                cmd_a = lim;
            else if (cmd_a < -lim)
                cmd_a = -lim;
        }

        int32_t raw = lroundf(cmd_a * m->current_to_out);
        if (raw > 16384)
            raw = 16384;
        else if (raw < -16384)
            raw = -16384;

        m->last_tx_raw = (int16_t)raw;

        /* 达妙一拖四控制帧为【小端 int16】 */
        uint8_t *dst = &dm1to4_sender[m->sender_group].tx_buff[m->slot_index * 2u];
        dst[0] = (uint8_t)(raw & 0xFF);
        dst[1] = (uint8_t)(((uint16_t)(int16_t)raw) >> 8);
    }

    for (uint8_t g = 0; g < DEVICE_CAN_CNT * 2; ++g)
    {
        if (!dm1to4_sender_en[g])
            continue;
        CANInstance *tx = &dm1to4_sender[g];
        if (HAL_FDCAN_GetTxFifoFreeLevel(tx->can_handle) == 0u)
            continue;
        CANTransmit(tx, 1);
    }
}
