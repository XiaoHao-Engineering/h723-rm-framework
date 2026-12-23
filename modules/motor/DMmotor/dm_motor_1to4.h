/**
 * @file dm_motor_1to4.h
 * @brief 达妙(DAMIAO) 电机一拖四固件驱动（适配 STM32H723 FDCAN 经典帧）
 *
 * 协议说明（参考 dvc_motor_dm.h/.cpp）：
 *   - 反馈帧 ID: 0x301 ~ 0x308 (对应 CAN ID 1 ~ 8)
 *       D[0..1] 大端 uint16: 编码器 0~8191 (8192 刻度/圈，多圈跨零展开)
 *       D[2..3] 大端 int16 : 转速 raw，omega(rad/s) = raw * 0.00104719755f (0.01 rpm/LSB)
 *       D[4..5] 大端 int16 : 电流 raw，current(A)   = raw * 0.001f (1 mA/LSB)
 *       D[6]    uint8      : 转子温度 (°C)
 *       D[7]    uint8      : MOS 温度 (°C)
 *   - 控制帧 ID: 0x3FE (ID 1~4) / 0x4FE (ID 5~8)，经典 CAN 8 字节
 *       每台电机占 2 字节，【小端 int16】：
 *         tx[slot*2+0] = (uint8_t)(raw & 0xFF)
 *         tx[slot*2+1] = (uint8_t)((uint16_t)raw >> 8)
 *   - 4310 V1.1 V2 (24V) 一拖四参数：
 *       Max_Current = 10.261194 A, Kt = 1.029 N·m/A, 正方向 +1.0 (正对输出轴顺时针为正)
 */

#ifndef DM_MOTOR_1TO4_H
#define DM_MOTOR_1TO4_H

#include "bsp_can.h"
#include "daemon.h"
#include "motor_def.h"
#include <stdint.h>

#define DM_1TO4_MOTOR_CNT 8

typedef enum
{
    DM_1TO4_MODEL_4310_V1_1_V2 = 0, /* Max 10.261194A, Kt 1.029, dir +1 (顺时针为正) */
    DM_1TO4_MODEL_4310_V1_2_V4,     /* Max 20.522388A, Kt 0.9272, dir -1 */
    DM_1TO4_MODEL_4310P_V4,         /* Max 20.522388A, Kt 0.9357, dir -1 */
} DM1to4_Model_e;

typedef struct
{
    uint16_t encoder;       /* 0~8191 */
    uint16_t prev_encoder;  /* 上一帧编码器 */
    int64_t total_encoder;  /* 相对首帧展开的累计刻度 */
    uint8_t encoder_inited; /* 1=已建立首帧编码器基准 */

    float angle_rad;        /* 输出轴多圈连续角度 (rad) */
    float angle_deg;        /* 输出轴多圈连续角度 (deg) */
    float omega_rad_s;      /* 输出轴角速度 (rad/s) */
    float omega_dps;        /* 输出轴角速度 (deg/s) */
    float current_a;        /* 实测电流 (A) */
    uint8_t temp_rotor;     /* 转子温度 (°C) */
    uint8_t temp_mos;       /* MOS 温度 (°C) */

    uint32_t rx_count;      /* 累计有效反馈帧数 */
    float last_rx_ms;       /* 最近一次收到反馈的时间戳 (ms) */
} DM1to4_Measure_s;

typedef struct
{
    DM1to4_Measure_s measure;
    CANInstance *can_ins;
    DaemonInstance *daemon;

    uint8_t motor_id;       /* 1~8 */
    uint8_t sender_group;   /* bus*2 + (0:0x3FE, 1:0x4FE) */
    uint8_t slot_index;     /* 0~3 */

    DM1to4_Model_e model;
    float max_current_a;     /* 协议满量程电流 (A) */
    float soft_limit_a;      /* 软限流上限 (A) */
    float current_to_torque; /* N·m/A */
    float current_to_out;    /* counts/A (含方向符号) */

    Motor_Working_Type_e stop_flag;
    float target_current_a;  /* 本拍待下发的目标电流 (A) */
    int16_t last_tx_raw;     /* 最近一拍实际发出的 int16 counts */
    float dt;
    uint32_t feed_cnt;
} DM1to4Instance;

typedef struct
{
    FDCAN_HandleTypeDef *can_handle; /* BOARD_CAN1 / BOARD_CAN2 / BOARD_CAN3 */
    uint8_t motor_id;                /* 1~8 (对应反馈 0x301~0x308) */
    DM1to4_Model_e model;            /* 默认 DM_1TO4_MODEL_4310_V1_1_V2 */
    float soft_limit_a;              /* 软限流上限 (A), <=0 时默认 2.0A */
} DM1to4_Init_Config_s;

typedef void (*DM1to4OutputHook)(void);

DM1to4Instance *DM1to4Init(const DM1to4_Init_Config_s *config);
void DM1to4RegisterOutputHook(DM1to4OutputHook hook);

void DM1to4SetCurrent(DM1to4Instance *motor, float current_a);
void DM1to4SetSoftLimit(DM1to4Instance *motor, float limit_a);
void DM1to4Stop(DM1to4Instance *motor);
void DM1to4Enable(DM1to4Instance *motor);

/* 无撕裂读取一帧完整反馈快照 */
void DM1to4GetMeasure(const DM1to4Instance *motor, DM1to4_Measure_s *out);
uint8_t DM1to4IsOnline(const DM1to4Instance *motor);

/* 1kHz 由 MotorControlTask() 独占调用 */
void DM1to4Control(void);

#endif /* DM_MOTOR_1TO4_H */
