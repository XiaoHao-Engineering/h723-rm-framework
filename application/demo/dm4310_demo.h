/**
 * @file dm4310_demo.h
 * @brief 达妙 4310 V1.1 V2 (一拖四固件) 双环平滑调参 Demo
 *
 * 硬件映射：
 *   - 电机：DM4310 V1.1 V2 (24V, 一拖四固件)，CAN3，ID = 0x01 (RX=0x301, TX=0x3FE)
 *   - 串口：USART1 (PA9/PA10, 115200 8N1，无线 DAPLink 串口 COM33)
 *       * 上行 50Hz 8通道 FireWater 实时波形（目标位置/实际位置/目标速度/实际速度/电流指令/实际电流/位置误差/温度）
 *       * 双向 @DM 文本协议在线切换模式与调参（无需重新编译烧录）
 *   - 遥控器（可选）：UART5 (DBUS/SBUS)，未开遥控器不影响正弦与上位机测试；
 *       开启后：右拨杆下=急停撤力，右拨杆中=上位机/正弦模式，右拨杆上=摇杆位置控制
 */

#ifndef DM4310_DEMO_H
#define DM4310_DEMO_H

#include "robot_def.h"

#if DEMO_DM4310_1TO4_ENABLE

#include "bsp_board.h"

/* ======================== 硬件与通信配置 ======================== */
#define DM4310_DEMO_CAN         BOARD_CAN3
#define DM4310_DEMO_ID          1u
#define DM4310_DEMO_UART        BOARD_USART1
#define DM4310_DEMO_RC_ENABLE   1 /* 1=同时注册 UART5 遥控器，不强制在线 */

/* ======================== 初始模式与保守平滑参数 ========================
 * 先从模式 1（速度环慢正弦）起步，参数保守柔和、零 Kd、严格限流与斜率限幅，
 * 确保绝不抖震；在上位机看顺速度波形后，一键切到模式 2（位置-速度双环正弦）。
 */
#define DM4310_INIT_MODE        2u     /* 0=停机, 1=速度正弦, 2=位置双环正弦, 3=定点/遥控 */

/* 内环：速度 PI（严格 SI 单位：rad/s -> A，TUNEBENCH 1 kHz 辨识寻优实测验收值） */
#define DM4310_INIT_VEL_KP      0.189f /* 避开 7 ms 延迟抖震，阶跃零抖动 */
#define DM4310_INIT_VEL_KI      5.00f  /* 温和高速消除静差（带反算抗饱和） */
#define DM4310_INIT_VEL_KD      0.00f  /* 纯 PI 最平滑 */
#define DM4310_VEL_LPF_HZ       35.0f  /* 速度反馈一阶低通截止频率 (Hz) */
#define DM4310_ANTI_WINDUP_KAW  8.0f   /* 速度环反算抗饱和增益 */

/* 外环：位置 P + 解析速度前馈（严格 SI 单位：rad -> rad/s） */
#define DM4310_INIT_POS_KP      6.00f  /* 内环 75 ms 带宽匹配，平滑无超调 */
#define DM4310_INIT_POS_KI      0.00f  /* 外环纯 P 足够且零震荡 */
#define DM4310_INIT_POS_KD      0.00f
#define DM4310_INIT_VEL_LIMIT   2.50f  /* 位置外环输出限速 (rad/s) */
#define DM4310_INIT_VEL_FF      1.00f  /* 解析速度前馈系数 [0.0..1.2]，消除速度滞后误差 */

/* 慢速正弦目标 */
#define DM4310_INIT_VEL_AMP     1.50f  /* 速度环正弦幅值 (rad/s, 约 14.3 rpm) */
#define DM4310_INIT_VEL_FREQ    0.20f  /* 速度环正弦频率 (Hz, 5s 一周期) */
#define DM4310_INIT_POS_AMP_DEG 45.0f  /* 位置双环正弦幅值 (deg) */
#define DM4310_INIT_POS_FREQ    0.15f  /* 位置双环正弦频率 (Hz, 6.67s 一周期) */
#define DM4310_SOFT_START_S     2.50f  /* smoothstep 软启动时长 (s) */

/* 硬安全天花板（上位机无法突破） */
#define DM4310_INIT_CUR_LIMIT   1.50f  /* 初始软限流 (A, 约 1.54 N·m) */
#define DM4310_HARD_CUR_LIMIT   4.00f  /* 绝对硬限流 (A) */
#define DM4310_CUR_SLEW_A_S     8.00f  /* 电流斜率限幅 (A/s = 0.008 A/ms) */
#define DM4310_MAX_OMEGA_RAD_S  12.0f  /* 超速保护阈值 (rad/s) */
#define DM4310_MAX_TEMP_C       70u    /* 过温保护阈值 (°C) */
#define DM4310_MAX_POS_ERR_RAD  2.10f  /* 位置环超差保护 (~120 deg) */
#define DM4310_TARGET_SLEW_RADS 1.80f  /* 模式 3 定点目标位置斜坡限速 (rad/s) */

void DM4310DemoInit(void);
void DM4310DemoTask(void);

#endif /* DEMO_DM4310_1TO4_ENABLE */
#endif /* DM4310_DEMO_H */
