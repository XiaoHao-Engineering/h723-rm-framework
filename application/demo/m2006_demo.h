/**
 * @file m2006_demo.h
 * @brief M2006 (C610 电调, 36:1 减速比) 1 kHz 系统辨识与双环位控 Demo
 *
 * 硬件映射：
 *   - 电机：DJI M2006 + C610 电调，CAN1，ID = 3 (RX=0x203, TX=0x200 槽 2)
 *   - 减速比：36:1，所有位置/速度/辨识通道统一换算到【输出轴】(deg, rpm, rad, rad/s)
 *   - 电流标度：C610 指令 ±10000 对应 ±10.0 A (1 drive = 10.0 A, 1 A = 1000 counts)
 *   - 串口：USART1 (PA9/PA10, 115200 8N1)
 *       * 双向 @TB (TUNEBENCH 1 kHz PROBE/IDENT/CLOSED/POS_IDENT/POS_CLOSED)
 *       * 双向 @DM 文本协议 + 50Hz 8 通道 FireWater 实时示波（兼容上位机在线调参面板）
 *   - 安全保护：
 *       * 上电默认停机撤力 (MODE=0)，未收到显式指令绝不自转
 *       * 板载按键 PA15：@TB ARMED 时确认执行，运行中/普通模式一键急停
 *       * 遥控器 UART5 (DR16 可选)：右拨杆下=急停撤力（含 @TB），中=上位机/待机，上=摇杆慢速位控
 */

#ifndef M2006_DEMO_H
#define M2006_DEMO_H

#include "robot_def.h"

#if DEMO_M2006_TB_ENABLE

#include "bsp_board.h"

/* ======================== 硬件与物理标度配置 ======================== */
#define M2006_DEMO_CAN          BOARD_CAN1
#define M2006_DEMO_ID           3u
#define M2006_DEMO_UART         BOARD_USART1
#define M2006_DEMO_RC_ENABLE    1 /* 1=同时注册 UART5 遥控器，未开遥控器不影响上位机测试 */

#define M2006_GEAR_RATIO        36.0f     /* 减速比 36:1（输出轴 = 转子 / 36） */
#define M2006_KT_DRIVE_TO_A     10.0f     /* C610 满量程 ±10000 counts = ±10.0 A */
#define M2006_COUNTS_PER_A      1000.0f   /* 1.0 A -> 1000 counts */
#define M2006_A_PER_COUNT       0.001f    /* 1 count -> 0.001 A */

/* ======================== 初始模式与保守慢稳参数 ========================
 * 上电默认 MODE=0 停机撤力；切到模式 1/2/3 时采用 2.5s smoothstep 软启动与保守初值，
 * 辨识拿到精准参数后再在上位机实时更新或写回本文件。
 */
#define M2006_INIT_MODE         0u     /* 0=停机撤力(默认安全), 1=速度正弦, 2=位置双环正弦, 3=定点/遥控 */

/* 内环：输出轴速度 PI（SI 单位：rad/s -> A，基于 3.3 81.21% 分层模型与实机验收定稿） */
#define M2006_INIT_VEL_KP       0.220f
#define M2006_INIT_VEL_KI       1.100f
#define M2006_INIT_VEL_KD       0.000f
#define M2006_VEL_LPF_HZ        35.0f  /* 速度反馈一阶低通截止频率 (Hz) */
#define M2006_ANTI_WINDUP_KAW   8.0f   /* 速度环反算抗饱和增益 */

/* 纯开环平滑库仑摩擦前馈（基于 3.3 辨识动摩擦 ~0.138 A，仅由参考速度驱动，静止时严格归零防自激） */
#define M2006_INIT_FRIC_FF_A    0.150f /* 摩擦前馈幅值 (A) */
#define M2006_MAX_FRIC_FF_A     0.250f /* 摩擦前馈安全硬上限 (A)，严禁过补偿 */
#define M2006_FRIC_FF_W0        0.060f /* tanh 过零平滑过渡宽度 (rad/s) */

/* 外环：输出轴位置 P + 解析速度前馈（SI 单位：rad -> rad/s） */
#define M2006_INIT_POS_KP       6.000f
#define M2006_INIT_POS_KI       0.000f
#define M2006_INIT_POS_KD       0.000f
#define M2006_INIT_VEL_LIMIT    7.00f  /* 位置外环输出限速 (rad/s, 约 66.8 rpm；摇杆满速自动按 85% 跟随) */
#define M2006_INIT_VEL_FF       0.95f  /* 解析速度前馈系数 [0.0..1.2] */

/* 慢速正弦目标（输出轴：默认 ±45° @ 0.15 Hz，峰值速度仅 ~7.1 rpm） */
#define M2006_INIT_VEL_AMP      1.50f  /* 速度环正弦幅值 (rad/s, 约 14.3 rpm) */
#define M2006_INIT_VEL_FREQ     0.20f  /* 速度环正弦频率 (Hz, 5.0s 一周期) */
#define M2006_INIT_POS_AMP_DEG  45.0f  /* 位置双环正弦幅值 (deg) */
#define M2006_INIT_POS_FREQ     0.15f  /* 位置双环正弦频率 (Hz, 6.67s 一周期) */
#define M2006_SOFT_START_S      2.50f  /* smoothstep 软启动时长 (s) */

/* 硬安全天花板（极保守慢稳档，上位机无法突破） */
#define M2006_INIT_CUR_LIMIT    1.50f  /* 初始软限流 (A) */
#define M2006_HARD_CUR_LIMIT    3.00f  /* 绝对硬限流 (A, 对应 ±3000 counts) */
#define M2006_CUR_SLEW_A_S      12.00f /* 电流斜率限幅 (A/s = 0.012 A/ms，远低于 @TB 40 A/s，兼顾快速响应与柔和度) */
#define M2006_MAX_OMEGA_RAD_S   12.57f /* 输出轴超速保护阈值 (rad/s, 约 120 rpm) */
#define M2006_MAX_POS_ERR_RAD   2.10f  /* 输出轴位置超差保护 (~120 deg) */
#define M2006_TARGET_SLEW_RADS  5.50f  /* 模式 3 定点目标位置斜坡限速 (rad/s, 约 52.5 rpm) */
#define M2006_RC_MAX_VEL_RADS   6.00f  /* 遥控器摇杆满推最高输出轴转速 (rad/s, 约 57.3 rpm ≈ 1 圈/秒) */
#define M2006_RC_ACC_RAD_S2     12.0f  /* 模式 3 摇杆与定点平滑加减速 (rad/s²) */

void M2006DemoInit(void);
void M2006DemoTask(void);

#endif /* DEMO_M2006_TB_ENABLE */
#endif /* M2006_DEMO_H */
