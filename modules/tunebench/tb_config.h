#ifndef TB_CONFIG_H
#define TB_CONFIG_H

#include "robot_def.h"

/* ============================================================================
 * TUNEBENCH 2.9.6 · STM32H723 1 kHz 自动辨识配置（按启用 Demo 独立安全天花板）
 * ============================================================================ */

#define TB_FW_VERSION            "2.9.6"

/* 固定控制周期：1 kHz = 1000 us */
#define TB_CTRL_FREQ_HZ          1000u
#define TB_CTRL_PERIOD_US        1000u

/* 单轮最大录制帧数（3000 帧 ≈ 96 KB，放入 RAM_D1 的 .dma_buffer） */
#ifndef TB_MAX_FRAMES
#define TB_MAX_FRAMES            3000u
#endif

/* 串口收发环形缓冲与单行长度 */
#define TB_RX_RING_SIZE          1024u
#define TB_LINE_MAX_LEN          256u
/* 115200 8N1 @ 100Hz 轮询：每次 DMA 发 1 行 11 通道 CSV，不阻塞不丢帧 */
#define TB_UPLOAD_LINES_PER_POLL 1u

/* 两段式装填（CONFIGURING / ARMED）等待确认超时时间（ms） */
#define TB_ARM_TIMEOUT_MS        30000u

#if (!USE_RM_EXAMPLE && DEMO_M2006_TB_ENABLE)
/* ── DJI M2006 + C610 电调（36:1 减速比，输出轴单位，±10000 counts = ±10.0 A）── */
#ifndef TB_KT_DRIVE_TO_A
#define TB_KT_DRIVE_TO_A         10.0f
#endif

/* 板端独立硬安全天花板（极保守慢稳档） */
#ifndef TB_HARD_MAX_DRIVE
#define TB_HARD_MAX_DRIVE        0.25f   /* ±2.5 A (±2500 counts) */
#endif
#ifndef TB_HARD_MAX_RPM
#define TB_HARD_MAX_RPM          220.0f  /* 输出轴辨识允许最高转速绝对值 (rpm，约为空载满速一半；平时慢正弦仍锁 120 rpm) */
#endif
#ifndef TB_HARD_MAX_CURRENT_A
#define TB_HARD_MAX_CURRENT_A    3.0f    /* 允许最高电流绝对值 (A) */
#endif
#ifndef TB_HARD_MAX_ANGLE_DEG
#define TB_HARD_MAX_ANGLE_DEG    3600.0f /* 输出轴连续旋转上限，可在向导中收紧 */
#endif
#ifndef TB_HARD_MAX_SLEW
#define TB_HARD_MAX_SLEW         4.0f    /* 允许最大归一化驱动斜率 (4.0/s = 40 A/s = 0.04 A/ms，兼顾辨识频带与柔和度) */
#endif

#else
/* ── 达妙 4310 V1.1 V2（24V 一拖四，drive=1.0 对应 10.261194 A）── */
#ifndef TB_KT_DRIVE_TO_A
#define TB_KT_DRIVE_TO_A         10.261194f
#endif

#ifndef TB_HARD_MAX_DRIVE
#define TB_HARD_MAX_DRIVE        0.25f   /* ±2.565 A ≈ ±2.64 N·m */
#endif
#ifndef TB_HARD_MAX_RPM
#define TB_HARD_MAX_RPM          200.0f  /* 允许最高转速绝对值 (rpm) */
#endif
#ifndef TB_HARD_MAX_CURRENT_A
#define TB_HARD_MAX_CURRENT_A    4.0f    /* 允许最高电流绝对值 (A) */
#endif
#ifndef TB_HARD_MAX_ANGLE_DEG
#define TB_HARD_MAX_ANGLE_DEG    3600.0f /* 连续旋转轴，用户可在向导里收紧 */
#endif
#ifndef TB_HARD_MAX_SLEW
#define TB_HARD_MAX_SLEW         6.0f    /* 允许最大归一化驱动斜率 (1/s) */
#endif
#endif

#endif /* TB_CONFIG_H */
