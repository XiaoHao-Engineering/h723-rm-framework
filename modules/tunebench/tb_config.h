#ifndef TB_CONFIG_H
#define TB_CONFIG_H

/* ============================================================================
 * TUNEBENCH 2.9.6 · STM32H723 + 达妙 4310 V1.1 V2 (24V 一拖四) 1 kHz 配置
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

/* 达妙 4310 归一化 drive=1.0 对应协议满量程 10.261194 A */
#ifndef TB_KT_DRIVE_TO_A
#define TB_KT_DRIVE_TO_A         10.261194f
#endif

/* ── 板端独立硬安全天花板（drive_norm=1.0 对应协议满量程 10.261194 A） ── */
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

#endif /* TB_CONFIG_H */
