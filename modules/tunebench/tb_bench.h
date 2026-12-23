#ifndef TB_BENCH_H
#define TB_BENCH_H

#include <stddef.h>
#include <stdint.h>
#include "tb_config.h"
#include "tb_pid.h"
#include "tb_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    TB_STATE_IDLE = 0,
    TB_STATE_ARMED,
    TB_STATE_RUNNING,
    TB_STATE_UPLOADING,
    TB_STATE_FAULT,
    TB_STATE_CONFIGURING
} TbBenchState;

/* 紧凑 32 字节单帧日志，对应上位机 MotorLab 11 通道 FireWater 协议 */
typedef struct {
    uint32_t time_us;
    float    drive;
    float    speed;
    float    target;
    float    raw_u;
    float    current_A;
    float    pos_deg;
    uint16_t dt_us;
    uint8_t  reset;
    uint8_t  mode;
} TbLogFrame;

typedef struct {
    float   speed_rpm;    /* 电机反馈转速 (rpm) */
    float   current_A;    /* 电机反馈电流 (A) */
    float   pos_deg;      /* 绝对角度 (deg)，连续零点 */
    float   actual_drive; /* 实际生效的归一化驱动 [-1, 1]（若无独立回读，可与给定 drive 一致） */
    uint8_t motor_fault;  /* 非 0 表示驱动器离线/过温/硬件报错 */
} TbSensorSample;

/* 下位机硬件适配回调表 */
typedef struct {
    void     (*read_sensors)(TbSensorSample *out);
    float    (*apply_drive)(float drive_norm);    /* 输出归一化驱动 [-1, 1] 并返回实际生效值，0 表示立即撤力 */
    uint32_t (*now_us)(void);                     /* 微秒单调计数器（推荐 DWT->CYCCNT 换算） */
    uint32_t (*now_ms)(void);                     /* 毫秒单调计数器（如 HAL_GetTick） */
    int      (*uart_tx_ready)(void);              /* 返回 1 表示 UART 发送空闲可写 */
    int      (*uart_tx_send)(const char *data, size_t len); /* 非阻塞或短发送，返回 0 成功 */
} TbBenchHal;

typedef struct {
    TbBenchHal           hal;
    volatile TbBenchState state;
    volatile uint8_t     estop_req;
    volatile uint8_t     confirm_btn_req;
    volatile uint8_t     fault_pending;
    volatile uint8_t     run_notify_pending;
    volatile uint8_t     upload_begin_pending;
    char                 fault_code[16];
    char                 fault_msg[64];

    /* 当前装填/运行的方案及分段事务暂存 */
    TbPlan               plan;
    TbPlan               staging_plan;
    uint32_t             arm_ms;
    uint32_t             tick_idx;
    uint32_t             last_tick_us;
    uint32_t             elapsed_us;
    uint32_t             prng_state;
    float                prng_level;
    float                last_drive;
    float                last_vel_ref;
    float                run_pos0_deg;
    TbMotorPid           pid;
    TbPosTraj            traj;
    TbDualPid            dual;

    /* 录制与上传 */
    uint32_t             recorded_frames;
    uint32_t             upload_idx;
    TbLogFrame           log[TB_MAX_FRAMES];

    /* UART 接收环形缓冲（中断写，主循环读） */
    uint8_t              rx_ring[TB_RX_RING_SIZE];
    volatile uint16_t    rx_head;
    volatile uint16_t    rx_tail;
    char                 line_buf[TB_LINE_MAX_LEN];
    uint16_t             line_len;
    uint8_t              line_overflow;
} TbBench;

void         tb_bench_init(TbBench *b, const TbBenchHal *hal);

/* UART 中断/DMA 收到字节后喂入（ISR 安全，无阻塞） */
void         tb_bench_rx_bytes(TbBench *b, const uint8_t *data, size_t len);

/* 板端物理确认键 / 急停键触发接口（可在按键中断或轮询中调用） */
void         tb_bench_confirm_button(TbBench *b);
void         tb_bench_estop(TbBench *b, const char *reason);

/* 1 kHz 实时节拍函数（放入 1 kHz TIM 中断或 FreeRTOS 1ms 任务；绝不做串口发送） */
void         tb_bench_tick_1khz(TbBench *b);

/* 主循环/低优先级任务轮询（处理 @TB 命令、超时撤防、自动批量上传 11 通道帧） */
void         tb_bench_poll(TbBench *b);

TbBenchState tb_bench_state(const TbBench *b);

#ifdef __cplusplus
}
#endif

#endif /* TB_BENCH_H */
