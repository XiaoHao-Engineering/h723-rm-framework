/**
 * @file smc_demo.h
 * @brief 单台 GM6020 + 正弦目标 + SMC 跟踪 demo
 *
 * 设计要点：
 *   - GM6020 配置为 OPEN_LOOP，电机模块只负责 CAN 收发和输出限幅；
 *   - SMC 在 1kHz 的 DJIMotorControl() 输出钩子里计算电流 counts；
 *   - 正弦目标由移植的 user_waveform 生成，带 2s 软启动和电流斜率限幅；
 *   - 默认 CAN2 / ID1，接线不同时只改下面两个宏。
 */

#ifndef SMC_DEMO_H
#define SMC_DEMO_H

#include "robot_def.h"

#if DEMO_SMC_GM6020_ENABLE

#include "bsp_board.h"

/* ======================== 硬件配置 ======================== */
#define SMC_DEMO_CAN BOARD_CAN2 /* GM6020 接哪条 CAN：CAN1/CAN2/CAN3 */
#define SMC_DEMO_ID 1           /* GM6020 拨码 ID：1~7，默认 1 */

/* ======================== 正弦目标 ======================== */
#define SMC_SINE_AMP_DEG 15.0f   /* 正弦幅值（度）：20° 时峰值受机械/负载限制，先降到 15° */
#define SMC_SINE_FREQ_HZ 0.5f    /* 正弦频率（Hz），0.5Hz = 2s 一个周期 */
#define SMC_SINE_OFFSET_DEG 0.0f /* 相对上电位置的偏置（度） */
#define SMC_SOFT_START_S 2.0f    /* 幅值/电流限幅软启动时间（秒） */

/* ======================== 电流安全 ======================== */
#define SMC_CURRENT_LIMIT 2000.0f /* 电流限幅 counts（±16384 = ±3A；2000≈0.37A） */
#define SMC_CURRENT_SLEW 20000.0f /* 电流斜率限幅 counts/s（20000≈20 counts/ms） */
#define SMC_CMD_LPF 0.0f          /* 电流指令一阶低通：0=关闭，0.8=平滑 */
#define SMC_MAX_ERR_DEG 60.0f     /* 误差超过这个值直接停输出 */
#define SMC_MAX_SPEED_DPS 400.0f  /* 速度超过这个值直接停输出 */

/* ======================== SMC 参数 ========================
 * 滑模面: s = de + C*e
 * 控制律: u = J*(target_ddot + C*de + K*s + epsilon*sat(s/phi))
 * 等效 PD: Kp = J*K*C, Kd = J*(C+K)
 *
 * 回到 6020.csv 的稳定基线。上一版为了抑抖加的强速度低通/电流低通/
 * 低斜率引入了相位滞后，速度冲到接近 400、触发安全后 angle0 被重录，
 * target 不再是正弦。现在安全改为锁存，不再重录 angle0。
 * 先确认正弦/跟随恢复，再每次只动一个滤波参数做抑抖。
 */
#define SMC_C 8.0f         /* 滑模面系数：越大收敛越快，太大易抖 */
#define SMC_K 4.0f         /* 趋近律线性项：越大到达越快，太大易抖 */
#define SMC_EPSILON 120.0f /* 切换项幅值（counts）：抗扰/克服摩擦 */
#define SMC_J 1.0f         /* 等效增益：先 1.0，不要一上来给大 */
#define SMC_KA 1.0f        /* 目标加速度前馈缩放：1.0=全前馈 */
#define SMC_KFF 12.0f      /* 目标位置前馈 counts/deg：只跟 target 走，不放大测速噪声 */
#define SMC_KVF 3.0f       /* 目标速度前馈 counts/(deg/s)：补相位滞后，只跟 target */
#define SMC_BIAS 90.0f     /* 单边负载补偿 counts：上峰 0，下峰 -BIAS，补恒定向上负载 */
#define SMC_SAT_PHI 5.0f   /* 饱和函数边界层（deg/s）：越大越平滑 */
#define SMC_VEL_LPF 0.95f  /* 速度低通：0.95 更平滑，0.8 更快但更毛 */

/* ======================== 算法选择：A/B ========================
 * 0 = 线性 SMC（当前这版，含 KFF/KVF/BIAS）
 * 1 = PID + 前馈（同样的 KFF/KVF/KA，用积分消除上下峰不对称）
 * 先跑 PID+FF 做同一段 15°/0.5Hz 对比；数据说话，不盲目替换。
 */
#define SMC_USE_PID_FF 0
#define SMC_PID_KP 32.0f
#define SMC_PID_KI 15.0f
#define SMC_PID_KD 12.0f

void SMCDemoInit(void);
void SMCDemoTask(void);

#endif /* DEMO_SMC_GM6020_ENABLE */
#endif /* SMC_DEMO_H */
