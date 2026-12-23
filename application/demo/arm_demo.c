/**
 * @file arm_demo.c
 * @brief 4 轴机械臂舵机 demo(3×MG996R + 1×MG90S, DR16 遥控)
 *
 * 控制链路:
 *   DR16(DBUS) -> 摇杆归一化 -> 每关节"速度式"积分 -> 软限位/限位锁定 -> 50Hz PWM
 *
 * 为什么用"速度式"而不是"位置式":
 *   MG996R/MG90S 没有位置反馈, 摇杆松手后如果还用绝对角度指令, 机械臂会一直
 *   顶着目标角度较劲; 用速度式(摇杆推多少 = 每秒走多少 us), 松手就停在原地,
 *   舵机只维持保持力矩, 不会持续堵转。
 *
 * 关于"扭矩限制":
 *   这两款舵机**没有**电流/扭矩反馈引脚, 软件不可能读到真实堵转力矩。
 *   本文件能做的保护是三层:
 *     ① 软限位: 指令永远不出 [lo_us, hi_us];
 *     ② 限位判定: 指令顶到边界后仍持续推 -> 认为"到限位了", 锁死该方向并回退
 *        40us 卸力(这就是"超过安全值多少秒后不再听这个方向的指令");
 *     ③ 速率限制: 限制脉宽变化率, 降低换向电流冲击。
 *   真正的外界碰撞(比如机械臂打到桌子)只能靠电流采样或机械保护器,
 *   见 ARM_DEMO_README.md 的"还差什么"一节。
 */

#include "robot_def.h"
#include "arm_demo.h"

#if DEMO_ARM_ENABLE

#include "bsp_board.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "remote_control.h"

#include <math.h>

/* ==========================================================================
 * 单舵机最小验证(当前使用)
 *
 * 置 1 时: 完全不走遥控器, 只用 yaw 那一路(PA0 / TIM5_CH1)驱动一颗舵机,
 *          让它在 1500us 附近 ±333us(≈±30°)正弦摆动, 周期 4 秒, 一直摆。
 *   用途: 把"遥控 + 限位 + 多路"全部排除, 只剩 "PA0 出信号 → 舵机动"。
 *   验证通过后改成 0, 恢复遥控逻辑。
 * ========================================================================== */
#ifndef ARM_SERVO_TEST
#define ARM_SERVO_TEST 0
#endif

/* ==========================================================================
 * 多路自检(排线/信号定位用)
 *
 * 置 1 时: 上电后不响应遥控器, 而是把 4 路输出轮流慢慢摆一遍
 *          (每路 4 秒, 在 1100~1900us 之间来回扫), 同时打日志。
 *   用途: 舵机到底接在哪一路、信号有没有到, 看它哪一段动就知道了。
 *   确认完请改回 0。
 * ========================================================================== */
#ifndef ARM_DIAG_SWEEP
#define ARM_DIAG_SWEEP 0
#endif

/* ==========================================================================
 * 用户标定区 —— 换机械臂/换安装方向, 只改这里
 * ========================================================================== */

/* 关节序号 = 接线顺序: PWM1 / PWM2 / PWM3 / PWM4 */
typedef enum
{
    ARM_J_YAW = 0, /* 底座 yaw 旋转 */
    ARM_J_FWD,     /* 前后伸缩/肩关节 */
    ARM_J_LIFT,    /* 连杆上下抬升 */
    ARM_J_GRIP,    /* 夹爪(MG90S) */
    ARM_J_CNT
} ArmJoint_e;

/* 摇杆原始值范围: DBUS 通道 364~1684, 中位 1024, 减去偏置后 ±660 */
#define ARM_STICK_MAX 660.0f

/* 摇杆死区(原始值), 小于它的抖动不产生运动 */
#define ARM_STICK_DEADBAND 30

/* 上电互锁: 四个摇杆都要回中(±80)并保持 300ms, 才允许舵机运动 */
#define ARM_ARM_CENTER_BAND 80
#define ARM_ARM_HOLD_MS 300.0f

/* 接近限位前的"减速带"(us): 越靠近限位速度越低, 减少撞限位的冲击 */
#define ARM_LIMIT_ZONE_US 150.0f

/* 反向推过这个原始值才算"我要往回走", 用来解除限位锁 */
#define ARM_UNLOCK_STICK 150
#define ARM_UNLOCK_NORM (ARM_UNLOCK_STICK / ARM_STICK_MAX)

/* 输出级额外限速(相对指令速率的倍数): 只用来软化"回退 40us"这种阶跃 */
#define ARM_OUT_SLEW_GAIN 2.0f

/* 状态日志周期(ms) */
#define ARM_STATUS_LOG_MS 500.0f

/* --------------------------------------------------------------------------
 * 关节参数表
 *
 *   pwm : 板载 PWM1~PWM4 (PE9 / PE13 / PA0 / PA2)
 *   axis: 0=左横 1=左纵 2=右横 3=右纵
 *   dir : +1 摇杆正向 = 脉宽增大; 装反了就把这一项改成 -1
 *   lo/hi: 软限位(us), **必须比机械限位小 30~50us**, 否则舵机会顶死堵转
 *   rate : 最大脉宽变化率(us/s), 1000us/s 约等于 180°/s
 * -------------------------------------------------------------------------- */
typedef struct
{
    const char *name;
    BoardPWMChannel_e pwm;
    uint8_t axis;
    int8_t dir;
    uint16_t lo_us;
    uint16_t hi_us;
    uint16_t boot_us;
    float rate_us_s;
    float lock_ms;
    float backoff_us;
} ArmJointCfg;

static const ArmJointCfg arm_cfg[ARM_J_CNT] =
{
    /* 关节      板载输出       轴 方向  下限  上限  上电  速率(us/s)  锁定(ms)  回退(us) */
    [ARM_J_YAW]  = {"yaw",  BOARD_PWM_3, 0, +1, 1000, 2000, 1500, 1000.0f, 400.0f, 40.0f},
    [ARM_J_FWD]  = {"fwd",  BOARD_PWM_4, 1, +1, 1000, 2000, 1500,  900.0f, 400.0f, 40.0f},
    [ARM_J_LIFT] = {"lift", BOARD_PWM_1, 3, +1, 1000, 2000, 1500,  900.0f, 400.0f, 40.0f},
    [ARM_J_GRIP] = {"grip", BOARD_PWM_2, 2, +1, 1100, 1900, 1500,  700.0f, 600.0f, 20.0f},
};

/* --------------------------------------------------------------------------
 * 运行时状态
 * -------------------------------------------------------------------------- */
typedef struct
{
    TIM_HandleTypeDef *htim;
    uint32_t ch;
    float target;  /* 期望脉宽(us) */
    float out;     /* 实际下发脉宽(us), 经输出限速 */
    float sat_hi;  /* 顶在上限并继续推的累计时间(s) */
    float sat_lo;  /* 顶在下限并继续推的累计时间(s) */
    uint8_t lock_hi;
    uint8_t lock_lo;
} ArmJointState;

static ArmJointState arm_st[ARM_J_CNT];
static RC_ctrl_t *arm_rc;

static uint8_t arm_armed;     /* 1: 摇杆已回中, 允许运动 */
static float arm_center_ms;   /* 回中累计时间 */
static float arm_last_ms;     /* 上一周期时间戳 */
static float arm_log_ms;      /* 日志节流 */
static uint8_t arm_offline_logged;

/**
 * @brief 摇杆原始值 -> [-1, 1], 带死区和饱和
 */
static float StickNorm(int16_t v)
{
    float x = (float)v;

    if (x > (float)ARM_STICK_DEADBAND)
        x -= (float)ARM_STICK_DEADBAND;
    else if (x < -(float)ARM_STICK_DEADBAND)
        x += (float)ARM_STICK_DEADBAND;
    else
        return 0.0f;

    x /= (ARM_STICK_MAX - (float)ARM_STICK_DEADBAND);

    if (x > 1.0f)
        x = 1.0f;
    if (x < -1.0f)
        x = -1.0f;

    return x;
}

void ArmDemoInit(void)
{
    for (uint8_t i = 0; i < ARM_J_CNT; i++)
    {
        const ArmJointCfg *cfg = &arm_cfg[i];
        ArmJointState *st = &arm_st[i];
        uint32_t ch = 0;

        st->htim = BoardPWMGetHandle(cfg->pwm, &ch);
        st->ch = ch;
        st->target = (float)cfg->boot_us;
        st->out = (float)cfg->boot_us;
        st->sat_hi = 0.0f;
        st->sat_lo = 0.0f;
        st->lock_hi = 0;
        st->lock_lo = 0;

        if (st->htim == NULL)
        {
            LOGERROR("[arm] %s: pwm handle is NULL", cfg->name);
            continue;
        }

        /* 先把比较值写成上电姿态, 再启动通道: 第一帧就是合法脉宽,
         * 不会出现"0us 窄脉冲"把舵机打到一边的情况 */
        __HAL_TIM_SET_COMPARE(st->htim, st->ch, (uint32_t)cfg->boot_us);
        HAL_TIM_PWM_Start(st->htim, st->ch);
    }

    /* DR16: S.BUS 口 -> 板载 SBUS(UART5/PD2), DBUS 100k 8E1 */
    arm_rc = RemoteControlInit(BOARD_UART5);

    arm_last_ms = DWT_GetTimeline_ms();
    arm_log_ms = arm_last_ms;
    arm_center_ms = 0.0f;
    arm_armed = 0;
    arm_offline_logged = 0;

    LOGINFO("[arm] servo pwm started: pwm1/2=PE9/PE13(tim1) pwm3/4=PA0/PA2(tim5), 50Hz");
    LOGINFO("[arm] boot pose = center(1500us), waiting for sticks centered (300ms)");
    LOGWARNING("[arm] POWER: board 5V is 2A max, 4 servos need external 6V BEC!");
}

void ArmDemoTask(void)
{
    float now = DWT_GetTimeline_ms();
    float dt = (now - arm_last_ms) * 0.001f;
    uint8_t online;
    int16_t stick[4];
    uint8_t lock_bits = 0;

    arm_last_ms = now;
    if (dt <= 0.0f || dt > 0.1f)
        dt = 0.01f; /* 任务被拖慢时不让积分突变 */

#if ARM_SERVO_TEST
    /* ---------------- 单舵机最小验证: PA0 上 ±30° 正弦摆动 ----------------
     * 1500us 是中位, ±333us ≈ ±30°(180° 舵机 500~2500us 对应 180°)
     * 周期 4 秒: 中心 → +30° → 中心 → -30° → 中心, 一直重复。
     * 这段时间完全不看遥控器, 也不受限位/速率逻辑影响。 */
    {
        static float test_t = 0.0f;
        static float test_log = 0.0f;
        ArmJointState *st = &arm_st[ARM_J_YAW];
        float us;

        if (st->htim == NULL)
            return;

        test_t += dt;
        us = 1500.0f + 333.0f * sinf(6.2831853f * test_t / 4.0f); /* ±333us, 4s */

        st->target = us;
        st->out = us;
        __HAL_TIM_SET_COMPARE(st->htim, st->ch, (uint32_t)(us + 0.5f));

        if ((now - test_log) >= 1000.0f)
        {
            test_log = now;
            LOGINFO("[arm][TEST] PA0 pulse = %d us  (1500 +/- 333us, about +/-30deg)", (int)us);
        }
        return;
    }
#endif /* ARM_SERVO_TEST */

#if ARM_DIAG_SWEEP
    /* ---------------- 自检: 4 路轮流慢摆 ----------------
     * 上电自动跑一次; 之后随时按板载用户按键(PA15)可以重跑, 不用掐时间。
     * 每路 4 秒, 在 1100~1900us 之间来回扫(约 ±72°), 幅度大, 一眼能看出来。 */
    {
        static uint8_t diag_i = 0;
        static float diag_t = 0.0f;
        static uint8_t diag_busy = 1; /* 上电先跑一遍 */
        static float key_ms = -1000.0f;

        if (BoardKeyPressed() && (now - key_ms) > 800.0f)
        {
            key_ms = now;
            diag_i = 0;
            diag_t = 0.0f;
            diag_busy = 1;
            LOGINFO("[arm][DIAG] key pressed -> sweep again");
        }

        if (diag_busy)
        {
            if (diag_i >= (uint8_t)ARM_J_CNT)
            {
                diag_busy = 0;
                for (uint8_t k = 0; k < ARM_J_CNT; k++)
                {
                    if (arm_st[k].htim == NULL)
                        continue;
                    arm_st[k].target = 1500.0f;
                    arm_st[k].out = 1500.0f;
                    __HAL_TIM_SET_COMPARE(arm_st[k].htim, arm_st[k].ch, 1500U);
                }
                LOGINFO("[arm][DIAG] sweep finished, back to remote control");
            }
            else
            {
                float ph, tri, us;

                if (diag_t == 0.0f)
                    LOGINFO("[arm][DIAG] sweeping %s (channel %d), watch the servo",
                            arm_cfg[diag_i].name, (int)diag_i + 1);

                diag_t += dt;
                ph = fmodf(diag_t, 2.0f) / 2.0f;                              /* 0~1, 周期 2s */
                tri = (ph < 0.5f) ? (ph * 4.0f - 1.0f) : (3.0f - ph * 4.0f); /* -1~1 */
                us = 1500.0f + tri * 400.0f;                                  /* 1100~1900us */

                for (uint8_t k = 0; k < ARM_J_CNT; k++)
                {
                    ArmJointState *st = &arm_st[k];
                    if (st->htim == NULL)
                        continue;
                    st->target = (k == diag_i) ? us : 1500.0f;
                    st->out = st->target;
                    __HAL_TIM_SET_COMPARE(st->htim, st->ch, (uint32_t)(st->out + 0.5f));
                }

                if (diag_t >= 4.0f)
                {
                    diag_i++;
                    diag_t = 0.0f;
                }
                return; /* 自检期间不响应遥控器 */
            }
        }
    }
#endif /* ARM_DIAG_SWEEP */

    online = RemoteControlIsOnline();

    if (arm_rc != NULL)
    {
        stick[0] = arm_rc->rc.rocker_l_;  /* 左横 */
        stick[1] = arm_rc->rc.rocker_l1;  /* 左纵 */
        stick[2] = arm_rc->rc.rocker_r_;  /* 右横 */
        stick[3] = arm_rc->rc.rocker_r1;  /* 右纵 */
    }
    else
    {
        stick[0] = 0;
        stick[1] = 0;
        stick[2] = 0;
        stick[3] = 0;
    }

    /* ---------------- 遥控器在线状态 + 上电回中互锁 ---------------- */
    if (!online)
    {
        /* 掉线: 冻结目标(指令保持不变), 舵机继续保持在原位, 不会掉臂 */
        arm_armed = 0;
        arm_center_ms = 0.0f;

        if (!arm_offline_logged)
        {
            arm_offline_logged = 1;
            LOGWARNING("[arm] rc offline -> motion frozen (servos hold position)");
        }
    }
    else
    {
        int16_t amax = 0;

        if (arm_offline_logged)
        {
            arm_offline_logged = 0;
            LOGINFO("[arm] rc online");
        }

        for (uint8_t i = 0; i < 4; i++)
        {
            int16_t v = (stick[i] < 0) ? (int16_t)(-stick[i]) : stick[i];
            if (v > amax)
                amax = v;
        }

        if (!arm_armed)
        {
            if (amax <= ARM_ARM_CENTER_BAND)
                arm_center_ms += dt * 1000.0f;
            else
                arm_center_ms = 0.0f;

            if (arm_center_ms >= ARM_ARM_HOLD_MS)
            {
                arm_armed = 1;
                LOGINFO("[arm] sticks centered -> ARMED, servos enabled");
            }
        }
    }

    /* ---------------- 逐关节: 摇杆 -> 目标脉宽 -> 限位保护 ---------------- */
    for (uint8_t i = 0; i < ARM_J_CNT; i++)
    {
        const ArmJointCfg *cfg = &arm_cfg[i];
        ArmJointState *st = &arm_st[i];
        const float hi = (float)cfg->hi_us;
        const float lo = (float)cfg->lo_us;
        float n, n_cmd, vel, d, step;

        if (st->htim == NULL)
            continue;

        n = arm_armed ? (StickNorm(stick[cfg->axis]) * (float)cfg->dir) : 0.0f;
        n_cmd = n;

        /* 限位锁: 锁住的方向直接吃掉指令; 反向推过阈值才解锁(反向立刻响应) */
        if (st->lock_hi)
        {
            if (n < -ARM_UNLOCK_NORM)
            {
                st->lock_hi = 0;
                st->sat_hi = 0.0f;
                LOGINFO("[arm] %s upper limit unlocked", cfg->name);
            }
            else if (n > 0.0f)
            {
                n_cmd = 0.0f;
            }
        }

        if (st->lock_lo)
        {
            if (n > ARM_UNLOCK_NORM)
            {
                st->lock_lo = 0;
                st->sat_lo = 0.0f;
                LOGINFO("[arm] %s lower limit unlocked", cfg->name);
            }
            else if (n < 0.0f)
            {
                n_cmd = 0.0f;
            }
        }

        /* 速度式积分: 越靠近限位速度越低(减速带) */
        vel = n_cmd * cfg->rate_us_s;
        if (vel > 0.0f)
        {
            d = hi - st->target;
            if (d < ARM_LIMIT_ZONE_US)
                vel *= (d / ARM_LIMIT_ZONE_US);
        }
        else if (vel < 0.0f)
        {
            d = st->target - lo;
            if (d < ARM_LIMIT_ZONE_US)
                vel *= (d / ARM_LIMIT_ZONE_US);
        }

        st->target += vel * dt;
        if (st->target > hi)
            st->target = hi;
        if (st->target < lo)
            st->target = lo;

        /* 限位判定: 已经顶在边界上, 摇杆还在往这个方向推 */
        if (n_cmd > 0.0f && st->target >= hi - 0.5f)
            st->sat_hi += dt;
        else
            st->sat_hi = 0.0f;

        if (n_cmd < 0.0f && st->target <= lo + 0.5f)
            st->sat_lo += dt;
        else
            st->sat_lo = 0.0f;

        if (!st->lock_hi && (st->sat_hi * 1000.0f) >= cfg->lock_ms)
        {
            st->lock_hi = 1;
            st->sat_hi = 0.0f;
            st->target = hi - cfg->backoff_us; /* 回退一点, 卸掉顶死的力 */
            LOGWARNING("[arm] %s hit UPPER soft limit -> locked, back off %dus",
                       cfg->name, (int)cfg->backoff_us);
        }

        if (!st->lock_lo && (st->sat_lo * 1000.0f) >= cfg->lock_ms)
        {
            st->lock_lo = 1;
            st->sat_lo = 0.0f;
            st->target = lo + cfg->backoff_us;
            LOGWARNING("[arm] %s hit LOWER soft limit -> locked, back off %dus",
                       cfg->name, (int)cfg->backoff_us);
        }

        /* 输出限速: 正常运动不额外滞后, 只软化回退这种阶跃 */
        step = cfg->rate_us_s * ARM_OUT_SLEW_GAIN * dt;
        d = st->target - st->out;
        if (d > step)
            d = step;
        else if (d < -step)
            d = -step;
        st->out += d;

        __HAL_TIM_SET_COMPARE(st->htim, st->ch, (uint32_t)(st->out + 0.5f));

        if (st->lock_hi)
            lock_bits |= (uint8_t)(1u << i);
        if (st->lock_lo)
            lock_bits |= (uint8_t)(1u << (i + 4u));
    }

    /* ---------------- 状态日志(2Hz) ---------------- */
    if ((now - arm_log_ms) >= ARM_STATUS_LOG_MS)
    {
        arm_log_ms = now;
        LOGINFO("[arm] rc=%d armed=%d l=%d/%d r=%d/%d | out %d %d %d %d | lock=%02X",
                (int)online, (int)arm_armed,
                (int)stick[0], (int)stick[1], (int)stick[2], (int)stick[3],
                (int)arm_st[0].out, (int)arm_st[1].out,
                (int)arm_st[2].out, (int)arm_st[3].out,
                (int)lock_bits);
    }
}

#endif /* DEMO_ARM_ENABLE */
