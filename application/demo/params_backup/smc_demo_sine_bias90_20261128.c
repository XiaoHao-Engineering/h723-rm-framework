/**
 * @file smc_demo.c
 * @brief 单台 GM6020 + 正弦目标 + SMC 跟踪 demo（开环电流模式）
 *
 * 数据流：
 *   user_waveform 产生 sin(2πft)
 *     -> target = angle0 + amp*sin
 *     -> SMC 计算电流 counts
 *     -> 电流限幅/斜率限幅
 *     -> DJIMotorControl() 的输出钩子写 current_cmd
 *     -> 电机模块统一发 0x1FF
 *
 * 注意：SMC 运行在 1kHz 的 MotorTask 里（通过 DJIMotor 的输出钩子），
 *       不新增定时器/中断，不会造成中断风暴。
 */

#include "smc_demo.h"

#if DEMO_SMC_GM6020_ENABLE

#include "dji_motor.h"
#include "user_waveform.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "vofa.h"
#include "bsp_board.h"

#include <math.h>

#define SMC_TWO_PI 6.28318531f

static DJIMotorInstance *smc_motor;
static WAVEFORM_DRIVES smc_wave;

static float smc_angle0;   /* 上电/重新上线时的角度基准 */
static float smc_vel_f;    /* 滤波后的角速度 deg/s */
static float smc_cmd;      /* 上一拍电流指令 counts */
static float smc_time;     /* 软启动计时 s */
static uint8_t smc_ready;  /* 已记录 angle0 */
static uint8_t smc_fault;  /* 安全故障锁存：1=已停机，需重新上电 */
static float pid_integ;    /* PID+FF 模式的误差积分 */

/* 给 VOFA/日志用的观测值 */
static float smc_target;
static float smc_actual;
static float smc_error;
static float smc_speed;

static void SMCDemoOutputHook(void);

#if !SMC_USE_PID_FF
static float SMC_Sat(float x)
{
    if (x > 1.0f)
        return 1.0f;
    if (x < -1.0f)
        return -1.0f;
    return x;
}
#endif

void SMCDemoInit(void)
{
    Motor_Init_Config_s cfg = {
        .motor_type = GM6020,
        .can_init_config = {
            .can_handle = SMC_DEMO_CAN,
            .tx_id = SMC_DEMO_ID,
            .rx_id = 0, /* GM6020 由模块自动算成 0x204+id */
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
            /* OPEN_LOOP 下 PID 不参与计算, 但 current_PID.MaxOut 会被
             * DJI_RunawayGuard 当作"电流上限"读取; 若为 0 会在 300ms 后
             * 误判 "ref=0 但电流饱和" 而强制停机, 所以这里设成电流限幅值。 */
            .current_PID = {.Improve = PID_IMPROVE_NONE, .Kp = 0, .Ki = 0, .Kd = 0,
                            .MaxOut = SMC_CURRENT_LIMIT},
            .speed_PID = {.Improve = PID_IMPROVE_NONE, .Kp = 0, .Ki = 0, .Kd = 0,
                          .MaxOut = SMC_CURRENT_LIMIT},
            .angle_PID = {.Improve = PID_IMPROVE_NONE, .Kp = 0, .Ki = 0, .Kd = 0,
                          .MaxOut = SMC_CURRENT_LIMIT},
        },
    };

    smc_motor = DJIMotorInit(&cfg);
    if (smc_motor == NULL)
    {
        LOGERROR("[smc] DJIMotorInit failed");
        return;
    }

    Waveform_Init(&smc_wave, 0.001f); /* MotorTask = 1kHz */
    Waveform_Set_Sine(&smc_wave, 1.0f, SMC_SINE_FREQ_HZ, 0.0f);
    Waveform_Set_Limit(&smc_wave, -1.0f, 1.0f);

    smc_angle0 = 0.0f;
    smc_vel_f = 0.0f;
    smc_cmd = 0.0f;
    smc_time = 0.0f;
    smc_ready = 0;
    smc_fault = 0;
    pid_integ = 0.0f;

    /* 在所有电机 PID 算完、写 CAN 之前调用 */
    DJIMotorRegisterOutputHook(SMCDemoOutputHook);

    LOGINFO("[smc] GM6020 id=%d registered, open-loop current SMC", SMC_DEMO_ID);
    LOGINFO("[smc] sine: amp=%d deg, freq=%d mHz, current limit=%d counts",
            (int)SMC_SINE_AMP_DEG, (int)(SMC_SINE_FREQ_HZ * 1000.0f),
            (int)SMC_CURRENT_LIMIT);
}

static void SMCDemoOutputHook(void)
{
    if (smc_motor == NULL)
        return;

    /* 反馈没上线：不输出，等第一帧再建立角度基准 */
    if (smc_motor->daemon == NULL || DaemonIsOnline(smc_motor->daemon) == 0)
    {
        smc_motor->current_cmd = 0.0f;
        smc_ready = 0;
        return;
    }

    const float actual = smc_motor->measure.total_angle;

    if (!smc_ready)
    {
        /* 安全故障后锁存：不再重录 angle0/重置波形，否则 target 会跟着 actual 跳，
         * 表现为"目标不是正弦 + 跟随越来越差"。必须重新上电才恢复。 */
        if (smc_fault)
        {
            smc_motor->current_cmd = 0.0f;
            smc_cmd = 0.0f;
            /* 故障后也刷新实际/速度，VOFA 不会看起来“串口断了”，
             * 而是能看到电机停住/滑行的真实状态。 */
            smc_actual = actual;
            smc_speed = smc_vel_f;
            smc_error = smc_target - actual;
            return;
        }

        smc_angle0 = actual;
        smc_vel_f = 0.0f;
        smc_cmd = 0.0f;
        smc_time = 0.0f;
        smc_ready = 1;
        Waveform_Reset(&smc_wave);
        LOGINFO("[smc] motor online, angle0=%d deg", (int)actual);
    }

    const float dt = 0.001f; /* MotorTask 1kHz */
    smc_time += dt;

    /* 软启动：幅值和电流限幅同时从 0 平滑升到目标，避免上电冲击 */
    float k = smc_time / SMC_SOFT_START_S;
    if (k > 1.0f)
        k = 1.0f;
    const float soft = k * k * (3.0f - 2.0f * k); /* smoothstep */

    const float amp = SMC_SINE_AMP_DEG * soft;
    const float s = Waveform_Update(&smc_wave); /* -1..1 */
    const float phase = smc_wave.phase;
    const float w = SMC_TWO_PI * SMC_SINE_FREQ_HZ;

    const float target = smc_angle0 + SMC_SINE_OFFSET_DEG + amp * s;
    const float target_dot = amp * w * cosf(SMC_TWO_PI * phase);
    const float target_ddot = -amp * w * w * sinf(SMC_TWO_PI * phase);

    /* 速度用模块已经低通过的 speed_aps（deg/s），再做一次一阶低通压毛刺 */
    smc_vel_f = SMC_VEL_LPF * smc_vel_f + (1.0f - SMC_VEL_LPF) * smc_motor->measure.speed_aps;

    const float e = target - actual;
    const float de = target_dot - smc_vel_f;

    /* 先更新观测值：这样即使下面安全锁存，VOFA 也能看到故障瞬间的
     * target/actual/error/speed，而不是冻结在上一拍。 */
    smc_target = target;
    smc_actual = actual;
    smc_error = e;
    smc_speed = smc_vel_f;

    /* 安全：误差/速度异常直接断输出并锁存，不再重录 angle0（避免 target 跳变） */
    if (fabsf(e) > SMC_MAX_ERR_DEG || fabsf(smc_vel_f) > SMC_MAX_SPEED_DPS)
    {
        smc_cmd = 0.0f;
        smc_motor->current_cmd = 0.0f;
        smc_ready = 0;
        smc_fault = 1;
        pid_integ = 0.0f;

        static float last_warn;
        const float now = DWT_GetTimeline_ms();
        if (now - last_warn > 1000.0f)
        {
            last_warn = now;
            LOGWARNING("[smc] safety latched: err=%d deg, speed=%d deg/s, power cycle",
                       (int)e, (int)smc_vel_f);
        }
        return;
    }

    float u;

#if SMC_USE_PID_FF
    /* PID + 前馈：积分负责消除恒定向上负载造成的上下峰不对称。
     * 与 SMC 用同一套 KFF/KVF/KA 和同一套限幅/斜率，保证 A/B 公平。 */
    pid_integ += e * dt;
    const float integ_lim = SMC_CURRENT_LIMIT / SMC_PID_KI;
    if (pid_integ > integ_lim)
        pid_integ = integ_lim;
    if (pid_integ < -integ_lim)
        pid_integ = -integ_lim;

    u = SMC_PID_KP * e + SMC_PID_KI * pid_integ + SMC_PID_KD * de
        + SMC_KA * target_ddot + SMC_KFF * (amp * s) + SMC_KVF * target_dot;
#else
    /* 线性 SMC + 前馈 */
    const float surf = de + SMC_C * e;
    const float sat = SMC_Sat(surf / SMC_SAT_PHI);
    u = SMC_J * (SMC_KA * target_ddot + SMC_C * de + SMC_K * surf + SMC_EPSILON * sat);
    u += SMC_KFF * (amp * s);
    u += SMC_KVF * target_dot;
    u += SMC_BIAS * (s - 1.0f) * 0.5f;
#endif

    /* 电流限幅（随软启动一起长） */
    const float lim = SMC_CURRENT_LIMIT * soft;
    if (u > lim)
        u = lim;
    if (u < -lim)
        u = -lim;

    /* 电流斜率限幅：防止任何一拍突变 */
    const float max_step = SMC_CURRENT_SLEW * dt;
    if (u > smc_cmd + max_step)
        u = smc_cmd + max_step;
    if (u < smc_cmd - max_step)
        u = smc_cmd - max_step;

    /* 一阶低通：再压一层切换项/测速量化带来的高频毛刺 */
    smc_cmd = SMC_CMD_LPF * smc_cmd + (1.0f - SMC_CMD_LPF) * u;
    smc_motor->current_cmd = smc_cmd;
}

void SMCDemoTask(void)
{
    static float last_vofa;
    static float last_log;

    const float now = DWT_GetTimeline_ms();

    /* VOFA+ 50Hz：target / actual / error / current / speed / actual_current */
    if (now - last_vofa >= 20.0f)
    {
        last_vofa = now;
        float send[6] = {
            smc_target,
            smc_actual,
            smc_error,
            smc_cmd,
            smc_speed,
            (smc_motor != NULL) ? smc_motor->measure.real_current : 0.0f,
        };
        vofa_justfloat_output(send, 6, BOARD_USART1);
    }

    /* 1Hz 日志：确认在线/跟随趋势 */
    if (now - last_log >= 1000.0f)
    {
        last_log = now;
        LOGINFO("[smc] tgt=%d act=%d err=%d cmd=%d spd=%d",
                (int)smc_target, (int)smc_actual, (int)smc_error,
                (int)smc_cmd, (int)smc_speed);
    }
}

#endif /* DEMO_SMC_GM6020_ENABLE */
