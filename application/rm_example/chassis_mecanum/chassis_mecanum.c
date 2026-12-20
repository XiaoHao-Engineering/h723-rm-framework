#include "chassis_mecanum.h"
#include "bsp_log.h"
#include "daemon.h"
#include "general_def.h"

#include <math.h>

/* C620 反馈电流原始量程 ±16384 对应 ±20A */
#define C620_RAW_TO_AMP (20.0f / 16384.0f)

static DJIMotorInstance *mecanum_motor[MECANUM_WHEEL_CNT];
static const uint8_t mecanum_id[MECANUM_WHEEL_CNT] = {
    MECANUM_ID_FR, MECANUM_ID_FL, MECANUM_ID_RL, MECANUM_ID_RR};
static const int8_t mecanum_rev[MECANUM_WHEEL_CNT] = {
    MECANUM_REV_FR, MECANUM_REV_FL, MECANUM_REV_RL, MECANUM_REV_RR};

static float mecanum_ref_rpm[MECANUM_WHEEL_CNT];
static float mecanum_vx, mecanum_vy, mecanum_omega;

/* 麦轮逆解(O 型布局，参考 C-Board): 底盘速度(x前 y左 omega逆时针) -> 各轮线速度(m/s) */
static void MecanumInverse(float vx, float vy, float omega, float *wheel)
{
    const float k = 0.5f * (MECANUM_WHEELBASE + MECANUM_TRACK);

    wheel[MECANUM_FR] = vx + vy + k * omega; /* ID=1 第 I 象限(右前) */
    wheel[MECANUM_FL] = vx - vy - k * omega; /* ID=2 第 II 象限(左前) */
    wheel[MECANUM_RL] = vx + vy - k * omega; /* ID=3 第 III 象限(左后) */
    wheel[MECANUM_RR] = vx - vy + k * omega; /* ID=4 第 IV 象限(右后) */
}

/* 麦轮正解(参考 C-Board): 各轮线速度(m/s) -> 底盘速度 */
static void MecanumForward(const float *wheel, float *vx, float *vy, float *omega)
{
    const float k = 0.5f * (MECANUM_WHEELBASE + MECANUM_TRACK);

    *vx = 0.25f * (wheel[MECANUM_FL] + wheel[MECANUM_FR] + wheel[MECANUM_RL] + wheel[MECANUM_RR]);
    *vy = 0.25f * (-wheel[MECANUM_FL] + wheel[MECANUM_FR] + wheel[MECANUM_RL] - wheel[MECANUM_RR]);
    *omega = (-wheel[MECANUM_FL] + wheel[MECANUM_FR] - wheel[MECANUM_RL] + wheel[MECANUM_RR]) / (4.0f * k);
}

/* 轮线速度(m/s) -> 电机转子 rpm */
static float MecanumLinearToRpm(float v)
{
    return v / (2.0f * PI * MECANUM_WHEEL_R) * 60.0f * MECANUM_RATIO;
}

void ChassisMecanumInit(void)
{
    /* C620 内置硬件电流环，底盘只开 SPEED_LOOP，避免外加纯 P 软件电流环导致出力折损。
     * current_PID.MaxOut 仍填入满量程，供 dji_motor 失控看门狗做阈值参考。
     * 电机正反转统一由本模块 mecanum_rev[] 处理，不启用 motor/feedback_reverse_flag，
     * 避免多次翻转或与 dji_motor 内部标志冲突。 */
    Motor_Init_Config_s cfg = {
        .can_init_config.can_handle = MECANUM_CAN_BUS,
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = MECANUM_SPEED_KP,
                .Ki = MECANUM_SPEED_KI,
                .Kd = MECANUM_SPEED_KD,
                .IntegralLimit = MECANUM_SPEED_MAX_IOUT,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = MECANUM_SPEED_MAX_OUT,
            },
            .current_PID = {
                .MaxOut = MECANUM_SPEED_MAX_OUT,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
        },
        .motor_type = M3508,
    };

    for (uint8_t i = 0; i < MECANUM_WHEEL_CNT; ++i)
    {
        /* DJIMotorInit() 会把算出的 rx_id 写回 config, 复用结构体时必须清零 */
        cfg.can_init_config.rx_id = 0;
        cfg.can_init_config.tx_id = mecanum_id[i];

        mecanum_motor[i] = DJIMotorInit(&cfg);
        mecanum_ref_rpm[i] = 0.0f;
    }

    ChassisMecanumStop();
    LOGINFO("[mecanum] 4-wheel chassis init done (CAN1, FR=%d FL=%d RL=%d RR=%d)",
            MECANUM_ID_FR, MECANUM_ID_FL, MECANUM_ID_RL, MECANUM_ID_RR);
}

void ChassisMecanumSetVelocity(float vx, float vy, float omega)
{
    float wheel[MECANUM_WHEEL_CNT];
    float vmax = 0.0f;

    LIMIT_MIN_MAX(vx, -MECANUM_MAX_VX, MECANUM_MAX_VX);
    LIMIT_MIN_MAX(vy, -MECANUM_MAX_VY, MECANUM_MAX_VY);
    LIMIT_MIN_MAX(omega, -MECANUM_MAX_W, MECANUM_MAX_W);

    mecanum_vx = vx;
    mecanum_vy = vy;
    mecanum_omega = omega;

    MecanumInverse(vx, vy, omega, wheel);

    for (uint8_t i = 0; i < MECANUM_WHEEL_CNT; ++i)
    {
        const float v = fabsf(wheel[i]);
        if (v > vmax)
            vmax = v;
    }

    /* 超出单轮上限按比例缩放，保持平移/自转合成方向 */
    const float scale = (vmax > MECANUM_MAX_WHEEL_SPEED) ? (MECANUM_MAX_WHEEL_SPEED / vmax) : 1.0f;

    for (uint8_t i = 0; i < MECANUM_WHEEL_CNT; ++i)
        mecanum_ref_rpm[i] = MecanumLinearToRpm(wheel[i] * scale);
}

void ChassisMecanumGetVelocity(float *vx, float *vy, float *omega)
{
    float wheel[MECANUM_WHEEL_CNT];

    for (uint8_t i = 0; i < MECANUM_WHEEL_CNT; ++i)
    {
        /* speed_aps: 转子 deg/s -> 乘安装方向 rev -> 轮线速度 m/s */
        const float rpm = (mecanum_motor[i]->measure.speed_aps / RPM_2_ANGLE_PER_SEC) * (float)mecanum_rev[i];
        wheel[i] = rpm / MECANUM_RATIO / 60.0f * (2.0f * PI * MECANUM_WHEEL_R);
    }

    MecanumForward(wheel, vx, vy, omega);
}

void ChassisMecanumTask(void)
{
    float scale = 1.0f;

    /* 可选粗估功率限幅(默认关闭；比赛请使用 modules/power_control 电流钩子) */
    if (MECANUM_POWER_MAX > 0.0f)
    {
        float power = 0.0f;
        for (uint8_t i = 0; i < MECANUM_WHEEL_CNT; ++i)
        {
            const float cur_amp = fabsf((float)mecanum_motor[i]->measure.real_current) * C620_RAW_TO_AMP;
            power += cur_amp * MECANUM_VOLTAGE;
        }

        if (power > MECANUM_POWER_MAX)
            scale = MECANUM_POWER_MAX / power;
    }

    for (uint8_t i = 0; i < MECANUM_WHEEL_CNT; ++i)
    {
        const float ref_aps = mecanum_ref_rpm[i] * scale * RPM_2_ANGLE_PER_SEC * (float)mecanum_rev[i];
        DJIMotorSetRef(mecanum_motor[i], ref_aps);
        DJIMotorEnable(mecanum_motor[i]); /* 失控锁存期间驱动会拒绝使能 */
    }
}

void ChassisMecanumStop(void)
{
    for (uint8_t i = 0; i < MECANUM_WHEEL_CNT; ++i)
    {
        mecanum_ref_rpm[i] = 0.0f;
        DJIMotorSetRef(mecanum_motor[i], 0.0f);
        /* DJIMotorStop 会复位失控锁存，自动停机不能代替人工复位。 */
        if (!mecanum_motor[i]->runaway_latch)
            DJIMotorStop(mecanum_motor[i]);
    }
}

uint8_t ChassisMecanumIsOnline(void)
{
    for (uint8_t i = 0; i < MECANUM_WHEEL_CNT; ++i)
    {
        if (mecanum_motor[i] == NULL || mecanum_motor[i]->daemon == NULL ||
            !DaemonIsOnline(mecanum_motor[i]->daemon))
            return 0;
    }
    return 1;
}

DJIMotorInstance **ChassisMecanumGetMotors(void)
{
    return mecanum_motor;
}
