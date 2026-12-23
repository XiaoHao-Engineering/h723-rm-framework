/**
 * @file gimbal.c
 * @brief 重装云台与夹爪应用
 *
 * 电机分布：
 *   - CAN2 (0x200 一拖四组，位置闭环，待辨识):
 *       * X 轴龙门架前后移动 : M3508 (C620, ID=1, RX=0x201, 3591:187)
 *       * Y 轴夹爪小幅抬升   : M2006 (C610, ID=2, RX=0x202, 36:1)
 *   - CAN3 (0x3FE 一拖四组，已辨识验收 1 kHz 双环 SI 参数):
 *       * X 轴夹爪           : DM4310 V1.1 V2 (ID=1, RX=0x301)
 *       * 2 x DM8009P 暂未装车，不注册、不占帧
 *
 * 并发与安全：
 *   - CAN3 DM4310 控制律运行在 1 kHz StartMOTORTASK (通过 DM1to4RegisterOutputHook)，
 *     与 100 Hz GimbalTask 之间仅通过短临界区快照交互命令与遥测，杜绝撕裂。
 *   - 1 kHz 钩子独立检查指令超时（CLAW_CMD_TIMEOUT_MS），防止 100 Hz 任务卡死时旧目标保持。
 *   - 缺消息/离线仅停机不自动清故障，仅人工急停（manual_fault_reset=1）且故障条件消失时才清锁。
 *   - 未辨识的 X/Y 轴受 GIMBAL_X_PID_TUNED / GIMBAL_Y_PID_TUNED 门控，默认强制零电流。
 */

#include "gimbal.h"
#include "robot_def.h"
#include "rm_config.h"

#include "dji_motor.h"
#include "dm_motor_1to4.h"
#include "daemon.h"
#include "ins_task.h"
#include "message_center.h"
#include "bsp_board.h"
#include "bsp_log.h"

#include <math.h>
#include <string.h>

#define CLAW_DT_S       (0.001f) /* 严格 1 kHz 控制周期 */
#define CLAW_TWO_PI     (6.283185307179586f)
#define CLAW_DEG_TO_RAD (0.017453292519943295f)
#define CLAW_RAD_TO_DEG (57.29577951308232f)

typedef enum
{
    CLAW_FAULT_NONE = 0,
    CLAW_FAULT_OFFLINE = 1,
    CLAW_FAULT_OVERSPEED = 2,
    CLAW_FAULT_OVERTEMP = 3,
    CLAW_FAULT_OVERERR = 4,
    CLAW_FAULT_NAN = 5,
    CLAW_FAULT_CMD_TIMEOUT = 6,
} ClawFault_e;

typedef struct
{
    uint8_t enable;
    uint8_t manual_reset_seq; /* 仅人工急停且故障条件满足时消费 */
    uint32_t update_ms;       /* 上层指令刷新时间戳 (HAL_GetTick) */
    float target_rad;
} ClawCmd_s;

typedef struct
{
    float pos_deg;
    uint8_t online;
    uint8_t zero_inited;
    uint8_t fault;
} ClawTelem_s;

static attitude_t *gimbal_imu_data;
static DJIMotorInstance *gimbal_x_motor;
static DJIMotorInstance *gimbal_y_motor;

static uint8_t x_zero_inited = 0;
static uint8_t y_zero_inited = 0;
static float x_zero_rotor_deg = 0.0f;
static float y_zero_rotor_deg = 0.0f;

#if CLAW_DM4310_ENABLE
static DM1to4Instance *claw_motor = NULL;
static ClawCmd_s claw_shared_cmd = {0};
static ClawTelem_s claw_shared_telem = {0};

/* 1 kHz 控制任务私有状态（仅在 GimbalClaw1kHzHook 内读写） */
static uint8_t claw_zero_inited = 0;
static float claw_zero_rad = 0.0f;
static uint8_t claw_fault = CLAW_FAULT_NONE;
static uint8_t claw_seen_reset_seq = 0;
static float claw_ramp_rad = 0.0f;
static float claw_omega_filt = 0.0f;
static float claw_vel_integ_a = 0.0f;
static float claw_pos_integ_rads = 0.0f;
static float claw_last_current_a = 0.0f;
#endif

static Publisher_t *gimbal_pub;
static Subscriber_t *gimbal_sub;
static Gimbal_Upload_Data_s gimbal_feedback_data;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_recv;

static float ClampF(float x, float lo, float hi)
{
    if (x < lo)
        return lo;
    if (x > hi)
        return hi;
    return x;
}

#if CLAW_DM4310_ENABLE
static void ClawResetCtrlState(float cur_pos_rad, float cur_omega_rads)
{
    claw_ramp_rad = cur_pos_rad;
    claw_omega_filt = cur_omega_rads;
    claw_vel_integ_a = 0.0f;
    claw_pos_integ_rads = 0.0f;
    claw_last_current_a = 0.0f;
}

/**
 * @brief CAN3 DM4310 夹爪 1 kHz 双环控制钩子（由 StartMOTORTASK 独占调用）
 *        控制律与已验收的 dm4310_demo.c 保持严格一致。
 */
static void GimbalClaw1kHzHook(void)
{
    if (claw_motor == NULL)
        return;

    DM1to4_Measure_s m;
    DM1to4GetMeasure(claw_motor, &m);
    const uint8_t online = DM1to4IsOnline(claw_motor);
    const uint32_t now_ms = HAL_GetTick();

    /* 无撕裂读取 100 Hz 任务下发的指令快照 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const ClawCmd_s cmd = claw_shared_cmd;
    __set_PRIMASK(primask);

    if (m.encoder_inited && !claw_zero_inited)
    {
        claw_zero_rad = m.angle_rad;
        claw_zero_inited = 1;
        ClawResetCtrlState(0.0f, m.omega_rad_s);
    }

    const float pos_rad = claw_zero_inited ? ((m.angle_rad - claw_zero_rad) * CLAW_DIR) : 0.0f;
    const float omega_rads = m.omega_rad_s * CLAW_DIR;
    const uint8_t cmd_fresh = ((uint32_t)(now_ms - cmd.update_ms) <= CLAW_CMD_TIMEOUT_MS) ? 1u : 0u;

    /* 仅在关闭使能、指令新鲜、在线且温度正常时消费人工清故障序号，不提前吞掉事件 */
    if (!cmd.enable && cmd.manual_reset_seq != claw_seen_reset_seq)
    {
        if (cmd_fresh && online && m.temp_rotor < CLAW_MAX_TEMP_C)
        {
            claw_fault = CLAW_FAULT_NONE;
            claw_seen_reset_seq = cmd.manual_reset_seq;
        }
    }

    /* 一阶低通滤波速度反馈 */
    const float alpha = 1.0f - expf(-CLAW_TWO_PI * CLAW_VEL_LPF_HZ * CLAW_DT_S);
    if (!isfinite(claw_omega_filt))
        claw_omega_filt = omega_rads;
    claw_omega_filt += alpha * (omega_rads - claw_omega_filt);

    /* 使能与安全门控 */
    if (!cmd.enable)
    {
        ClawResetCtrlState(pos_rad, omega_rads);
        DM1to4Stop(claw_motor);
        DM1to4SetCurrent(claw_motor, 0.0f);
    }
    else
    {
        if (!cmd_fresh)
            claw_fault = CLAW_FAULT_CMD_TIMEOUT;
        else if (!online)
            claw_fault = CLAW_FAULT_OFFLINE;
        else if (!isfinite(pos_rad) || !isfinite(omega_rads) || !isfinite(cmd.target_rad))
            claw_fault = CLAW_FAULT_NAN;
        else if (m.temp_rotor >= CLAW_MAX_TEMP_C)
            claw_fault = CLAW_FAULT_OVERTEMP;
        else if (fabsf(omega_rads) > CLAW_MAX_OMEGA_RAD_S)
            claw_fault = CLAW_FAULT_OVERSPEED;

        if (claw_fault != CLAW_FAULT_NONE || !claw_zero_inited)
        {
            ClawResetCtrlState(pos_rad, omega_rads);
            DM1to4Stop(claw_motor);
            DM1to4SetCurrent(claw_motor, 0.0f);
        }
        else
        {
            const float target_rad = ClampF(cmd.target_rad,
                                            CLAW_MIN_DEG * CLAW_DEG_TO_RAD,
                                            CLAW_MAX_DEG * CLAW_DEG_TO_RAD);

            /* 位置斜坡发生器 + 速度前馈 */
            const float max_step = CLAW_TARGET_SLEW_RAD_S * CLAW_DT_S;
            float diff = target_rad - claw_ramp_rad;
            float ramp_vel = 0.0f;
            if (diff > max_step)
            {
                claw_ramp_rad += max_step;
                ramp_vel = CLAW_TARGET_SLEW_RAD_S;
            }
            else if (diff < -max_step)
            {
                claw_ramp_rad -= max_step;
                ramp_vel = -CLAW_TARGET_SLEW_RAD_S;
            }
            else
            {
                ramp_vel = diff / CLAW_DT_S;
                claw_ramp_rad = target_rad;
            }

            /* 位置超差保护 */
            const float pos_err = claw_ramp_rad - pos_rad;
            if (fabsf(pos_err) > CLAW_MAX_POS_ERR_RAD)
            {
                claw_fault = CLAW_FAULT_OVERERR;
                ClawResetCtrlState(pos_rad, omega_rads);
                DM1to4Stop(claw_motor);
                DM1to4SetCurrent(claw_motor, 0.0f);
            }
            else
            {
                /* 外环：位置 P（含可选 I）+ 解析速度前馈 */
                claw_pos_integ_rads = ClampF(claw_pos_integ_rads + CLAW_POS_KI * pos_err * CLAW_DT_S,
                                             -CLAW_VEL_LIMIT_RAD_S, CLAW_VEL_LIMIT_RAD_S);
                float vel_ref = CLAW_POS_KP * pos_err + claw_pos_integ_rads + CLAW_VEL_FF * ramp_vel;
                vel_ref = ClampF(vel_ref, -CLAW_VEL_LIMIT_RAD_S, CLAW_VEL_LIMIT_RAD_S);

                /* 内环：速度 PI + 反算抗饱和 + 斜率限幅 + 软/硬限流 */
                float cur_lim = CLAW_CUR_LIMIT_A;
                if (cur_lim > CLAW_HARD_CUR_LIMIT_A)
                    cur_lim = CLAW_HARD_CUR_LIMIT_A;

                const float vel_err = vel_ref - claw_omega_filt;
                const float u_unsat = CLAW_VEL_KP * vel_err + claw_vel_integ_a;
                float u_sat = ClampF(u_unsat, -cur_lim, cur_lim);

                const float max_du = CLAW_CUR_SLEW_A_S * CLAW_DT_S;
                u_sat = ClampF(u_sat, claw_last_current_a - max_du, claw_last_current_a + max_du);
                u_sat = ClampF(u_sat, -cur_lim, cur_lim);

                const float aw = CLAW_ANTI_WINDUP_KAW * (u_sat - u_unsat);
                claw_vel_integ_a = ClampF(claw_vel_integ_a + (CLAW_VEL_KI * vel_err + aw) * CLAW_DT_S,
                                          -cur_lim, cur_lim);
                claw_last_current_a = u_sat;

                DM1to4Enable(claw_motor);
                DM1to4SetCurrent(claw_motor, u_sat * CLAW_DIR);
            }
        }
    }

    /* 回写遥测快照供 100 Hz 任务读取 */
    primask = __get_PRIMASK();
    __disable_irq();
    claw_shared_telem.pos_deg = pos_rad * CLAW_RAD_TO_DEG;
    claw_shared_telem.online = online;
    claw_shared_telem.zero_inited = claw_zero_inited;
    claw_shared_telem.fault = claw_fault;
    __set_PRIMASK(primask);
}
#endif /* CLAW_DM4310_ENABLE */

static void FillDjiPosConfig(Motor_Init_Config_s *cfg, uint8_t tx_id, Motor_Type_e type,
                             float a_kp, float a_ki, float a_kd, float a_db, float a_ilim, float a_max,
                             float s_kp, float s_ki, float s_kd, float s_ilim, float s_max)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->can_init_config.can_handle = RM_CAN_GIMBAL;
    cfg->can_init_config.tx_id = tx_id;
    cfg->can_init_config.rx_id = 0;
    cfg->can_init_config.nominal_bitrate = 1000000;
    cfg->motor_type = type;

    cfg->controller_param_init_config.angle_PID = (PID_Init_Config_s){
        .Kp = a_kp,
        .Ki = a_ki,
        .Kd = a_kd,
        .DeadBand = a_db,
        .IntegralLimit = a_ilim,
        .MaxOut = a_max,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    };
    cfg->controller_param_init_config.speed_PID = (PID_Init_Config_s){
        .Kp = s_kp,
        .Ki = s_ki,
        .Kd = s_kd,
        .IntegralLimit = s_ilim,
        .MaxOut = s_max,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    };
    cfg->controller_param_init_config.current_PID.MaxOut = s_max;

    cfg->controller_setting_init_config.angle_feedback_source = MOTOR_FEED;
    cfg->controller_setting_init_config.speed_feedback_source = MOTOR_FEED;
    cfg->controller_setting_init_config.outer_loop_type = ANGLE_LOOP;
    cfg->controller_setting_init_config.close_loop_type = ANGLE_LOOP | SPEED_LOOP;
    cfg->controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    cfg->controller_setting_init_config.feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL;
}

void GimbalInit(void)
{
    Motor_Init_Config_s cfg;

    gimbal_imu_data = INS_Init();

    /* CAN2 0x200 组：X 轴龙门架 M3508 (ID=1) + Y 轴抬升 M2006 (ID=2) */
    FillDjiPosConfig(&cfg, GIMBAL_X_CAN_ID, M3508,
                     GIMBAL_X_ANGLE_KP, GIMBAL_X_ANGLE_KI, GIMBAL_X_ANGLE_KD,
                     GIMBAL_X_ANGLE_DEADBAND, GIMBAL_X_ANGLE_I_LIMIT, GIMBAL_X_ANGLE_MAXOUT,
                     GIMBAL_X_SPEED_KP, GIMBAL_X_SPEED_KI, GIMBAL_X_SPEED_KD,
                     GIMBAL_X_SPEED_I_LIMIT, GIMBAL_X_SPEED_MAXOUT);
    gimbal_x_motor = DJIMotorInit(&cfg);

    FillDjiPosConfig(&cfg, GIMBAL_Y_CAN_ID, M2006,
                     GIMBAL_Y_ANGLE_KP, GIMBAL_Y_ANGLE_KI, GIMBAL_Y_ANGLE_KD,
                     GIMBAL_Y_ANGLE_DEADBAND, GIMBAL_Y_ANGLE_I_LIMIT, GIMBAL_Y_ANGLE_MAXOUT,
                     GIMBAL_Y_SPEED_KP, GIMBAL_Y_SPEED_KI, GIMBAL_Y_SPEED_KD,
                     GIMBAL_Y_SPEED_I_LIMIT, GIMBAL_Y_SPEED_MAXOUT);
    gimbal_y_motor = DJIMotorInit(&cfg);

    /* CAN3 0x3FE 组：DM4310 V1.1 V2 夹爪 (ID=1) — 保留已辨识验收双环参数 */
#if CLAW_DM4310_ENABLE
    DM1to4_Init_Config_s dm_cfg = {
        .can_handle = RM_CAN_CLAW,
        .motor_id = CLAW_DM4310_CAN_ID,
        .model = DM_1TO4_MODEL_4310_V1_1_V2,
        .soft_limit_a = CLAW_CUR_LIMIT_A,
    };
    claw_motor = DM1to4Init(&dm_cfg);
    if (claw_motor != NULL)
    {
        DM1to4Stop(claw_motor);
        DM1to4RegisterOutputHook(GimbalClaw1kHzHook);
    }
#endif

    gimbal_pub = PubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    gimbal_sub = SubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));

    LOGINFO("[gimbal] CAN2 X(M3508 id=%d, tuned=%d) Y(M2006 id=%d, tuned=%d) | CAN3 DM4310 id=%d",
            GIMBAL_X_CAN_ID, GIMBAL_X_PID_TUNED, GIMBAL_Y_CAN_ID, GIMBAL_Y_PID_TUNED,
            (int)CLAW_DM4310_CAN_ID);
}

void GimbalTask(void)
{
    /* 缺消息时按停机处理（不置 manual_fault_reset，绝不自动清锁） */
    if (!SubGetMessage(gimbal_sub, &gimbal_cmd_recv))
    {
        gimbal_cmd_recv.gimbal_mode = GIMBAL_ZERO_FORCE;
        gimbal_cmd_recv.manual_fault_reset = 0u;
    }

    /* 首次收到反馈时锁定各自上电零点 */
    if (gimbal_x_motor != NULL && gimbal_x_motor->measure.ecd_inited && !x_zero_inited)
    {
        x_zero_rotor_deg = gimbal_x_motor->measure.total_angle;
        x_zero_inited = 1;
    }
    if (gimbal_y_motor != NULL && gimbal_y_motor->measure.ecd_inited && !y_zero_inited)
    {
        y_zero_rotor_deg = gimbal_y_motor->measure.total_angle;
        y_zero_inited = 1;
    }

    const uint8_t x_online = (gimbal_x_motor != NULL && gimbal_x_motor->daemon != NULL &&
                              DaemonIsOnline(gimbal_x_motor->daemon)) ? 1u : 0u;
    const uint8_t y_online = (gimbal_y_motor != NULL && gimbal_y_motor->daemon != NULL &&
                              DaemonIsOnline(gimbal_y_motor->daemon)) ? 1u : 0u;
    const uint32_t now_ms = HAL_GetTick();

    if (gimbal_cmd_recv.gimbal_mode == GIMBAL_ZERO_FORCE)
    {
        if (gimbal_cmd_recv.manual_fault_reset)
        {
            DJIMotorClearFault(gimbal_x_motor);
            DJIMotorClearFault(gimbal_y_motor);
        }
        else
        {
            DJIMotorStop(gimbal_x_motor);
            DJIMotorStop(gimbal_y_motor);
        }

#if CLAW_DM4310_ENABLE
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        claw_shared_cmd.enable = 0u;
        claw_shared_cmd.update_ms = now_ms;
        if (gimbal_cmd_recv.manual_fault_reset)
            claw_shared_cmd.manual_reset_seq++;
        __set_PRIMASK(primask);
#endif
    }
    else
    {
        /* X 轴龙门架（未辨识前 GIMBAL_X_PID_TUNED=0，强制停机零电流） */
        if (gimbal_x_motor != NULL)
        {
#if GIMBAL_X_PID_TUNED
            if (x_zero_inited && x_online)
            {
                const float x_deg = ClampF(gimbal_cmd_recv.x_pos_deg,
                                           GIMBAL_X_MIN_OUT_DEG, GIMBAL_X_MAX_OUT_DEG);
                DJIMotorSetRef(gimbal_x_motor,
                               x_zero_rotor_deg + GIMBAL_X_DIR * x_deg * GIMBAL_X_RATIO);
                DJIMotorEnable(gimbal_x_motor);
            }
            else
            {
                DJIMotorStop(gimbal_x_motor);
            }
#else
            DJIMotorStop(gimbal_x_motor);
#endif
        }

        /* Y 轴抬升（未辨识前 GIMBAL_Y_PID_TUNED=0，强制停机零电流） */
        if (gimbal_y_motor != NULL)
        {
#if GIMBAL_Y_PID_TUNED
            if (y_zero_inited && y_online)
            {
                const float y_deg = ClampF(gimbal_cmd_recv.y_pos_deg,
                                           GIMBAL_Y_MIN_OUT_DEG, GIMBAL_Y_MAX_OUT_DEG);
                DJIMotorSetRef(gimbal_y_motor,
                               y_zero_rotor_deg + GIMBAL_Y_DIR * y_deg * GIMBAL_Y_RATIO);
                DJIMotorEnable(gimbal_y_motor);
            }
            else
            {
                DJIMotorStop(gimbal_y_motor);
            }
#else
            DJIMotorStop(gimbal_y_motor);
#endif
        }

#if CLAW_DM4310_ENABLE
        const float claw_deg = ClampF(gimbal_cmd_recv.claw_pos_deg, CLAW_MIN_DEG, CLAW_MAX_DEG);
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        claw_shared_cmd.enable = 1u;
        claw_shared_cmd.update_ms = now_ms;
        claw_shared_cmd.target_rad = claw_deg * CLAW_DEG_TO_RAD;
        __set_PRIMASK(primask);
#endif
    }

    /* 上报反馈 */
    gimbal_feedback_data.gimbal_imu_data = *gimbal_imu_data;
    gimbal_feedback_data.yaw_relative_deg = 0.0f;
    gimbal_feedback_data.x_pos_deg = (gimbal_x_motor != NULL && x_zero_inited)
                                         ? ((gimbal_x_motor->measure.total_angle - x_zero_rotor_deg) *
                                            GIMBAL_X_DIR / GIMBAL_X_RATIO)
                                         : 0.0f;
    gimbal_feedback_data.y_pos_deg = (gimbal_y_motor != NULL && y_zero_inited)
                                         ? ((gimbal_y_motor->measure.total_angle - y_zero_rotor_deg) *
                                            GIMBAL_Y_DIR / GIMBAL_Y_RATIO)
                                         : 0.0f;
    gimbal_feedback_data.x_online = x_online;
    gimbal_feedback_data.y_online = y_online;

#if CLAW_DM4310_ENABLE
    ClawTelem_s ct;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    ct = claw_shared_telem;
    __set_PRIMASK(primask);
    gimbal_feedback_data.claw_pos_deg = ct.pos_deg;
    gimbal_feedback_data.claw_online = (ct.online && ct.zero_inited && ct.fault == CLAW_FAULT_NONE) ? 1u : 0u;
    gimbal_feedback_data.claw_fault = ct.fault;
#else
    gimbal_feedback_data.claw_pos_deg = 0.0f;
    gimbal_feedback_data.claw_online = 0u;
    gimbal_feedback_data.claw_fault = 0u;
#endif

    PubPushMessage(gimbal_pub, (void *)&gimbal_feedback_data);
}
