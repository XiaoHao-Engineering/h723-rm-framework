/**
 * @file shoot.c
 * @brief 重装发射机构：CAN2 0x1FF 一拖四组（2 x M3508 摩擦轮速控 + 1 x M3508 拨弹盘位控）
 *
 * 电机 ID 分配（BOARD_CAN2）：
 *   - 左摩擦轮 : M3508 (C620, ID=5, RX=0x205)，纯 SPEED_LOOP
 *   - 右摩擦轮 : M3508 (C620, ID=6, RX=0x206)，纯 SPEED_LOOP（反馈+输出镜像翻转）
 *   - 拨弹盘   : M3508 (C620, ID=7, RX=0x207)，ANGLE_LOOP | SPEED_LOOP（转子展开总角度）
 *
 * 安全设计：
 *   - FRICTION_PID_TUNED / LOADER_PID_TUNED 默认均为 0（PID 全 0），强制 DJIMotorStop 零电流；
 *   - 摩擦轮成对健康联锁：任一离线或失控锁存时成对停机，禁止连发推进；
 *   - 拨盘独立状态机：NORMAL / BACKOFF / SETTLE / FAULT，连续卡弹达上限锁存故障；
 *   - 停止连发或热量拦截时立即清除积压目标；离线恢复边沿强制重新同步目标角；
 *   - 仅消费指令层统一快照产生的 single_shot_seq，不直接读取遥控器全局缓冲。
 */

#include "shoot.h"
#include "loader_heat.h"
#include "robot_def.h"
#include "rm_config.h"

#include "dji_motor.h"
#include "daemon.h"
#include "message_center.h"
#include "vofa.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

#include <math.h>
#include <string.h>

#define C620_RAW_TO_AMP (20.0f / 16384.0f)

typedef enum
{
    LOADER_STATE_NORMAL = 0,
    LOADER_STATE_BACKOFF,
    LOADER_STATE_SETTLE,
    LOADER_STATE_FAULT,
} LoaderState_e;

static DJIMotorInstance *friction_l;
static DJIMotorInstance *friction_r;
static DJIMotorInstance *loader;

static Publisher_t *shoot_pub;
static Subscriber_t *shoot_sub;
static Shoot_Ctrl_Cmd_s shoot_cmd_recv;
static Shoot_Upload_Data_s shoot_feedback_data;

/* 摩擦轮运行状态 */
static float friction_ref_aps = 0.0f;
static float friction_cmd_log = 0.0f;
#if RM_FRICTION_WHEEL_ENABLE && FRICTION_PID_TUNED
static float friction_brake_t0 = 0.0f;
#endif
static uint8_t friction_braking = 0;

/* 拨弹盘位置闭环状态（转子域展开总角度, deg） */
static uint8_t loader_inited = 0;
static float loader_target_rotor_deg = 0.0f;
static uint8_t loader_seen_shot_seq = 0;
static float loader_cmd_rpm_est = 0.0f;
static float loader_heat_cmd_rps = 0.0f;
#if LOADER_PID_TUNED
static LoaderState_e loader_state = LOADER_STATE_NORMAL;
static uint8_t loader_was_online = 0;
static uint8_t loader_single_busy = 0;
static float loader_single_t0 = 0.0f;
static float loader_cool_until = 0.0f;
static float loader_jam_ms = 0.0f;
static float loader_backoff_target_deg = 0.0f;
static float loader_state_t0 = 0.0f;
static uint8_t loader_jam_retry = 0;
#endif

static float AbsF(float x) { return (x < 0.0f) ? -x : x; }

static float FrictionCurrentA(const DJIMotorInstance *m)
{
    if (m == NULL)
        return 0.0f;
    return (float)m->measure.real_current * C620_RAW_TO_AMP;
}

static uint8_t FrictionPairHealthy(void)
{
#if !(RM_FRICTION_WHEEL_ENABLE && FRICTION_PID_TUNED)
    return 0u;
#else
    if (friction_l == NULL || friction_r == NULL)
        return 0u;
    if (friction_l->daemon == NULL || friction_r->daemon == NULL)
        return 0u;
    if (friction_l->runaway_latch || friction_r->runaway_latch)
        return 0u;
    return (uint8_t)(DaemonIsOnline(friction_l->daemon) && DaemonIsOnline(friction_r->daemon));
#endif
}

#if LOADER_PID_TUNED
static uint8_t LoaderOnline(void)
{
    if (loader == NULL || loader->daemon == NULL)
        return 0u;
    return (uint8_t)DaemonIsOnline(loader->daemon);
}
#endif

static void StopAndMaybeClear(DJIMotorInstance *m, uint8_t manual_reset)
{
    if (m == NULL)
        return;
    if (manual_reset)
        DJIMotorClearFault(m);
    else
        DJIMotorStop(m);
}

void ShootInit(void)
{
    /* ---------------- 摩擦轮: 2 x M3508 (ID=5, 6), 纯速度环 ---------------- */
    Motor_Init_Config_s f_cfg;
    memset(&f_cfg, 0, sizeof(f_cfg));
    f_cfg.can_init_config.can_handle = RM_CAN_SHOOT;
    f_cfg.can_init_config.nominal_bitrate = 1000000;
    f_cfg.motor_type = M3508;
    f_cfg.controller_param_init_config.speed_PID = (PID_Init_Config_s){
        .Kp = FRICTION_SPEED_KP,
        .Ki = FRICTION_SPEED_KI,
        .Kd = FRICTION_SPEED_KD,
        .IntegralLimit = FRICTION_SPEED_I_LIMIT,
        .MaxOut = FRICTION_SPEED_MAXOUT,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    };
    f_cfg.controller_param_init_config.current_PID.MaxOut = FRICTION_SPEED_MAXOUT;
    f_cfg.controller_setting_init_config.angle_feedback_source = MOTOR_FEED;
    f_cfg.controller_setting_init_config.speed_feedback_source = MOTOR_FEED;
    f_cfg.controller_setting_init_config.outer_loop_type = SPEED_LOOP;
    f_cfg.controller_setting_init_config.close_loop_type = SPEED_LOOP;
    f_cfg.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    f_cfg.controller_setting_init_config.feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL;

    f_cfg.can_init_config.rx_id = 0;
    f_cfg.can_init_config.tx_id = FRICTION_L_ID;
    friction_l = DJIMotorInit(&f_cfg);

    f_cfg.can_init_config.rx_id = 0;
    f_cfg.can_init_config.tx_id = FRICTION_R_ID;
    f_cfg.controller_setting_init_config.feedback_reverse_flag = FEEDBACK_DIRECTION_REVERSE;
    friction_r = DJIMotorInit(&f_cfg);

    /* ---------------- 拨弹盘: 1 x M3508 (ID=7), 位置-速度双环 ---------------- */
    Motor_Init_Config_s l_cfg;
    memset(&l_cfg, 0, sizeof(l_cfg));
    l_cfg.can_init_config.can_handle = RM_CAN_SHOOT;
    l_cfg.can_init_config.tx_id = LOADER_CAN_ID;
    l_cfg.can_init_config.rx_id = 0;
    l_cfg.can_init_config.nominal_bitrate = 1000000;
    l_cfg.motor_type = M3508;
    l_cfg.controller_param_init_config.angle_PID = (PID_Init_Config_s){
        .Kp = LOADER_ANGLE_KP,
        .Ki = LOADER_ANGLE_KI,
        .Kd = LOADER_ANGLE_KD,
        .DeadBand = LOADER_ANGLE_DEADBAND,
        .IntegralLimit = LOADER_ANGLE_I_LIMIT,
        .MaxOut = LOADER_ANGLE_MAXOUT,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    };
    l_cfg.controller_param_init_config.speed_PID = (PID_Init_Config_s){
        .Kp = LOADER_SPEED_KP,
        .Ki = LOADER_SPEED_KI,
        .Kd = LOADER_SPEED_KD,
        .IntegralLimit = LOADER_SPEED_I_LIMIT,
        .MaxOut = LOADER_SPEED_MAXOUT,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
    };
    l_cfg.controller_param_init_config.current_PID.MaxOut = LOADER_SPEED_MAXOUT;
    l_cfg.controller_setting_init_config.angle_feedback_source = MOTOR_FEED;
    l_cfg.controller_setting_init_config.speed_feedback_source = MOTOR_FEED;
    l_cfg.controller_setting_init_config.outer_loop_type = ANGLE_LOOP;
    l_cfg.controller_setting_init_config.close_loop_type = ANGLE_LOOP | SPEED_LOOP;
    l_cfg.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_NORMAL;
    l_cfg.controller_setting_init_config.feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL;

    loader = DJIMotorInit(&l_cfg);

#if SHOOT_HEAT_ENABLE
    LoaderHeatInit();
#endif

    shoot_pub = PubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));
    shoot_sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));

    LOGINFO("[shoot] CAN2 0x1FF: friction M3508(id=%d/%d, tuned=%d) + loader M3508(id=%d, tuned=%d)",
            FRICTION_L_ID, FRICTION_R_ID, FRICTION_PID_TUNED, LOADER_CAN_ID, LOADER_PID_TUNED);
}

static void UpdateFrictionWheels(float now, uint8_t shoot_on, uint8_t manual_reset, uint8_t pair_healthy)
{
    if (!shoot_on)
    {
        friction_ref_aps = 0.0f;
        friction_cmd_log = 0.0f;
        friction_braking = 0;
        StopAndMaybeClear(friction_l, manual_reset);
        StopAndMaybeClear(friction_r, manual_reset);
        return;
    }

#if !(RM_FRICTION_WHEEL_ENABLE && FRICTION_PID_TUNED)
    (void)now;
    (void)pair_healthy;
    friction_ref_aps = 0.0f;
    friction_cmd_log = 0.0f;
    friction_braking = 0;
    StopAndMaybeClear(friction_l, 0u);
    StopAndMaybeClear(friction_r, 0u);
#else
    if (!pair_healthy)
    {
        friction_ref_aps = 0.0f;
        friction_cmd_log = 0.0f;
        friction_braking = 0;
        StopAndMaybeClear(friction_l, 0u);
        StopAndMaybeClear(friction_r, 0u);
        return;
    }

    const uint8_t want_on = (shoot_cmd_recv.friction_mode == FRICTION_ON) ? 1u : 0u;
    const float target_aps = (FRICTION_TEST_RPM > 0.0f) ? (FRICTION_TEST_RPM * 6.0f)
                                                        : FRICTION_TARGET_APS;

    if (want_on)
    {
        const float ramp_step = target_aps / FRICTION_RAMP_MS * 10.0f; /* 100 Hz */
        friction_braking = 0;
        friction_brake_t0 = 0.0f;
        friction_ref_aps += ramp_step;
        if (friction_ref_aps > target_aps)
            friction_ref_aps = target_aps;

        DJIMotorSetRef(friction_l, FRICTION_L_DIR * friction_ref_aps);
        DJIMotorSetRef(friction_r, FRICTION_R_DIR * friction_ref_aps);
        DJIMotorEnable(friction_l);
        DJIMotorEnable(friction_r);
        friction_cmd_log = FRICTION_L_DIR * friction_ref_aps;
    }
    else
    {
        const float spd_l = AbsF(friction_l->measure.speed_aps);
        const float spd_r = AbsF(friction_r->measure.speed_aps);
        const float spd = (spd_l > spd_r) ? spd_l : spd_r;

        if (!friction_braking)
        {
            friction_braking = 1;
            friction_brake_t0 = now;
        }
        if ((spd > FRICTION_BRAKE_STOP_APS) && ((now - friction_brake_t0) < FRICTION_BRAKE_MS))
        {
            DJIMotorSetRef(friction_l, 0.0f);
            DJIMotorSetRef(friction_r, 0.0f);
            DJIMotorEnable(friction_l);
            DJIMotorEnable(friction_r);
        }
        else
        {
            friction_ref_aps = 0.0f;
            friction_cmd_log = 0.0f;
            StopAndMaybeClear(friction_l, 0u);
            StopAndMaybeClear(friction_r, 0u);
        }
    }
#endif
}

static void UpdateLoaderMotor(float now, uint8_t shoot_on, uint8_t manual_reset, uint8_t friction_healthy)
{
    loader_cmd_rpm_est = 0.0f;
    loader_heat_cmd_rps = 0.0f;

    if (loader == NULL)
        return;

    if (loader->measure.ecd_inited && !loader_inited)
    {
        loader_target_rotor_deg = loader->measure.total_angle;
        loader_inited = 1;
    }

    const uint8_t new_shot_event = (shoot_cmd_recv.single_shot_seq != loader_seen_shot_seq) ? 1u : 0u;
    loader_seen_shot_seq = shoot_cmd_recv.single_shot_seq;

    if (!shoot_on)
    {
        StopAndMaybeClear(loader, manual_reset);
        loader_target_rotor_deg = loader->measure.total_angle;
#if LOADER_PID_TUNED
        loader_single_busy = 0;
        loader_jam_ms = 0.0f;
        if (manual_reset)
        {
            loader_jam_retry = 0;
            loader_state = LOADER_STATE_NORMAL;
        }
#endif
        return;
    }

#if !LOADER_PID_TUNED
    (void)now;
    (void)friction_healthy;
    (void)new_shot_event;
    StopAndMaybeClear(loader, 0u);
    loader_target_rotor_deg = loader->measure.total_angle;
#else
    const uint8_t online = LoaderOnline();
    /* 离线或刚从离线恢复：强制重新同步目标角并清理在途状态 */
    if (!loader_inited || !online || !loader_was_online)
    {
        loader_was_online = online;
        StopAndMaybeClear(loader, 0u);
        loader_target_rotor_deg = loader->measure.total_angle;
        loader_single_busy = 0;
        loader_jam_ms = 0.0f;
        if (loader_state != LOADER_STATE_FAULT)
            loader_state = LOADER_STATE_NORMAL;
        return;
    }
    loader_was_online = online;

    if (loader->runaway_latch || loader_state == LOADER_STATE_FAULT)
    {
        StopAndMaybeClear(loader, 0u);
        loader_target_rotor_deg = loader->measure.total_angle;
        loader_single_busy = 0;
        return;
    }

    const float dt = 0.01f; /* 100 Hz */
    const float cur_rotor_deg = loader->measure.total_angle;

    /* 回拨状态：固定方向先判到位再进稳定等待，超时转 FAULT 锁存 */
    if (loader_state == LOADER_STATE_BACKOFF)
    {
        const float rem = AbsF(loader_backoff_target_deg - cur_rotor_deg) / LOADER_RATIO;
        if (rem <= LOADER_POS_DONE_DEG)
        {
            loader_state = LOADER_STATE_SETTLE;
            loader_state_t0 = now;
        }
        else if ((now - loader_state_t0) >= LOADER_BACKOFF_TIMEOUT_MS)
        {
            loader_state = LOADER_STATE_FAULT;
            StopAndMaybeClear(loader, 0u);
            loader_target_rotor_deg = cur_rotor_deg;
            LOGERROR("[shoot] loader backoff timeout -> FAULT latch");
            return;
        }
        DJIMotorSetRef(loader, loader_backoff_target_deg);
        DJIMotorEnable(loader);
        return;
    }

    if (loader_state == LOADER_STATE_SETTLE)
    {
        if ((now - loader_state_t0) >= LOADER_SETTLE_MS)
        {
            loader_state = LOADER_STATE_NORMAL;
            loader_target_rotor_deg = cur_rotor_deg;
            loader_jam_ms = 0.0f;
        }
        DJIMotorSetRef(loader, loader_backoff_target_deg);
        DJIMotorEnable(loader);
        return;
    }

    /* 正常状态：堵转/卡弹检测（误差大 + 实测电流高） */
    const float err_out_deg = AbsF(loader_target_rotor_deg - cur_rotor_deg) / LOADER_RATIO;
    const float cur_a = AbsF(FrictionCurrentA(loader));
    if (err_out_deg > LOADER_JAM_ERR_OUT_DEG && cur_a > LOADER_JAM_CURRENT_A)
    {
        loader_jam_ms += 10.0f;
        if (loader_jam_ms >= LOADER_JAM_MS)
        {
            loader_jam_ms = 0.0f;
            loader_single_busy = 0;
            loader_jam_retry++;
            if (loader_jam_retry >= LOADER_RETRY_MAX)
            {
                loader_state = LOADER_STATE_FAULT;
                StopAndMaybeClear(loader, 0u);
                loader_target_rotor_deg = cur_rotor_deg;
                LOGERROR("[shoot] loader jam x%u -> FAULT latch", (unsigned)loader_jam_retry);
                return;
            }
            loader_backoff_target_deg = cur_rotor_deg - LOADER_DIR * LOADER_BACKOFF_DEG * LOADER_RATIO;
            loader_target_rotor_deg = loader_backoff_target_deg;
            loader_state = LOADER_STATE_BACKOFF;
            loader_state_t0 = now;
            LOGWARNING("[shoot] loader jam #%u -> backoff %d deg",
                       (unsigned)loader_jam_retry, (int)LOADER_BACKOFF_DEG);
            DJIMotorSetRef(loader, loader_backoff_target_deg);
            DJIMotorEnable(loader);
            return;
        }
    }
    else
    {
        loader_jam_ms = 0.0f;
    }

    /* 单发完成与超时判定 */
    if (loader_single_busy)
    {
        if (err_out_deg <= LOADER_POS_DONE_DEG)
        {
            loader_single_busy = 0;
            loader_cool_until = now + LOADER_SINGLE_COOL_MS;
            loader_jam_retry = 0;
        }
        else if ((now - loader_single_t0) >= LOADER_SINGLE_TIMEOUT_MS)
        {
            loader_single_busy = 0;
            loader_cool_until = now + LOADER_SINGLE_COOL_MS;
            loader_target_rotor_deg = cur_rotor_deg;
            LOGWARNING("[shoot] loader single shot timeout");
        }
    }

#if SHOOT_HEAT_ENABLE
    const uint8_t heat_blocked = LoaderHeatIsBlocked();
    const uint8_t single_only = LoaderHeatIsSingleOnly();
#else
    const uint8_t heat_blocked = 0u;
    const uint8_t single_only = 0u;
#endif

    /* 来自指令层统一快照的单发事件 */
    if (new_shot_event && !loader_single_busy && now >= loader_cool_until && !heat_blocked)
    {
#if SHOOT_HEAT_ENABLE
        LoaderHeatOnSingleShot();
#endif
        loader_target_rotor_deg = cur_rotor_deg + LOADER_DIR * LOADER_ONE_BULLET_DEG * LOADER_RATIO;
        loader_single_busy = 1;
        loader_single_t0 = now;
    }
    else if (!loader_single_busy)
    {
        if (shoot_cmd_recv.load_mode == LOAD_BURSTFIRE && !heat_blocked && !single_only &&
            friction_healthy && shoot_cmd_recv.friction_mode == FRICTION_ON &&
            shoot_cmd_recv.burst_dir != 0.0f)
        {
            float dir = shoot_cmd_recv.burst_dir;
            if (dir > 1.0f)
                dir = 1.0f;
            else if (dir < -1.0f)
                dir = -1.0f;
#if SHOOT_HEAT_ENABLE
            float rps = LoaderHeatGetAllowedRps();
            if (rps > LOADER_FIRE_RATE_HZ)
                rps = LOADER_FIRE_RATE_HZ;
#else
            float rps = LOADER_FIRE_RATE_HZ;
#endif
            const float delta_deg = LOADER_DIR * dir * rps * LOADER_ONE_BULLET_DEG * LOADER_RATIO * dt;
            loader_target_rotor_deg += delta_deg;
            if (dir > 0.0f)
            {
                loader_heat_cmd_rps = rps;
                loader_cmd_rpm_est = rps * 60.0f / (float)LOADER_SLOTS;
            }
            else
            {
                loader_cmd_rpm_est = -rps * 60.0f / (float)LOADER_SLOTS;
            }
        }
        else if (shoot_cmd_recv.load_mode == LOAD_REVERSE)
        {
            loader_target_rotor_deg -= LOADER_DIR * LOADER_REVERSE_DPS * LOADER_RATIO * dt;
            loader_cmd_rpm_est = -LOADER_REVERSE_DPS / 6.0f;
        }
        else
        {
            /* 停止连发/热量拦截/摩擦轮不健康时立刻清除积压目标，防止多推进 */
            loader_target_rotor_deg = cur_rotor_deg;
        }
    }

    /* 限制目标角最多领先当前位置 1.5 发 */
    const float max_lead_rotor = 1.5f * LOADER_ONE_BULLET_DEG * LOADER_RATIO;
    if (loader_target_rotor_deg > cur_rotor_deg + max_lead_rotor)
        loader_target_rotor_deg = cur_rotor_deg + max_lead_rotor;
    else if (loader_target_rotor_deg < cur_rotor_deg - max_lead_rotor)
        loader_target_rotor_deg = cur_rotor_deg - max_lead_rotor;

    DJIMotorSetRef(loader, loader_target_rotor_deg);
    DJIMotorEnable(loader);
#endif /* LOADER_PID_TUNED */
}

void ShootTask(void)
{
    const float now = DWT_GetTimeline_ms();

    /* 缺消息按安全停机处理（不置 manual_fault_reset，绝不自动清锁） */
    if (!SubGetMessage(shoot_sub, &shoot_cmd_recv))
    {
        shoot_cmd_recv.shoot_mode = SHOOT_OFF;
        shoot_cmd_recv.friction_mode = FRICTION_OFF;
        shoot_cmd_recv.load_mode = LOAD_STOP;
        shoot_cmd_recv.manual_fault_reset = 0u;
    }

    const uint8_t shoot_on = (shoot_cmd_recv.shoot_mode != SHOOT_OFF) ? 1u : 0u;
    const uint8_t manual_reset = shoot_cmd_recv.manual_fault_reset;
    const uint8_t pair_healthy = FrictionPairHealthy();

    UpdateFrictionWheels(now, shoot_on, manual_reset, pair_healthy);
    UpdateLoaderMotor(now, shoot_on, manual_reset, pair_healthy);

#if SHOOT_HEAT_ENABLE
    {
        const float aps_l = (friction_l != NULL) ? friction_l->measure.speed_aps : 0.0f;
        const float aps_r = (friction_r != NULL) ? friction_r->measure.speed_aps : 0.0f;
        const float i_l = AbsF(FrictionCurrentA(friction_l));
        const float i_r = AbsF(FrictionCurrentA(friction_r));
        const float i_a = (i_l > i_r) ? i_l : i_r;

        LoaderHeatFeedFriction(aps_l, aps_r, i_a);
        LoaderHeatFeedCommand(loader_heat_cmd_rps);
        LoaderHeatUpdate(now);
    }
#endif

    shoot_feedback_data.loader_cmd_rpm = loader_cmd_rpm_est;
    shoot_feedback_data.loader_act_rpm = (loader != NULL)
                                             ? (loader->measure.speed_aps / (6.0f * LOADER_RATIO))
                                             : 0.0f;
#if SHOOT_HEAT_ENABLE
    shoot_feedback_data.heat_q = LoaderHeatGetQ();
    shoot_feedback_data.heat_limit = LoaderHeatGetLimit();
    shoot_feedback_data.heat_allowed_rps = LoaderHeatGetAllowedRps();
    shoot_feedback_data.heat_cmd_rps = LoaderHeatGetCmdRps();
    shoot_feedback_data.heat_confirmed = (uint16_t)LoaderHeatGetConfirmed();
    shoot_feedback_data.heat_state = LoaderHeatGetState();
    shoot_feedback_data.heat_single_only = LoaderHeatIsSingleOnly();
    shoot_feedback_data.heat_blocked = LoaderHeatIsBlocked();
#endif

#if SHOOT_HEAT_ENABLE && SHOOT_HEAT_VOFA_ENABLE
    {
        static uint8_t vofa_div;
        if (++vofa_div >= SHOOT_HEAT_VOFA_DIV)
        {
            float ch[8];
            vofa_div = 0;
            ch[0] = (friction_l != NULL) ? friction_l->measure.speed_aps : 0.0f;
            ch[1] = (friction_r != NULL) ? friction_r->measure.speed_aps : 0.0f;
            ch[2] = FrictionCurrentA(friction_l);
            ch[3] = FrictionCurrentA(friction_r);
            ch[4] = friction_cmd_log;
            ch[5] = shoot_feedback_data.loader_act_rpm;
            ch[6] = loader_cmd_rpm_est;
            ch[7] = (float)((LoaderHeatGetState() & 0x0F) |
                            ((LoaderHeatIsSingleOnly() & 0x01) << 4) |
                            ((LoaderHeatIsBlocked() & 0x01) << 5));
            vofa_justfloat_output(ch, 8, SHOOT_HEAT_VOFA_UART);
        }
    }
#endif

    PubPushMessage(shoot_pub, (void *)&shoot_feedback_data);
}
