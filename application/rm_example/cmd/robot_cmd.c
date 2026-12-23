/**
 * @file robot_cmd.c
 * @brief 整车指令层: DR16 遥控器 -> 底盘/云台/发射 三条指令
 *
 * 底盘输入优先级见 rm_config.h 和 robot_cmd.md。
 * 右拨杆下或接收机离线时急停，鼠标不能解除急停。
 *
 * 云台是"增量控制": 摇杆给的是角速度, 累加到目标角上, 松手后目标角保持不变。
 * 这样摇杆的手感和 DJI 云台一致, 也不需要绝对角度基准。
 */

// app
#ifndef RC_PIN_PROBE
#define RC_PIN_PROBE 0 /* 1: 打印 UART5_RX(PD2) 边沿计数, 诊断接收机是否有信号 */
#endif

#include "bsp_can.h"
#include "robot_def.h"
#include "robot_cmd.h"
#include "rm_config.h"
// module
#include "remote_control.h"
#include "message_center.h"
#include "general_def.h"
// bsp
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "bsp_board.h"

#include <stdlib.h>
#include <math.h>

static Publisher_t *chassis_cmd_pub;   // 底盘控制消息发布者
static Subscriber_t *chassis_feed_sub; // 底盘反馈信息订阅者
static Publisher_t *gimbal_cmd_pub;    // 云台控制消息发布者
static Subscriber_t *gimbal_feed_sub;  // 云台反馈信息订阅者
static Publisher_t *shoot_cmd_pub;     // 发射控制消息发布者
static Subscriber_t *shoot_feed_sub;   // 发射反馈信息订阅者

static Chassis_Ctrl_Cmd_s chassis_cmd_send;
static Chassis_Upload_Data_s chassis_fetch_data;
static Gimbal_Ctrl_Cmd_s gimbal_cmd_send;
static Gimbal_Upload_Data_s gimbal_fetch_data;
static Shoot_Ctrl_Cmd_s shoot_cmd_send;
static Shoot_Upload_Data_s shoot_fetch_data;

static RC_ctrl_t *rc_data;
static RC_ctrl_t input; // 本周期使用同一帧的按键、摇杆和急停开关

static Robot_Status_e robot_state;
static float last_tick = 0.0f;

/* 逐轴对齐标志: 上电或急停恢复后，仅在收到新鲜在线反馈时逐轴贴合实际角度，避免阶跃 */
static uint8_t x_seeded = 0;
static uint8_t y_seeded = 0;
static uint8_t claw_seeded = 0;

/* 发射重新武装保护: 急停/离线后须右拨杆回中且左摇杆居中才允许发射 */
static uint8_t shoot_armed = 0;
static uint8_t prev_sw_r = 0;
static uint8_t single_shot_seq = 0;

/* 把角度归一化到 [-180, 180] */
static float Wrap180(float deg)
{
    while (deg > 180.0f)
        deg -= 360.0f;
    while (deg < -180.0f)
        deg += 360.0f;
    return deg;
}

/* 摇杆原始值(-660~660) -> 归一化(-1~1), 带死区 */
static float StickNorm(int16_t raw, int16_t deadband)
{
    if (abs(raw) <= deadband)
        return 0.0f;
    float v = (float)raw / 660.0f;
    if (v > 1.0f)
        v = 1.0f;
    if (v < -1.0f)
        v = -1.0f;
    return v;
}

void RobotCMDInit()
{
    /* DR16 接收机接板载 SBUS 口(带反相器), 对应 UART5 */
    rc_data = RemoteControlInit(BOARD_UART5);

    chassis_cmd_pub = PubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_feed_sub = SubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));
    gimbal_cmd_pub = PubRegister("gimbal_cmd", sizeof(Gimbal_Ctrl_Cmd_s));
    gimbal_feed_sub = SubRegister("gimbal_feed", sizeof(Gimbal_Upload_Data_s));
    shoot_cmd_pub = PubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
    shoot_feed_sub = SubRegister("shoot_feed", sizeof(Shoot_Upload_Data_s));

    /* 上电初始目标归零（首帧在线后对齐到当前实际角度，避免使能阶跃） */
    gimbal_cmd_send.x_pos_deg = 0.0f;
    gimbal_cmd_send.y_pos_deg = 0.0f;
    gimbal_cmd_send.claw_pos_deg = 0.0f;

    shoot_cmd_send.shoot_mode = SHOOT_OFF;
    shoot_cmd_send.friction_mode = FRICTION_OFF;
    shoot_cmd_send.load_mode = LOAD_STOP;
    shoot_cmd_send.bullet_speed = SMALL_AMU_18;

    robot_state = ROBOT_READY;
    last_tick = DWT_GetTimeline_ms();
}
/**
 * @brief 取遥控器数据指针(供其他模块复用, 不重复初始化串口)
 */
RC_ctrl_t *RobotCMDGetRC(void)
{
    return rc_data;
}


/**
 * @brief 根据云台反馈算底盘与云台正方向的夹角
 *        yaw_relative_deg 是"云台相对底盘同向位置"的角度(0~360), 直接减就行
 */
static void CalcOffsetAngle()
{
    chassis_cmd_send.offset_angle = Wrap180(gimbal_fetch_data.yaw_relative_deg);
}

/* DBUS 不报告电脑 USB 状态。鼠标按下即接管，释放后先停车，
 * 右摇杆回中且右拨杆在中档后才交回，避免突然平移或自转。 */
typedef enum
{
    DRIVE_WAIT_NEUTRAL,
    DRIVE_STICK,
    DRIVE_MOUSE,
    DRIVE_MOUSE_TIMEOUT
} DriveState;
static DriveState drive_state = DRIVE_WAIT_NEUTRAL;
static uint32_t mouse_start_ms;

static void SetChassisInput(void)
{
    const float x = StickNorm(input.rc.rocker_r1, RC_DEADBAND);
    const float y = StickNorm(input.rc.rocker_r_, RC_DEADBAND);
    const uint8_t pressed = input.mouse.press_l || input.mouse.press_r;
    const uint8_t neutral = !pressed && x == 0 && y == 0 && switch_is_mid(input.rc.switch_right);

    chassis_cmd_send.vx = chassis_cmd_send.vy = chassis_cmd_send.wz = 0;
    chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;

    if (drive_state == DRIVE_WAIT_NEUTRAL)
    {
        if (neutral)
            drive_state = DRIVE_STICK;
        else
            chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        return;
    }

    if (drive_state == DRIVE_STICK && pressed)
    {
        drive_state = DRIVE_MOUSE;
        mouse_start_ms = HAL_GetTick();
    }
    if (drive_state == DRIVE_MOUSE || drive_state == DRIVE_MOUSE_TIMEOUT)
    {
        chassis_cmd_send.offset_angle = 0; // 鼠标前后始终沿车身，禁止横移和自转
        if (!pressed)
        {
            if (neutral)
                drive_state = DRIVE_STICK;
            else
                drive_state = DRIVE_MOUSE; // 允许手柄未回中时再次按鼠标
            mouse_start_ms = HAL_GetTick();
            return;
        }
        /* 拔 USB 时若发射机重复最后一次按键，限制一次连续行驶时间。 */
        if (HAL_GetTick() - mouse_start_ms >= RC_MOUSE_MAX_HOLD_MS)
            drive_state = DRIVE_MOUSE_TIMEOUT;
        if (drive_state == DRIVE_MOUSE)
            chassis_cmd_send.vx = RC_VX_SIGN * RC_MOUSE_SPEED *
                                  (input.mouse.press_l - input.mouse.press_r);
        return;
    }

    chassis_cmd_send.vx = RC_VX_SIGN * x * RC_VX_MAX;
    chassis_cmd_send.vy = RC_VY_SIGN * y * RC_VY_MAX;
    if (switch_is_up(input.rc.switch_right))
        chassis_cmd_send.chassis_mode = CHASSIS_ROTATE;
}

static void RemoteControlSet(float dt)
{
    const uint8_t sw_l = input.rc.switch_left;
    const uint8_t sw_r = input.rc.switch_right;

    /* ---------------- 云台 X/Y 与 CAN3 夹爪（增量位置控制）----------------
     * 左拨杆中: 左摇杆竖直 -> X轴龙门架, 左摇杆水平 -> Y轴2006, 拨轮 -> DM4310夹爪
     * 左拨杆下: 发射模式（暂停修改 X/Y，避免左摇杆同时动云台与连发）
     * 左拨杆上: 安全待机（仍允许拨轮微调夹爪） */
    if (switch_is_mid(sw_l))
    {
        const float x_rate = StickNorm(input.rc.rocker_l1, RC_DEADBAND);
        const float y_rate = StickNorm(input.rc.rocker_l_, RC_DEADBAND);

        if (x_seeded)
        {
            gimbal_cmd_send.x_pos_deg += RC_X_SIGN * x_rate * GIMBAL_X_STICK_RATE_DEG_S * dt;
            if (gimbal_cmd_send.x_pos_deg > GIMBAL_X_MAX_OUT_DEG)
                gimbal_cmd_send.x_pos_deg = GIMBAL_X_MAX_OUT_DEG;
            else if (gimbal_cmd_send.x_pos_deg < GIMBAL_X_MIN_OUT_DEG)
                gimbal_cmd_send.x_pos_deg = GIMBAL_X_MIN_OUT_DEG;
        }
        if (y_seeded)
        {
            gimbal_cmd_send.y_pos_deg += RC_Y_SIGN * y_rate * GIMBAL_Y_STICK_RATE_DEG_S * dt;
            if (gimbal_cmd_send.y_pos_deg > GIMBAL_Y_MAX_OUT_DEG)
                gimbal_cmd_send.y_pos_deg = GIMBAL_Y_MAX_OUT_DEG;
            else if (gimbal_cmd_send.y_pos_deg < GIMBAL_Y_MIN_OUT_DEG)
                gimbal_cmd_send.y_pos_deg = GIMBAL_Y_MIN_OUT_DEG;
        }
    }

    if (claw_seeded)
    {
        const float claw_rate = StickNorm(input.rc.dial, RC_DIAL_DEADBAND);
        gimbal_cmd_send.claw_pos_deg += RC_CLAW_SIGN * claw_rate * CLAW_STICK_RATE_DEG_S * dt;
        if (gimbal_cmd_send.claw_pos_deg > CLAW_MAX_DEG)
            gimbal_cmd_send.claw_pos_deg = CLAW_MAX_DEG;
        else if (gimbal_cmd_send.claw_pos_deg < CLAW_MIN_DEG)
            gimbal_cmd_send.claw_pos_deg = CLAW_MIN_DEG;
    }

    gimbal_cmd_send.gimbal_mode = GIMBAL_FREE_MODE;

    SetChassisInput();

    /* ---------------- 发射机构（带重新武装保护）---------------- */
    {
        const int16_t stick_x = input.rc.rocker_l_; /* 左摇杆水平 */
        const uint8_t stick_mid = (abs(stick_x) <= RC_DEADBAND) ? 1u : 0u;

        if (!shoot_armed)
        {
            shoot_cmd_send.load_mode = LOAD_STOP;
            shoot_cmd_send.friction_mode = FRICTION_OFF;
            shoot_cmd_send.burst_dir = 0.0f;
            if (switch_is_mid(sw_r) && stick_mid && !switch_is_down(sw_l))
                shoot_armed = 1u;
        }
        else
        {
            /* 仅在已武装状态下的 中档 -> 上档 边沿触发单发事件 */
            if (switch_is_mid(prev_sw_r) && switch_is_up(sw_r))
                single_shot_seq++;

            shoot_cmd_send.single_shot_seq = single_shot_seq;
            shoot_cmd_send.load_mode = switch_is_mid(sw_r) ? LOAD_BURSTFIRE : LOAD_1_BULLET;

#if RM_FRICTION_WHEEL_ENABLE
            shoot_cmd_send.friction_mode = switch_is_down(sw_l) ? FRICTION_ON : FRICTION_OFF;
#else
            shoot_cmd_send.friction_mode = FRICTION_OFF;
#endif

            if (switch_is_down(sw_l) && switch_is_mid(sw_r))
            {
                if (stick_x < -RC_DEADBAND)
                    shoot_cmd_send.burst_dir = 1.0f;
                else if (stick_x > RC_DEADBAND)
                    shoot_cmd_send.burst_dir = -1.0f;
                else
                    shoot_cmd_send.burst_dir = 0.0f;
            }
            else
            {
                shoot_cmd_send.burst_dir = 0.0f;
            }
        }
        prev_sw_r = sw_r;
    }
}

#if RM_BENCH_SHOOT_ENABLE
/**
 * @brief 台架调试: 不用遥控也能测发射机构
 *
 * 按键(PA15)循环切换: 停 -> 逐发 -> 连发 -> 停
 * 摩擦轮强制关闭(没接线也不会报错), 只让拨弹盘动。
 * 上场前把 rm_config.h 的 RM_BENCH_SHOOT_ENABLE 改回 0。
 */
static void BenchShootOverride(float now)
{
    static uint8_t prev_key;
    static uint8_t bench_mode; /* 0=停 1=逐发 2=连发 */
    static float last_key_ms;
    const uint8_t key = BoardKeyPressed(); /* 按下为 1 */

    if (key && !prev_key && (now - last_key_ms) > 200.0f)
    {
        last_key_ms = now;
        bench_mode = (uint8_t)((bench_mode + 1u) % 3u);
        LOGINFO("[bench] load_mode -> %d (%s)", bench_mode,
                (bench_mode == 0) ? "STOP" : (bench_mode == 1) ? "1-BULLET" : "BURST");
    }
    prev_key = key;

    shoot_cmd_send.shoot_mode = SHOOT_ON;
    shoot_cmd_send.friction_mode = FRICTION_OFF; /* 没接摩擦轮 */
    shoot_cmd_send.bullet_speed = SMALL_AMU_15;

    if (bench_mode == 2)
        shoot_cmd_send.load_mode = LOAD_BURSTFIRE;
    else if (bench_mode == 1)
        shoot_cmd_send.load_mode = LOAD_1_BULLET;
    else
        shoot_cmd_send.load_mode = LOAD_STOP;
}
#endif

static void EmergencyHandler(uint8_t rc_online)
{
    const uint8_t sw_r = input.rc.switch_right;
    const uint8_t sw_r_run_valid = (switch_is_mid(sw_r) || switch_is_up(sw_r)) ? 1u : 0u;
    const uint8_t manual_reset = (rc_online && switch_is_down(sw_r)) ? 1u : 0u;

    if (!rc_online || !sw_r_run_valid)
    {
        drive_state = DRIVE_WAIT_NEUTRAL;
        shoot_armed = 0u;
        prev_sw_r = sw_r;
        x_seeded = 0u;
        y_seeded = 0u;
        claw_seeded = 0u;
        if (robot_state != ROBOT_STOP)
            LOGERROR("[CMD] emergency stop! (rc_online=%d)", rc_online);
        robot_state = ROBOT_STOP;
    }
    else if (robot_state == ROBOT_STOP)
    {
        robot_state = ROBOT_READY;
        LOGINFO("[CMD] reinstate, robot ready");
    }

    gimbal_cmd_send.manual_fault_reset = manual_reset;
    shoot_cmd_send.manual_fault_reset = manual_reset;

    if (robot_state == ROBOT_STOP)
    {
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        chassis_cmd_send.vx = 0.0f;
        chassis_cmd_send.vy = 0.0f;
        chassis_cmd_send.wz = 0.0f;
        shoot_cmd_send.shoot_mode = SHOOT_OFF;
        shoot_cmd_send.friction_mode = FRICTION_OFF;
        shoot_cmd_send.load_mode = LOAD_STOP;
        shoot_cmd_send.burst_dir = 0.0f;
    }
    else
    {
        shoot_cmd_send.shoot_mode = shoot_armed ? SHOOT_ON : SHOOT_OFF;
    }
}

/* 机器人核心控制任务, 100Hz */
void RobotCMDTask()
{
    const float now = DWT_GetTimeline_ms();
    float dt = (now - last_tick) * 0.001f;
    if (dt <= 0.0f || dt > 0.1f) /* 第一帧/被拖慢时兜底 */
        dt = 0.01f;
    last_tick = now;

    /* 从其他应用获取新鲜回传数据 */
    const uint8_t gimbal_fresh = SubGetMessage(gimbal_feed_sub, &gimbal_fetch_data);
    SubGetMessage(chassis_feed_sub, &chassis_fetch_data);
    SubGetMessage(shoot_feed_sub, &shoot_fetch_data);

    CalcOffsetAngle();

    /* 逐轴对齐：仅用新鲜且在线的反馈对齐对应轴；离线即清除对齐标志 */
    if (gimbal_fresh)
    {
        if (!gimbal_fetch_data.x_online)
            x_seeded = 0u;
        else if (!x_seeded)
        {
            gimbal_cmd_send.x_pos_deg = gimbal_fetch_data.x_pos_deg;
            x_seeded = 1u;
        }

        if (!gimbal_fetch_data.y_online)
            y_seeded = 0u;
        else if (!y_seeded)
        {
            gimbal_cmd_send.y_pos_deg = gimbal_fetch_data.y_pos_deg;
            y_seeded = 1u;
        }

        if (!gimbal_fetch_data.claw_online)
            claw_seeded = 0u;
        else if (!claw_seeded)
        {
            gimbal_cmd_send.claw_pos_deg = gimbal_fetch_data.claw_pos_deg;
            claw_seeded = 1u;
        }
    }

    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const uint8_t rc_online = RemoteControlIsOnline();
    input = rc_data[TEMP];
    __set_PRIMASK(mask);

    if (rc_online && (switch_is_mid(input.rc.switch_right) || switch_is_up(input.rc.switch_right)))
        RemoteControlSet(dt);

#if RC_PIN_PROBE
    /* 诊断: 每秒统计一次 PD2(UART5_RX) 的电平跳变次数
     *   跳变 >0 说明接收机确实在发(问题在 UART 配置/波特率)
     *   跳变 =0 说明线上没信号(接线/供电/接收机模式) */
    {
        static float probe_tick;
        if ((now - probe_tick) > 1000.0f)
        {
            uint32_t edges = 0, samples = 0, low = 0;
            uint32_t last = (GPIOD->IDR >> 2) & 1u;
            uint32_t t0 = DWT_GetTimeline_us();

            probe_tick = now;
            while ((DWT_GetTimeline_us() - t0) < 100000u) /* 采样 100ms */
            {
                uint32_t cur = (GPIOD->IDR >> 2) & 1u;

                samples++;
                if (cur == 0)
                    low++;
                if (cur != last)
                {
                    edges++;
                    last = cur;
                }
            }
            {
                extern volatile uint32_t rc_dbg_cb;
                extern volatile uint16_t rc_dbg_len;
                extern volatile uint8_t rc_dbg_head[8];
                static uint32_t cb_last;
                static uint16_t cb_rate;

                cb_rate = (uint16_t)(rc_dbg_cb - cb_last);
                cb_last = rc_dbg_cb;
                LOGINFO("[rc] PD2 edges=%d low=%d/%d | cb/s=%d len=%d %02X %02X %02X %02X %02X %02X",
                        (int)edges, (int)low, (int)samples, (int)cb_rate, (int)rc_dbg_len,
                        rc_dbg_head[0], rc_dbg_head[1], rc_dbg_head[2],
                        rc_dbg_head[3], rc_dbg_head[4], rc_dbg_head[5]);
            }
        }
    }
#endif

#if CAN_ID_CENSUS
    {
        static float cen_t;
        if ((now - cen_t) > 1000.0f)
        {
            cen_t = now;
            if (can_census_num > 0)
            {
                LOGINFO("[can] 1s ID census: %d ids", (int)can_census_num);
                for (uint8_t i = 0; i < can_census_num; ++i)
                    LOGINFO("   id 0x%03X : %d frames", (int)can_census_id[i], (int)can_census_cnt[i]);
            }
            for (uint8_t i = 0; i < can_census_num; ++i)
                can_census_cnt[i] = 0;
            can_census_num = 0;
        }
    }
#endif

    EmergencyHandler(rc_online);

#if RM_BENCH_SHOOT_ENABLE
    BenchShootOverride(now); /* 台架: 覆盖成"发射开 + 按键切模式" */
#endif

    /* 推送消息 */
    PubPushMessage(chassis_cmd_pub, (void *)&chassis_cmd_send);
    PubPushMessage(gimbal_cmd_pub, (void *)&gimbal_cmd_send);
    PubPushMessage(shoot_cmd_pub, (void *)&shoot_cmd_send);
}
