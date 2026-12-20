/**
 * @file chassis.c
 * @brief 底盘应用: 4 x M3508 麦轮(O 型布局), 运动学与电机注册都在 chassis_mecanum 里
 *
 * 这一层只做三件事:
 *   1. 订阅 cmd 发来的底盘指令(vx/vy/wz + 模式);
 *   2. 把"云台系速度"旋到底盘系(offset_angle), 再按模式决定 wz;
 *   3. 把速度交给 ChassisMecanumSetVelocity(), 由它做逆解、限幅、轮速环参考。
 *
 * 注意: 比赛重装底盘功率限制建议通过 ChassisMecanumGetMotors() 接入 modules/power_control。
 */

#include "chassis.h"
#include "robot_def.h"
#include "rm_config.h"

#include "chassis_mecanum.h"
#include "message_center.h"
#include "general_def.h"
#include "bsp_board.h"

#include <math.h>

static Publisher_t *chassis_pub;            // 用于发布底盘的数据
static Subscriber_t *chassis_sub;           // 用于订阅底盘的控制命令
static Chassis_Ctrl_Cmd_s chassis_cmd_recv; // 底盘接收到的控制命令
static Chassis_Upload_Data_s chassis_feedback_data;

/* 把角度归一化到 [-180, 180] */
static float Wrap180(float deg)
{
    while (deg > 180.0f)
        deg -= 360.0f;
    while (deg < -180.0f)
        deg += 360.0f;
    return deg;
}

void ChassisInit()
{
    /* 4 x M3508(麦轮) 在 CAN1 上注册(右前=1 左前=2 左后=3 右后=4), 见 chassis_mecanum.c */
    ChassisMecanumInit();

    chassis_sub = SubRegister("chassis_cmd", sizeof(Chassis_Ctrl_Cmd_s));
    chassis_pub = PubRegister("chassis_feed", sizeof(Chassis_Upload_Data_s));

    LOGINFO("[chassis] mecanum 4-wheel chassis init");
}

/* 机器人底盘控制核心任务 */
void ChassisTask()
{
    /* CMD 与底盘在同一次 RobotTask 中依次执行，缺消息时不能沿用旧速度。 */
    if (!SubGetMessage(chassis_sub, &chassis_cmd_recv))
        chassis_cmd_recv.chassis_mode = CHASSIS_ZERO_FORCE;

    /* ---------------- 1. 按模式决定自转速度 ---------------- */
    float wz_cmd = chassis_cmd_recv.wz;

    switch (chassis_cmd_recv.chassis_mode)
    {
    default:
    case CHASSIS_ZERO_FORCE: // 急停: 四轮零输出
        ChassisMecanumStop();
        PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
        return;

    case CHASSIS_NO_FOLLOW: // 不跟随: 保持全向平移, 不转
        wz_cmd = 0.0f;
        break;

    case CHASSIS_ROTATE: // 小陀螺: 固定角速度旋转
        wz_cmd = RC_WZ_MAX;
        break;

    case CHASSIS_FOLLOW_GIMBAL_YAW: // 跟随云台: 按角度偏差闭环
    {
        const float err = Wrap180(chassis_cmd_recv.offset_angle);
        if (fabsf(err) < CHASSIS_FOLLOW_DEADBAND_DEG)
            wz_cmd = 0.0f;
        else
        {
            /* 偏差越大转得越快, 平方项让近距离不过冲 */
            wz_cmd = -CHASSIS_FOLLOW_GAIN * err * fabsf(err) / 180.0f;
            if (wz_cmd > CHASSIS_FOLLOW_MAX_W)
                wz_cmd = CHASSIS_FOLLOW_MAX_W;
            if (wz_cmd < -CHASSIS_FOLLOW_MAX_W)
                wz_cmd = -CHASSIS_FOLLOW_MAX_W;
        }
        break;
    }

    }

    /* ---------------- 2. 云台系速度 -> 底盘系 ---------------- */
    /* 云台指向的方向为 x 正方向, 底盘逆时针为正:
     * 把摇杆给的(vx,vy)按 offset_angle 旋转到底盘坐标系 */
    const float th = chassis_cmd_recv.offset_angle * DEGREE_2_RAD;
    const float c = cosf(th);
    const float s = sinf(th);
    const float chassis_vx = chassis_cmd_recv.vx * c - chassis_cmd_recv.vy * s;
    const float chassis_vy = chassis_cmd_recv.vx * s + chassis_cmd_recv.vy * c;

    /* ---------------- 3. 解算 + 下发 ---------------- */
    ChassisMecanumSetVelocity(chassis_vx, chassis_vy, wz_cmd);
    ChassisMecanumTask(); // 把轮速参考交给电机模块

    PubPushMessage(chassis_pub, (void *)&chassis_feedback_data);
}
