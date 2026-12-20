#ifndef CHASSIS_MECANUM_H
#define CHASSIS_MECANUM_H

#include "dji_motor.h"
#include "bsp_board.h"

/* 机械参数(m)，参考 C-Board 工程；重装整车装配后请按实测轴距/轮距/轮径更新 */
#define MECANUM_WHEELBASE (0.300f)            /* 前轮中心<->后轮中心(m) */
#define MECANUM_TRACK     (0.300f)            /* 左轮中心<->右轮中心(m) */
#define MECANUM_WHEEL_R   (0.076f)            /* 轮半径(m), 152mm 麦轮为 0.076 */
#define MECANUM_RATIO     (3591.0f / 187.0f)  /* M3508 P19 减速比 ≈ 19.2032 (参考 C-Board) */

/* 轮序(俯视平面象限顺序: I=右前, II=左前, III=左后, IV=右后) */
#define MECANUM_FR        (0)
#define MECANUM_FL        (1)
#define MECANUM_RL        (2)
#define MECANUM_RR        (3)
#define MECANUM_WHEEL_CNT (4)

/* 电机 CAN 总线与电调 ID(俯视平面象限: 右前=1, 左前=2, 左后=3, 右后=4) */
#define MECANUM_CAN_BUS   BOARD_CAN1
#define MECANUM_ID_FR     (1)
#define MECANUM_ID_FL     (2)
#define MECANUM_ID_RL     (3)
#define MECANUM_ID_RR     (4)

/* 电机安装方向修正(参考 C-Board: 左右镜像安装，翻转右侧 FR/RR；若单轮转反改对应项符号) */
#define MECANUM_REV_FR    (-1)
#define MECANUM_REV_FL    (1)
#define MECANUM_REV_RL    (1)
#define MECANUM_REV_RR    (-1)

/* 速度上限(参考 C-Board: 2.0 m/s, 5.0 rad/s) */
#define MECANUM_MAX_VX          (2.0f)
#define MECANUM_MAX_VY          (2.0f)
#define MECANUM_MAX_W           (5.0f)
#define MECANUM_MAX_WHEEL_SPEED (2.0f) /* 单轮线速度上限(m/s)，混合运动超限时等比例缩放 */

/* 轮速环 PID(单位: 转子 deg/s -> C620 电流 counts; 已按 C-Board rpm/1ms 参数等效换算)
 * C-Board: Kp=15.0 counts/rpm, Ki=0.15 counts/(rpm*ms)
 * 本框架 : speed_aps = 6 * rpm, 积分乘 dt(0.001s) -> Kp = 15/6 = 2.5, Ki = 0.15*1000/6 = 25.0 */
#define MECANUM_SPEED_KP       (2.5f)
#define MECANUM_SPEED_KI       (25.0f)
#define MECANUM_SPEED_KD       (0.0f)
#define MECANUM_SPEED_MAX_OUT  (16384.0f)
#define MECANUM_SPEED_MAX_IOUT (4000.0f)

/* 简易兜底功率限幅(W), 0=关闭。
 * 注意: 比赛重装底盘应接入 modules/power_control(裁判系统 + 超级电容 + 二次功率模型)，
 *       不要依赖 24V*|I| 粗估，否则重装起步大电流时会误降速。 */
#define MECANUM_POWER_MAX (0.0f)
#define MECANUM_VOLTAGE   (24.0f)

void ChassisMecanumInit(void);
void ChassisMecanumSetVelocity(float vx, float vy, float omega);
void ChassisMecanumGetVelocity(float *vx, float *vy, float *omega);
void ChassisMecanumTask(void);
void ChassisMecanumStop(void);
uint8_t ChassisMecanumIsOnline(void);
DJIMotorInstance **ChassisMecanumGetMotors(void);

#endif /* CHASSIS_MECANUM_H */
