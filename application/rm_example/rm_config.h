/**
 * @file rm_config.h
 * @brief 重装机器人【全部可调参数】集中配置
 *
 * 电气拓扑（以文字说明为准，总计 10 台在线电机 + 2 台预留未装）：
 *   CAN1 (BOARD_CAN1) — 底盘 4 x M3508 麦轮（C620 一拖四，0x200 / 0x201~0x204）
 *     - FR=1, FL=2, RL=3, RR=4，参数参考 C-Board 工程，见 chassis_mecanum.h
 *     - 1 ms 流量: 1 帧 TX + 4 帧 RX = 5 帧/ms
 *
 *   CAN2 (BOARD_CAN2) — 云台(龙门架 X + 抬升 Y) + 发射机构(2 摩擦轮 + 1 拨盘)
 *     - 组 0x200（云台，均位置闭环，待系统辨识后填参数并置 *_PID_TUNED=1）:
 *         X 轴龙门架前后移动 : M3508 (C620, 3591:187)  ID=1 (RX 0x201)
 *         Y 轴夹爪小幅抬升   : M2006 (C610, 36:1)      ID=2 (RX 0x202)
 *     - 组 0x1FF（发射机构，待系统辨识后填参数并置 *_PID_TUNED=1）:
 *         左摩擦轮           : M3508 (C620, 速控)      ID=5 (RX 0x205)
 *         右摩擦轮           : M3508 (C620, 速控)      ID=6 (RX 0x206)
 *         拨弹盘             : M3508 (C620, 位控)      ID=7 (RX 0x207)
 *     - 1 ms 流量: 2 帧 TX (0x200 + 0x1FF) + 5 帧 RX = 7 帧/ms
 *       （1 Mbps 标准 8B 帧不计位填充约 777 μs ≈ 77.7%，含位填充最坏接近 90%~95%，
 *         上机实测请留意 TxFIFO 丢帧与反馈最大间隔）
 *
 *   CAN3 (BOARD_CAN3) — 云台 X 轴夹爪 DM4310（+ 预留 2 x DM8009P）
 *     - 夹爪 : DM4310 V1.1 V2 (一拖四固件)  ID=1 (TX 0x3FE, RX 0x301)
 *              完整保留已系统辨识验收的双环参数（来源: application/demo/dm4310_demo.h）
 *     - 8009P: 暂未装车，不注册、不使能、不占帧
 *     - 1 ms 流量: 1 帧 TX + 1 帧 RX = 2 帧/ms
 *
 * ★ 安全约定：
 *   所有未辨识电机默认 *_PID_TUNED = 0 且 PID = 0.0f，运行时强制停机零电流；
 *   后续用 TUNEBENCH 完成系统辨识并填入参数后，再将对应宏改为 1。
 */

#ifndef RM_CONFIG_H
#define RM_CONFIG_H

#include "bsp_board.h"

/* 这一版台架调试没有裁判系统, 关掉 UI 任务(否则 UITask 会访问未初始化的裁判系统指针) */
#define RM_USE_REFEREE (0)

/* 视觉: 台架没有视觉, 关掉(不初始化串口, 也不发数据) */
#define RM_USE_VISION (0)

/* ==========================================================================
 * 一、CAN 总线与电机 ID
 * ========================================================================== */
#define RM_CAN_CHASSIS BOARD_CAN1
#define RM_CAN_GIMBAL  BOARD_CAN2
#define RM_CAN_SHOOT   BOARD_CAN2
#define RM_CAN_CLAW    BOARD_CAN3

/* --- CAN2 云台（0x200 一拖四组，均位置闭环）--- */
#define GIMBAL_X_CAN_ID (1) /* 龙门架前后移动: M3508 + 原装减速箱 (RX 0x201) */
#define GIMBAL_Y_CAN_ID (2) /* 夹爪小幅抬升:   M2006 (RX 0x202) */

/* --- CAN2 发射机构（0x1FF 一拖四组）--- */
#define FRICTION_L_ID   (5) /* 左摩擦轮: M3508 速控 (RX 0x205) */
#define FRICTION_R_ID   (6) /* 右摩擦轮: M3508 速控 (RX 0x206) */
#define LOADER_CAN_ID   (7) /* 拨弹盘:   M3508 位控 (RX 0x207) */

/* 摩擦轮是否已接线: 1=已接线(仍受 FRICTION_PID_TUNED 门控), 0=未接线 */
#define RM_FRICTION_WHEEL_ENABLE (1)

/* --- CAN3 达妙电机（一拖四固件）--- */
#define CLAW_DM4310_ENABLE (1)  /* 1=启用 CAN3 ID=1 的 DM4310 X轴夹爪 */
#define CLAW_DM4310_CAN_ID (1u) /* TX 0x3FE, RX 0x301 */
#define RM_DM8009P_ENABLE  (0)  /* 暂未装车: 不注册、不使能、不占 CAN3 帧 */

/* ==========================================================================
 * 二、云台 X 轴(龙门架 M3508) / Y 轴(抬升 M2006) 参数（待辨识）
 * ========================================================================== */
#define GIMBAL_X_RATIO (3591.0f / 187.0f) /* M3508 P19 原装减速箱 ≈ 19.2032 */
#define GIMBAL_Y_RATIO (36.0f)            /* M2006 标准减速比 36:1 */

/* 安全门控: 未辨识前保持 0（强制 DJIMotorStop 零电流输出） */
#define GIMBAL_X_PID_TUNED (0)
#define GIMBAL_Y_PID_TUNED (0)

/* X 轴 M3508 位置闭环（单位: 转子度 -> 转子度/秒 -> C620 counts，待辨识） */
#define GIMBAL_X_ANGLE_KP       (0.0f)
#define GIMBAL_X_ANGLE_KI       (0.0f)
#define GIMBAL_X_ANGLE_KD       (0.0f)
#define GIMBAL_X_ANGLE_DEADBAND (0.5f)
#define GIMBAL_X_ANGLE_MAXOUT   (1800.0f) /* 转子度/秒 */
#define GIMBAL_X_ANGLE_I_LIMIT  (200.0f)
#define GIMBAL_X_SPEED_KP       (0.0f)
#define GIMBAL_X_SPEED_KI       (0.0f)
#define GIMBAL_X_SPEED_KD       (0.0f)
#define GIMBAL_X_SPEED_MAXOUT   (6000.0f) /* C620 counts */
#define GIMBAL_X_SPEED_I_LIMIT  (2000.0f)

/* Y 轴 M2006 位置闭环（单位: 转子度 -> 转子度/秒 -> C610 counts，装丝杆带载后需重辨识）
 * 参考（2026-12-26 空载刚性台架 SI 实机定稿，见 application/demo/m2006_demo.h）：
 *   输出轴 SI: velKp=0.220, velKi=1.100, posKp=6.000, Kvf=0.95, 纯开环平滑摩擦前馈=0.150A
 *   装车带载重辨识并确认限位与重力偏置前，保持 GIMBAL_Y_PID_TUNED=0 强制停机零电流 */
#define GIMBAL_Y_ANGLE_KP       (0.0f)
#define GIMBAL_Y_ANGLE_KI       (0.0f)
#define GIMBAL_Y_ANGLE_KD       (0.0f)
#define GIMBAL_Y_ANGLE_DEADBAND (0.5f)
#define GIMBAL_Y_ANGLE_MAXOUT   (1800.0f) /* 转子度/秒 */
#define GIMBAL_Y_ANGLE_I_LIMIT  (200.0f)
#define GIMBAL_Y_SPEED_KP       (0.0f)
#define GIMBAL_Y_SPEED_KI       (0.0f)
#define GIMBAL_Y_SPEED_KD       (0.0f)
#define GIMBAL_Y_SPEED_MAXOUT   (6000.0f) /* C610 counts */
#define GIMBAL_Y_SPEED_I_LIMIT  (2000.0f)

/* 软限位（相对上电零点的输出轴角度, 度） */
#define GIMBAL_X_MIN_OUT_DEG (-180.0f)
#define GIMBAL_X_MAX_OUT_DEG (180.0f)
#define GIMBAL_Y_MIN_OUT_DEG (-45.0f)
#define GIMBAL_Y_MAX_OUT_DEG (45.0f)

/* 方向符号（实测转反改 -1.0f） */
#define GIMBAL_X_DIR (1.0f)
#define GIMBAL_Y_DIR (1.0f)

/* 摇杆满杆增量速率（输出轴 度/秒） */
#define GIMBAL_X_STICK_RATE_DEG_S (60.0f)
#define GIMBAL_Y_STICK_RATE_DEG_S (30.0f)
#define RC_DEADBAND               (20)

/* 底盘跟随占位宏（当前车无独立 Yaw 轴，底盘运行在车体系） */
#define CHASSIS_FOLLOW_DEADBAND_DEG (3.0f)
#define CHASSIS_FOLLOW_GAIN         (3.0f)
#define CHASSIS_FOLLOW_MAX_W        (6.0f)

/* ==========================================================================
 * 三、CAN3 夹爪 DM4310 V1.1 V2（完整保留已辨识验收的双环 SI 参数）
 *
 * 来源：application/demo/dm4310_demo.h（TUNEBENCH 1 kHz 实机辨识验收值）
 * 单位：内环 rad/s -> A；外环 rad -> rad/s（控制运行于 1 kHz OutputHook）
 * ========================================================================== */
#define CLAW_VEL_KP           (0.189f)
#define CLAW_VEL_KI           (5.00f)
#define CLAW_VEL_KD           (0.00f)
#define CLAW_VEL_LPF_HZ       (35.0f)  /* 速度反馈一阶低通截止频率 (Hz) */
#define CLAW_ANTI_WINDUP_KAW  (8.0f)   /* 速度环反算抗饱和增益 */

#define CLAW_POS_KP           (6.00f)
#define CLAW_POS_KI           (0.00f)
#define CLAW_POS_KD           (0.00f)
#define CLAW_VEL_LIMIT_RAD_S  (2.50f)  /* 位置外环输出限速 (rad/s) */
#define CLAW_VEL_FF           (1.00f)  /* 解析速度前馈系数 */

#define CLAW_CUR_LIMIT_A      (1.50f)  /* 软限流 (A, 约 1.54 N·m) */
#define CLAW_HARD_CUR_LIMIT_A (4.00f)  /* 绝对硬限流 (A) */
#define CLAW_CUR_SLEW_A_S     (8.00f)  /* 电流斜率限幅 (A/s) */
#define CLAW_MAX_OMEGA_RAD_S  (12.0f)  /* 超速保护阈值 (rad/s) */
#define CLAW_MAX_TEMP_C       (70u)    /* 过温保护阈值 (°C) */
#define CLAW_MAX_POS_ERR_RAD  (2.10f)  /* 位置超差保护 (~120 deg) */
#define CLAW_TARGET_SLEW_RAD_S (1.80f) /* 目标位置斜坡限速 (rad/s) */
#define CLAW_CMD_TIMEOUT_MS   (50u)    /* 100Hz 上层指令超时保护 (ms) */

#define CLAW_MIN_DEG          (-90.0f) /* 夹爪软限位（相对上电零点，度） */
#define CLAW_MAX_DEG          (90.0f)
#define CLAW_STICK_RATE_DEG_S (60.0f)  /* 拨轮满量程增量速率 (度/秒) */
#define CLAW_DIR              (1.0f)

/* ==========================================================================
 * 四、CAN2 发射机构（2 x M3508 摩擦轮速控 + 1 x M3508 拨弹盘位控，待辨识）
 * ========================================================================== */

/* --- 摩擦轮（M3508 速度环，单位: 转子度/秒 -> C620 counts）--- */
#define FRICTION_PID_TUNED      (0)     /* 安全门控: 未辨识前保持 0（强制停机零电流） */
#define FRICTION_SPEED_KP       (0.0f)  /* 待辨识 */
#define FRICTION_SPEED_KI       (0.0f)  /* 待辨识 */
#define FRICTION_SPEED_KD       (0.0f)  /* 待辨识 */
#define FRICTION_SPEED_MAXOUT   (12000.0f)
#define FRICTION_SPEED_I_LIMIT  (3000.0f)

/* 初速反解: v_bullet = eta * omega * R */
#define FRICTION_BULLET_SPEED_MPS (20.0f) /* 目标弹丸初速 m/s */
#define FRICTION_WHEEL_RADIUS_M   (0.035f)/* 摩擦轮半径 m (直径 70mm) */
#define FRICTION_SLIP             (0.90f) /* 打滑/效率系数 */
#define FRICTION_TARGET_APS \
    (FRICTION_BULLET_SPEED_MPS / (FRICTION_SLIP * FRICTION_WHEEL_RADIUS_M) * 57.29578f)
#define FRICTION_TEST_RPM       (0.0f)   /* >0: 台架测试转速上限(rpm), 0=用初速反解 */
#define FRICTION_L_DIR          (-1.0f)
#define FRICTION_R_DIR          (-1.0f)
#define FRICTION_RAMP_MS        (500.0f) /* 起转斜坡时长 (ms) */
#define FRICTION_BRAKE_MS       (400.0f) /* 刹车最长时长 (ms) */
#define FRICTION_BRAKE_STOP_APS (500.0f) /* 低于此转子转速直接断输出 (deg/s) */

/* --- 拨弹盘（M3508 位置-速度双环，单位: 转子度 -> 转子度/秒 -> C620 counts）--- */
#define LOADER_PID_TUNED        (0)                /* 安全门控: 未辨识前保持 0（强制停机零电流） */
#define LOADER_RATIO            (3591.0f / 187.0f) /* M3508 P19 减速比 */
#define LOADER_ANGLE_KP         (0.0f)             /* 待辨识 */
#define LOADER_ANGLE_KI         (0.0f)             /* 待辨识 */
#define LOADER_ANGLE_KD         (0.0f)             /* 待辨识 */
#define LOADER_ANGLE_DEADBAND   (1.0f)
#define LOADER_ANGLE_MAXOUT     (3600.0f)          /* 转子度/秒 */
#define LOADER_ANGLE_I_LIMIT    (200.0f)
#define LOADER_SPEED_KP         (0.0f)             /* 待辨识 */
#define LOADER_SPEED_KI         (0.0f)             /* 待辨识 */
#define LOADER_SPEED_KD         (0.0f)             /* 待辨识 */
#define LOADER_SPEED_MAXOUT     (10000.0f)         /* C620 counts */
#define LOADER_SPEED_I_LIMIT    (3000.0f)

#define LOADER_SLOTS            (12)               /* 每圈槽数（决定单发角度） */
#define LOADER_ONE_BULLET_DEG   (360.0f / (float)LOADER_SLOTS)
#define LOADER_DIR              (1.0f)             /* 装反改 -1.0f */
#define LOADER_FIRE_RATE_HZ     (5.0f)             /* 与 3600 deg/s 限速(理论上限6.25发/s)匹配 */
#define LOADER_POS_DONE_DEG     (2.0f)             /* 输出轴到位误差阈值 (deg) */
#define LOADER_SINGLE_COOL_MS   (250.0f)           /* 单发冷却时间 (ms) */
#define LOADER_SINGLE_TIMEOUT_MS (1000.0f)         /* 单发超时判卡弹 (ms) */
#define LOADER_REVERSE_DPS      (90.0f)            /* 反转退弹输出轴速度 (deg/s) */

/* 卡弹保护（基于 C620 实测电流 + 位置跟踪误差） */
#define LOADER_JAM_CURRENT_A    (8.0f)             /* 堵转判定电流阈值 (A) */
#define LOADER_JAM_ERR_OUT_DEG  (8.0f)             /* 输出轴跟踪误差阈值 (deg) */
#define LOADER_JAM_MS           (300.0f)           /* 持续多久判定卡弹 (ms) */
#define LOADER_BACKOFF_DEG      (45.0f)            /* 卡弹后回拨输出轴角度 (deg) */
#define LOADER_BACKOFF_TIMEOUT_MS (800.0f)         /* 回拨到位超时 (ms) */
#define LOADER_SETTLE_MS        (180.0f)           /* 回拨到位后稳定等待时间 (ms) */
#define LOADER_RETRY_MAX        (3u)               /* 连续卡弹次数上限（达到后锁存故障） */

/* ================= 发射热量管理 ================= */
#define RM_BENCH_SHOOT_ENABLE          (0)
#define SHOOT_HEAT_BENCH_BYPASS        (1) /* 台架调试旁路; 上场前改 0 */

#define SHOOT_HEAT_ENABLE              (1)
#define SHOOT_HEAT_COOLING_FIRST       (1)
#define SHOOT_HEAT_LIMIT_COOL          (88.0f)
#define SHOOT_HEAT_COOL_RPS_COOL       (24.0f)
#define SHOOT_HEAT_LIMIT_BURST         (230.0f)
#define SHOOT_HEAT_COOL_RPS_BURST      (14.0f)
#define SHOOT_HEAT_PER_SHOT            (10.0f)
#define SHOOT_HEAT_SETTLE_MS           (100.0f)
#define SHOOT_HEAT_MAX_RPS             (10.0f)
#define SHOOT_HEAT_POLICY_STEADY       (1)

#define SHOOT_HEAT_DETECT_AMP          (6.0f)
#define SHOOT_HEAT_DETECT_MS           (20.0f)
#define SHOOT_HEAT_DETECT_REARM_RATIO  (0.6f)
#define SHOOT_HEAT_FRICTION_READY_APS  (12000.0f)
#define SHOOT_HEAT_CONFIRM_TIMEOUT_MS  (300.0f)
#define SHOOT_HEAT_SOFT_RATIO          (0.85f)
#define SHOOT_HEAT_HARD_RATIO          (0.95f)

/* VOFA+ 波形(UART1, JustFloat, 8 通道) */
#define SHOOT_HEAT_VOFA_ENABLE         (1)
#define SHOOT_HEAT_VOFA_UART           BOARD_USART1
#define SHOOT_HEAT_VOFA_DIV            (4)

/* ==========================================================================
 * 五、遥控映射(DR16 / DT7)
 *
 *   右拨杆下 = 全车急停，中 = 正常，上 = 底盘小陀螺（上升沿触发拨盘单发）
 *   右摇杆控制底盘平移（保留鼠标左/右键优先控制与回中交接安全链）
 *   左拨杆中 = 云台模式：左摇杆竖直 -> X轴龙门架，左摇杆水平 -> Y轴2006，拨轮 -> DM4310夹爪
 *   左拨杆下 = 发射模式：开摩擦轮，左摇杆水平 -> 连发方向（暂停修改 X/Y 目标）
 *   左拨杆上 = 安全待机：关摩擦轮（右拨杆上可单发）
 * ========================================================================== */
#define RC_VX_MAX            (2.0f / 6.0f) /* m/s */
#define RC_VY_MAX            (2.0f / 6.0f) /* m/s */
#define RC_WZ_MAX            (5.0f / 6.0f) /* rad/s */
#define RC_MOUSE_SPEED       (0.20f)       /* m/s */
#define RC_MOUSE_MAX_HOLD_MS (3000u)
#define RC_DIAL_DEADBAND     (30)

#define RC_VX_SIGN   (1.0f)
#define RC_VY_SIGN   (1.0f)
#define RC_X_SIGN    (1.0f)
#define RC_Y_SIGN    (1.0f)
#define RC_CLAW_SIGN (1.0f)

#endif /* RM_CONFIG_H */
