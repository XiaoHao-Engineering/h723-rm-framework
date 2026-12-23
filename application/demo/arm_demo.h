/**
 * @file arm_demo.h
 * @brief 4 轴机械臂舵机 demo(3×MG996R + 1×MG90S, DR16 遥控)
 *
 * 硬件:
 *   - 4 路舵机接板载 PWM1~PWM4(PE9 / PE13 / PA0 / PA2), 50Hz 标准舵机信号;
 *   - DR16 接收机的 S.BUS 口接板载 SBUS 口(UART5 / PD2, DBUS 100k 8E1);
 *   - 舵机电源必须独立供电(见 ARM_DEMO_README.md 的"供电"一节).
 *
 * 软件保护(全部在 application/demo/arm_demo.c 里, 参数在文件头的"用户标定区"):
 *   1. 每关节软限位: 输出脉宽永远夹在 [lo_us, hi_us] 内;
 *   2. 限位锁定: 顶到软限位后继续推 400ms -> 该方向锁死并回退 40us 卸力;
 *      反向推过 150(约 23%) 立刻解锁, 反向响应不受锁定影响;
 *   3. 速率限制: 脉宽变化率受限, 避免舵机瞬间换向的大电流;
 *   4. 上电回中互锁: 摇杆必须回中 300ms 后才允许运动;
 *   5. 失控保持: 遥控器掉线立即冻结目标, 舵机保持当前位置(不会掉臂).
 *
 * 开关在 application/robot_def.h 的 DEMO_ARM_ENABLE.
 */

#ifndef ARM_DEMO_H
#define ARM_DEMO_H

/**
 * @brief 机械臂 demo 初始化: 配置 4 路 PWM、上电回中、注册 DR16
 * @note 由 BoardDemoInit() 调用, 必须在 RTOS 启动前执行
 */
void ArmDemoInit(void);

/**
 * @brief 机械臂 demo 周期任务, 由 ROBOT 任务以 100Hz 调用
 */
void ArmDemoTask(void);

#endif /* ARM_DEMO_H */
