#ifndef ROBOT_CMD_H
#define ROBOT_CMD_H

#include "remote_control.h"


/**
 * @brief 机器人核心控制任务初始化,会被RobotInit()调用
 * 
 */
void RobotCMDInit();

/**
 * @brief 机器人核心控制任务,100Hz 运行
 * 
 */
void RobotCMDTask();

RC_ctrl_t *RobotCMDGetRC(void);

#endif // !ROBOT_CMD_H