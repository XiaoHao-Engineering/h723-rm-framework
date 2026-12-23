#ifndef TB_PID_H
#define TB_PID_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 与上位机 MotorLab/demo_pid.json 及 C 复核器逐拍一致的速度环 PID */
typedef struct {
    float kp, ki, kd, alpha, limit, slew;
    float integral, derivative, last_y, last_u;
    int   initialized;
} TbMotorPid;

/* 确定性限速/限加速度位置梯形轨迹发生器（与 JS / MATLAB / Simulink 逐拍一致） */
typedef struct {
    float    target_deg;
    float    vmax_rpm;
    float    amax_rpm_s;
    float    pos_deg;
    float    vel_rpm;
    uint32_t start_tick;
    uint32_t end_tick;
} TbPosTraj;

/* 双环串级位置控制器（外环 deg -> rpm + 速度前馈 kvf；内环 rpm -> drive） */
typedef struct {
    TbMotorPid vel;
    TbMotorPid pos;
    float      kvf;
    float      k_theta;
    float      vlim_rpm;
} TbDualPid;

void  tb_pid_reset(TbMotorPid *p);
float tb_pid_step(TbMotorPid *p, float target, float feedback, float dt_s);

void  tb_traj_reset(TbPosTraj *t, float target_deg, float vmax_rpm, float amax_rpm_s,
                    uint32_t start_tick, uint32_t end_tick);
void  tb_traj_step(TbPosTraj *t, uint32_t tick, float dt_s, float *out_deg, float *out_vel_rpm);

void  tb_dual_pid_reset(TbDualPid *d);
float tb_dual_pid_step(TbDualPid *d, float ref_deg, float ref_vel_rpm,
                       float meas_deg, float meas_rpm, float dt_s,
                       float *out_vel_ref_rpm);

#ifdef __cplusplus
}
#endif

#endif /* TB_PID_H */
