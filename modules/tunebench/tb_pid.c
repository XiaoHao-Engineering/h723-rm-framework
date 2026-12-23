#include "tb_pid.h"

#include <math.h>

static float clampf_pid(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

void tb_pid_reset(TbMotorPid *p)
{
    if (!p) return;
    p->integral = 0.0f;
    p->derivative = 0.0f;
    p->last_y = 0.0f;
    p->last_u = 0.0f;
    p->initialized = 0;
}

/* 与 MotorLab/demo_pid.json 及上位机 C 仿真复核完全一致 */
float tb_pid_step(TbMotorPid *p, float target, float feedback, float dt_s)
{
    if (!p || !(dt_s > 0.0f) || !isfinite(dt_s)) return NAN;
    float e = target - feedback;
    float slope = p->initialized ? (p->last_y - feedback) / dt_s : 0.0f;
    float d = p->alpha * p->derivative + (1.0f - p->alpha) * slope;
    float v = p->kp * e + p->integral + p->kd * d;
    float inc = p->ki * e * dt_s;
    if (!isfinite(v) || !isfinite(inc) || !isfinite(d)) return NAN;
    float lo = p->last_u - p->slew * dt_s;
    float hi = p->last_u + p->slew * dt_s;
    if (lo < -p->limit) lo = -p->limit;
    if (hi > p->limit) hi = p->limit;
    float u = v < lo ? lo : (v > hi ? hi : v);
    if ((v <= hi || inc < 0.0f) && (v >= lo || inc > 0.0f)) {
        float i = p->integral + inc;
        p->integral = i < -p->limit ? -p->limit : (i > p->limit ? p->limit : i);
    }
    p->last_y = feedback;
    p->derivative = d;
    p->initialized = 1;
    p->last_u = u;
    return u;
}

void tb_traj_reset(TbPosTraj *t, float target_deg, float vmax_rpm, float amax_rpm_s,
                   uint32_t start_tick, uint32_t end_tick)
{
    if (!t) return;
    t->target_deg = target_deg;
    t->vmax_rpm = vmax_rpm > 0.0f ? vmax_rpm : 1.0f;
    t->amax_rpm_s = amax_rpm_s > 0.0f ? amax_rpm_s : 1.0f;
    t->pos_deg = 0.0f;
    t->vel_rpm = 0.0f;
    t->start_tick = start_tick;
    t->end_tick = end_tick;
}

void tb_traj_step(TbPosTraj *t, uint32_t tick, float dt_s, float *out_deg, float *out_vel_rpm)
{
    if (!t) return;
    float goal = (tick >= t->start_tick && tick < t->end_tick) ? t->target_deg : 0.0f;
    float rem = goal - t->pos_deg;
    float v_deg_s = t->vel_rpm * 6.0f;
    float a_max = t->amax_rpm_s * 6.0f;
    float v_max = t->vmax_rpm * 6.0f;

    if (fabsf(rem) <= 0.5f * a_max * dt_s * dt_s && fabsf(v_deg_s) <= a_max * dt_s) {
        t->pos_deg = goal;
        t->vel_rpm = 0.0f;
    } else {
        float v_des_mag = sqrtf(2.0f * a_max * fabsf(rem));
        if (v_des_mag > v_max) v_des_mag = v_max;
        float v_des = (rem >= 0.0f) ? v_des_mag : -v_des_mag;
        float dv = clampf_pid(v_des - v_deg_s, -a_max * dt_s, a_max * dt_s);
        v_deg_s += dv;
        float next_pos = t->pos_deg + v_deg_s * dt_s;
        if ((rem > 0.0f && next_pos > goal) || (rem < 0.0f && next_pos < goal)) {
            next_pos = goal;
            if (fabsf(v_deg_s) <= a_max * dt_s) {
                v_deg_s = 0.0f;
            }
        }
        t->pos_deg = next_pos;
        t->vel_rpm = v_deg_s / 6.0f;
    }

    if (out_deg) *out_deg = t->pos_deg;
    if (out_vel_rpm) *out_vel_rpm = t->vel_rpm;
}

void tb_dual_pid_reset(TbDualPid *d)
{
    if (!d) return;
    tb_pid_reset(&d->vel);
    tb_pid_reset(&d->pos);
}

float tb_dual_pid_step(TbDualPid *d, float ref_deg, float ref_vel_rpm,
                       float meas_deg, float meas_rpm, float dt_s,
                       float *out_vel_ref_rpm)
{
    if (!d || !(dt_s > 0.0f) || !isfinite(dt_s)) return NAN;
    TbMotorPid *p = &d->pos;
    float e_p = ref_deg - meas_deg;
    float slope_p = p->initialized ? (p->last_y - meas_deg) / dt_s : 0.0f;
    float dp = p->alpha * p->derivative + (1.0f - p->alpha) * slope_p;
    float kt = (d->k_theta > 1e-6f) ? d->k_theta : 1.0f;
    float v_ff = d->kvf * (ref_vel_rpm / kt);
    float v_raw = p->kp * e_p + p->integral + p->kd * dp + v_ff;
    float inc_p = p->ki * e_p * dt_s;
    if (!isfinite(v_raw) || !isfinite(inc_p) || !isfinite(dp)) return NAN;

    float v_cmd = clampf_pid(v_raw, -d->vlim_rpm, d->vlim_rpm);
    float raw_u = tb_pid_step(&d->vel, v_cmd, meas_rpm, dt_s);
    if (!isfinite(raw_u)) return NAN;

    int inner_sat_hi = (raw_u >= d->vel.limit - 1e-6f);
    int inner_sat_lo = (raw_u <= -d->vel.limit + 1e-6f);
    int outer_ok_hi = (v_raw <= d->vlim_rpm && !inner_sat_hi) || (inc_p < 0.0f);
    int outer_ok_lo = (v_raw >= -d->vlim_rpm && !inner_sat_lo) || (inc_p > 0.0f);
    if (outer_ok_hi && outer_ok_lo) {
        p->integral = clampf_pid(p->integral + inc_p, -d->vlim_rpm, d->vlim_rpm);
    }

    p->last_y = meas_deg;
    p->derivative = dp;
    p->initialized = 1;
    p->last_u = v_cmd;
    if (out_vel_ref_rpm) *out_vel_ref_rpm = v_cmd;
    return raw_u;
}
