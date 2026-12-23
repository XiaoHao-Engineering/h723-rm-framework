#include "tb_bench.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static void send_ctrl(TbBench *b, const char *body)
{
    char tx[TB_LINE_MAX_LEN];
    size_t len = tb_proto_pack(tx, sizeof(tx), body);
    if (len > 0u && b->hal.uart_tx_send) {
        (void)b->hal.uart_tx_send(tx, len);
    }
}

static void send_err(TbBench *b, const char *code, const char *msg)
{
    char body[192];
    snprintf(body, sizeof(body), "ERR code=%s msg=%s", code, msg);
    send_ctrl(b, body);
}

static void send_ready(TbBench *b)
{
    const char *st = "IDLE";
    if (b->state == TB_STATE_CONFIGURING) st = "CONFIGURING";
    else if (b->state == TB_STATE_ARMED) st = "ARMED";
    else if (b->state == TB_STATE_RUNNING) st = "RUNNING";
    else if (b->state == TB_STATE_UPLOADING) st = "UPLOADING";
    else if (b->state == TB_STATE_FAULT) st = "FAULT";

    char body[232];
    snprintf(body, sizeof(body),
             "READY fw=%s hz=%u period_us=%u max_frames=%u max_u=%.6g max_rpm=%.6g max_a=%.6g max_deg=%.6g max_slew=%.6g caps=dual,cfg kt_drive_a=%.7g state=%s",
             TB_FW_VERSION,
             (unsigned)TB_CTRL_FREQ_HZ,
             (unsigned)TB_CTRL_PERIOD_US,
             (unsigned)TB_MAX_FRAMES,
             (double)TB_HARD_MAX_DRIVE,
             (double)TB_HARD_MAX_RPM,
             (double)TB_HARD_MAX_CURRENT_A,
             (double)TB_HARD_MAX_ANGLE_DEG,
             (double)TB_HARD_MAX_SLEW,
             (double)TB_KT_DRIVE_TO_A,
             st);
    send_ctrl(b, body);
}

static void send_armed(TbBench *b)
{
    char body[236];
    const TbPlan *pl = &b->plan;
    if (pl->mode == 4u || pl->mode == 5u) {
        snprintf(body, sizeof(body),
                 "ARMED tok=%08X mode=%u frames=%u period_us=%u cfg_crc=%04X",
                 (unsigned)pl->tok, (unsigned)pl->mode, (unsigned)pl->frames,
                 (unsigned)pl->period_us, (unsigned)pl->cfg_crc);
    } else if (pl->mode == 3u) {
        snprintf(body, sizeof(body),
                 "ARMED tok=%08X mode=%u frames=%u period_us=%u amp=%.7g dwell=%u seed=%u slew=%.7g kp=%.7g ki=%.7g kd=%.7g alpha=%.7g target=%.7g cfg_crc=%04X",
                 (unsigned)pl->tok, (unsigned)pl->mode, (unsigned)pl->frames,
                 (unsigned)pl->period_us, (double)pl->amp, (unsigned)pl->dwell,
                 (unsigned)pl->seed, (double)pl->slew,
                 (double)pl->kp, (double)pl->ki, (double)pl->kd,
                 (double)pl->alpha, (double)pl->target, (unsigned)pl->cfg_crc);
    } else {
        snprintf(body, sizeof(body),
                 "ARMED tok=%08X mode=%u frames=%u period_us=%u amp=%.7g dwell=%u seed=%u slew=%.7g cfg_crc=%04X",
                 (unsigned)pl->tok, (unsigned)pl->mode, (unsigned)pl->frames,
                 (unsigned)pl->period_us, (double)pl->amp, (unsigned)pl->dwell,
                 (unsigned)pl->seed, (double)pl->slew, (unsigned)pl->cfg_crc);
    }
    send_ctrl(b, body);
}

static void trigger_fault_isr(TbBench *b, const char *code, const char *msg)
{
    if (b->hal.apply_drive) b->hal.apply_drive(0.0f);
    b->state = TB_STATE_FAULT;
    snprintf(b->fault_code, sizeof(b->fault_code), "%s", code);
    snprintf(b->fault_msg, sizeof(b->fault_msg), "%s", msg);
    b->fault_pending = 1u;
}

static int validate_common(const TbPlan *pl, const char **code, const char **msg)
{
    if (pl->period_us != TB_CTRL_PERIOD_US) {
        *code = "PERIOD"; *msg = "board_is_fixed_1khz_1000us"; return 0;
    }
    if (pl->frames < 20u || pl->frames > TB_MAX_FRAMES) {
        *code = "FRAMES"; *msg = "frames_out_of_ram_limit"; return 0;
    }
    if (pl->dwell < 1u || pl->dwell > pl->frames) {
        *code = "DWELL"; *msg = "invalid_dwell"; return 0;
    }
    if (pl->cap_u <= 0.0f || pl->cap_u > TB_HARD_MAX_DRIVE + 1e-6f) {
        *code = "MAX_U"; *msg = "drive_cap_exceeds_board_hard_limit"; return 0;
    }
    if (pl->cap_r <= 0.0f || pl->cap_r > TB_HARD_MAX_RPM + 1e-4f) {
        *code = "MAX_RPM"; *msg = "rpm_cap_exceeds_board_hard_limit"; return 0;
    }
    if (pl->cap_a <= 0.0f || pl->cap_a > TB_HARD_MAX_CURRENT_A + 1e-4f) {
        *code = "MAX_A"; *msg = "current_cap_exceeds_board_hard_limit"; return 0;
    }
    if (pl->cap_d <= 0.0f || pl->cap_d > TB_HARD_MAX_ANGLE_DEG + 1e-3f) {
        *code = "MAX_DEG"; *msg = "angle_cap_exceeds_board_hard_limit"; return 0;
    }
    return 1;
}

static int validate_plan(const TbPlan *pl, const char **code, const char **msg)
{
    if (!validate_common(pl, code, msg)) return 0;

    if (pl->mode <= 3u) {
        if (pl->amp < 0.0f || pl->amp > pl->cap_u + 1e-6f) {
            *code = "MAX_U"; *msg = "drive_exceeds_board_hard_limit"; return 0;
        }
        if (pl->slew <= 0.0f || pl->slew > TB_HARD_MAX_SLEW + 1e-5f) {
            *code = "MAX_SLEW"; *msg = "slew_exceeds_board_hard_limit"; return 0;
        }
        if (pl->mode == 2u && pl->frames < 100u) {
            *code = "SHORT"; *msg = "ident_requires_at_least_100_frames"; return 0;
        }
        if (pl->mode == 3u) {
            if (!(pl->kp > 0.0f) || pl->ki < 0.0f || pl->kd < 0.0f ||
                pl->alpha < 0.0f || pl->alpha >= 1.0f ||
                !(pl->target > 0.0f) || pl->target > pl->cap_r) {
                *code = "PID"; *msg = "invalid_closed_loop_parameters"; return 0;
            }
        }
        return 1;
    }

    /* mode 4 (POS_IDENT) / mode 5 (POS_CLOSED)：amp=速度rpm, slew=速度斜率rpm/s, v_limit/v_slew=内环驱动上限 */
    if (!(pl->kp > 0.0f) || pl->ki < 0.0f || pl->kd < 0.0f ||
        pl->alpha < 0.0f || pl->alpha >= 1.0f) {
        *code = "VEL_PID"; *msg = "invalid_inner_velocity_pid"; return 0;
    }
    if (!(pl->v_limit > 0.0f) || pl->v_limit > pl->cap_u + 1e-6f) {
        *code = "MAX_U"; *msg = "inner_limit_exceeds_cap_u"; return 0;
    }
    if (!(pl->v_slew > 0.0f) || pl->v_slew > TB_HARD_MAX_SLEW + 1e-5f) {
        *code = "MAX_SLEW"; *msg = "inner_slew_exceeds_hard_limit"; return 0;
    }
    if (pl->mode == 4u) {
        if (pl->frames < 100u) {
            *code = "SHORT"; *msg = "pos_ident_requires_at_least_100_frames"; return 0;
        }
        if (!(pl->amp > 0.0f) || pl->amp > pl->cap_r + 1e-4f || !(pl->slew > 0.0f)) {
            *code = "POS_ID"; *msg = "invalid_pos_ident_speed_profile"; return 0;
        }
        return 1;
    }
    if (pl->mode == 5u) {
        if (!(pl->pkp > 0.0f) || pl->pki < 0.0f || pl->pkd < 0.0f ||
            pl->palpha < 0.0f || pl->palpha >= 1.0f) {
            *code = "POS_PID"; *msg = "invalid_outer_position_pid"; return 0;
        }
        if (!(pl->vlim > 0.0f) || pl->vlim > pl->cap_r + 1e-4f) {
            *code = "MAX_RPM"; *msg = "outer_vlim_exceeds_cap_r"; return 0;
        }
        if (pl->kvf < 0.0f || pl->kvf > 1.5f) {
            *code = "KVF"; *msg = "kvf_out_of_range"; return 0;
        }
        if (!(pl->k_theta > 0.01f && pl->k_theta < 100.0f)) {
            *code = "KTHETA"; *msg = "ktheta_out_of_range"; return 0;
        }
        if (fabsf(pl->pos_target) < 0.1f || fabsf(pl->pos_target) > pl->cap_d + 1e-3f) {
            *code = "POS_TGT"; *msg = "pos_target_exceeds_cap_d"; return 0;
        }
        if (!(pl->amax_rpm_s > 0.0f) || pl->amax_rpm_s > 2000.0f) {
            *code = "AMAX"; *msg = "invalid_traj_amax"; return 0;
        }
        if (!(pl->amp > 0.0f) || pl->amp > pl->vlim + 1e-4f) {
            *code = "VMAX"; *msg = "traj_vmax_exceeds_vlim"; return 0;
        }
        return 1;
    }
    *code = "MODE"; *msg = "unsupported_mode";
    return 0;
}

static void start_armed_run(TbBench *b)
{
    b->tick_idx = 0u;
    b->elapsed_us = 0u;
    b->last_tick_us = b->hal.now_us ? b->hal.now_us() : 0u;
    b->prng_state = b->plan.seed ? b->plan.seed : 1u;
    b->prng_level = 0.0f;
    b->last_drive = 0.0f;
    b->last_vel_ref = 0.0f;
    b->run_pos0_deg = 0.0f;
    b->recorded_frames = 0u;
    b->upload_idx = 0u;

    memset(&b->pid, 0, sizeof(b->pid));
    b->pid.kp = b->plan.kp;
    b->pid.ki = b->plan.ki;
    b->pid.kd = b->plan.kd;
    b->pid.alpha = b->plan.alpha;
    b->pid.limit = (b->plan.mode == 4u) ? b->plan.v_limit : b->plan.amp;
    b->pid.slew = (b->plan.mode == 4u) ? b->plan.v_slew : b->plan.slew;
    tb_pid_reset(&b->pid);

    memset(&b->dual, 0, sizeof(b->dual));
    b->dual.vel.kp = b->plan.kp;
    b->dual.vel.ki = b->plan.ki;
    b->dual.vel.kd = b->plan.kd;
    b->dual.vel.alpha = b->plan.alpha;
    b->dual.vel.limit = b->plan.v_limit;
    b->dual.vel.slew = b->plan.v_slew;
    b->dual.pos.kp = b->plan.pkp;
    b->dual.pos.ki = b->plan.pki;
    b->dual.pos.kd = b->plan.pkd;
    b->dual.pos.alpha = b->plan.palpha;
    b->dual.pos.limit = b->plan.vlim;
    b->dual.pos.slew = 1e6f;
    b->dual.kvf = b->plan.kvf;
    b->dual.k_theta = b->plan.k_theta;
    b->dual.vlim_rpm = b->plan.vlim;
    tb_dual_pid_reset(&b->dual);

    uint32_t start = (b->plan.frames / 10u >= 20u) ? (b->plan.frames / 10u) : 20u;
    uint32_t end = (b->plan.frames * 6u) / 10u;
    if (end <= start + 20u) end = (b->plan.frames > 20u) ? (b->plan.frames - 20u) : b->plan.frames;
    tb_traj_reset(&b->traj, b->plan.pos_target, b->plan.amp, b->plan.amax_rpm_s, start, end);

    b->run_notify_pending = 1u;
    b->state = TB_STATE_RUNNING;
}

void tb_bench_init(TbBench *b, const TbBenchHal *hal)
{
    if (!b || !hal) return;
    memset(b, 0, sizeof(*b));
    b->hal = *hal;
    b->state = TB_STATE_IDLE;
    if (b->hal.apply_drive) b->hal.apply_drive(0.0f);
}

void tb_bench_rx_bytes(TbBench *b, const uint8_t *data, size_t len)
{
    if (!b || !data) return;
    for (size_t i = 0; i < len; ++i) {
        uint16_t next = (uint16_t)((b->rx_head + 1u) % TB_RX_RING_SIZE);
        if (next != b->rx_tail) {
            b->rx_ring[b->rx_head] = data[i];
            b->rx_head = next;
        }
    }
}

void tb_bench_confirm_button(TbBench *b)
{
    if (!b) return;
    b->confirm_btn_req = 1u;
}

void tb_bench_estop(TbBench *b, const char *reason)
{
    if (!b) return;
    b->estop_req = 1u;
    if (b->hal.apply_drive) b->hal.apply_drive(0.0f);
    if (reason && *reason) {
        snprintf(b->fault_msg, sizeof(b->fault_msg), "%s", reason);
    } else {
        snprintf(b->fault_msg, sizeof(b->fault_msg), "ESTOP");
    }
}

TbBenchState tb_bench_state(const TbBench *b)
{
    return b ? b->state : TB_STATE_FAULT;
}

static float next_paired_prbs_level(TbBench *b, uint32_t k, uint32_t n, uint32_t d)
{
    if (k < d || k >= n - d) return 0.0f;
    if ((k % d) == 0u) {
        if (((k / d) & 1u) != 0u) {
            uint32_t x = b->prng_state;
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            b->prng_state = x;
            float sign = (x & 1u) ? 1.0f : -1.0f;
            float mag = (float)(1u + ((x >> 1) & 3u)) * 0.25f;
            b->prng_level = sign * mag;
        } else {
            b->prng_level = -b->prng_level;
        }
    }
    return b->prng_level;
}

/* 1 kHz 实时控制与采样函数（ISR / 1ms 高优先级任务安全，零串口阻塞） */
void tb_bench_tick_1khz(TbBench *b)
{
    if (!b) return;

    if (b->estop_req) {
        if (b->hal.apply_drive) b->hal.apply_drive(0.0f);
        b->state = TB_STATE_IDLE;
        return;
    }

    if (b->state != TB_STATE_RUNNING) {
        if (b->hal.apply_drive) b->hal.apply_drive(0.0f);
        return;
    }

    uint32_t now_us = b->hal.now_us ? b->hal.now_us() : (b->last_tick_us + TB_CTRL_PERIOD_US);
    uint32_t dt_us = (b->tick_idx == 0u) ? TB_CTRL_PERIOD_US : (uint32_t)(now_us - b->last_tick_us);
    b->last_tick_us = now_us;
    if (b->tick_idx > 0u) {
        b->elapsed_us += dt_us;
    }

    TbSensorSample s;
    memset(&s, 0, sizeof(s));
    if (b->hal.read_sensors) {
        b->hal.read_sensors(&s);
    }

    /* 实时硬安全保护：任一超限当拍立刻撤力并锁定 FAULT */
    float lim_r = (b->plan.cap_r < TB_HARD_MAX_RPM) ? b->plan.cap_r : TB_HARD_MAX_RPM;
    float lim_a = (b->plan.cap_a < TB_HARD_MAX_CURRENT_A) ? b->plan.cap_a : TB_HARD_MAX_CURRENT_A;
    float lim_d = (b->plan.cap_d < TB_HARD_MAX_ANGLE_DEG) ? b->plan.cap_d : TB_HARD_MAX_ANGLE_DEG;

    if (s.motor_fault) {
        trigger_fault_isr(b, "MOTOR_FAULT", "driver_reported_fault");
        return;
    }
    if (!isfinite(s.speed_rpm) || !isfinite(s.current_A) || !isfinite(s.pos_deg)) {
        trigger_fault_isr(b, "SENSOR_NAN", "non_finite_sensor_reading");
        return;
    }

    /* 启动第 0 拍锁存本轮相对零点，并校验 mode 4/5 静止启动 */
    if (b->tick_idx == 0u) {
        b->run_pos0_deg = s.pos_deg;
        if (b->plan.mode >= 4u) {
            float still_lim = 0.15f * lim_r;
            if (still_lim < 10.0f) still_lim = 10.0f;
            if (fabsf(s.speed_rpm) > still_lim) {
                trigger_fault_isr(b, "NOT_STILL", "motor_moving_at_start");
                return;
            }
        }
    }

    float rel_deg = s.pos_deg - b->run_pos0_deg;

    if (fabsf(s.speed_rpm) > lim_r) {
        trigger_fault_isr(b, "OVER_RPM", "speed_exceeded_cap");
        return;
    }
    if (fabsf(s.current_A) > lim_a) {
        trigger_fault_isr(b, "OVER_CURR", "current_exceeded_cap");
        return;
    }
    if (fabsf(s.pos_deg) > TB_HARD_MAX_ANGLE_DEG || fabsf(rel_deg) > lim_d) {
        trigger_fault_isr(b, "OVER_DEG", "angle_exceeded_cap");
        return;
    }
    /* mode 4/5 预留制动距离前瞻保护（仅当运动朝向越界方向时触发） */
    if (b->plan.mode >= 4u && (rel_deg * s.speed_rpm) > 0.0f) {
        float v_deg_s = fabsf(s.speed_rpm) * 6.0f;
        float a_brake = (b->plan.mode == 5u && b->plan.amax_rpm_s > 20.0f)
                        ? (b->plan.amax_rpm_s * 6.0f * 1.5f) : 600.0f;
        if (a_brake < 180.0f) a_brake = 180.0f;
        float d_stop = (v_deg_s * v_deg_s) / (2.0f * a_brake);
        if (fabsf(rel_deg) + d_stop > lim_d * 1.05f && fabsf(rel_deg) > lim_d * 0.5f) {
            trigger_fault_isr(b, "OVER_DEG", "braking_distance_exceeded_cap");
            return;
        }
    }

    const uint32_t k = b->tick_idx;
    const uint32_t n = b->plan.frames;
    const uint32_t d = b->plan.dwell;
    const float a = b->plan.amp;
    const float dt_s = (float)dt_us * 0.000001f;
    const float step = b->plan.slew * ((float)b->plan.period_us * 0.000001f);

    float target = 0.0f;
    float raw_u = 0.0f;
    uint8_t reset_flag = 0u;

    if (b->plan.mode == 1u) {
        /* PROBE：静止基线 [0, d) + 单向正向脉冲 [d, stop) + 平稳回零 [stop, n) */
        uint32_t stop = d + 4u * d;
        if (stop > n / 2u) stop = n / 2u;
        if (stop <= d + 10u && n > d + 20u) stop = n - d;
        float cmd = (k >= d && k < stop) ? a : 0.0f;
        float delta = cmd - b->last_drive;
        if (delta > step) delta = step;
        if (delta < -step) delta = -step;
        b->last_drive = b->last_drive + delta;
        raw_u = (k == n - 1u) ? 0.0f : b->last_drive;
    } else if (b->plan.mode == 2u) {
        /* IDENT：与上位机 plan295.js 位精确一致的成对变幅 PRBS + 斜率限制 */
        float lvl = next_paired_prbs_level(b, k, n, d);
        float delta = (lvl * a) - b->last_drive;
        if (delta > step) delta = step;
        if (delta < -step) delta = -step;
        b->last_drive = b->last_drive + delta;
        raw_u = (k == n - 1u) ? 0.0f : b->last_drive;
    } else if (b->plan.mode == 3u) {
        /* CLOSED：闭环正向速度阶跃 + 回零，严格匹配 motor292.feedback 与 C 对拍 */
        uint32_t start = (n / 10u >= 20u) ? (n / 10u) : 20u;
        uint32_t end = (n * 8u) / 10u;
        if (end <= start + 10u) end = n - 1u;
        target = (k >= start && k < end) ? b->plan.target : 0.0f;
        reset_flag = (k == 0u) ? 1u : 0u;
        raw_u = tb_pid_step(&b->pid, target, s.speed_rpm, dt_s);
        if (!isfinite(raw_u)) {
            trigger_fault_isr(b, "PID_NAN", "pid_output_non_finite");
            return;
        }
    } else if (b->plan.mode == 4u) {
        /* POS_IDENT：速度闭环已锁定，施加成对变幅速度激励，记录 omega_ref -> omega -> pos_deg */
        float lvl = next_paired_prbs_level(b, k, n, d);
        float delta = (lvl * a) - b->last_vel_ref;
        if (delta > step) delta = step;
        if (delta < -step) delta = -step;
        b->last_vel_ref = b->last_vel_ref + delta;
        target = (k == n - 1u) ? 0.0f : b->last_vel_ref;
        reset_flag = (k == 0u) ? 1u : 0u;
        raw_u = tb_pid_step(&b->pid, target, s.speed_rpm, dt_s);
        if (!isfinite(raw_u)) {
            trigger_fault_isr(b, "PID_NAN", "pid_output_non_finite");
            return;
        }
    } else {
        /* POS_CLOSED：确定性梯形轨迹位置阶跃 + 稳态保持 + 平滑回零 */
        float ref_deg = 0.0f, ref_vel_rpm = 0.0f, vel_ref_cmd = 0.0f;
        tb_traj_step(&b->traj, k, dt_s, &ref_deg, &ref_vel_rpm);
        target = ref_deg;
        reset_flag = (k == 0u) ? 1u : 0u;
        raw_u = tb_dual_pid_step(&b->dual, ref_deg, ref_vel_rpm, rel_deg, s.speed_rpm, dt_s, &vel_ref_cmd);
        if (!isfinite(raw_u)) {
            trigger_fault_isr(b, "PID_NAN", "dual_pid_output_non_finite");
            return;
        }
    }

    float max_u = (b->plan.cap_u < TB_HARD_MAX_DRIVE) ? b->plan.cap_u : TB_HARD_MAX_DRIVE;
    if (b->plan.mode >= 4u && b->plan.v_limit < max_u) {
        max_u = b->plan.v_limit;
    }
    if (raw_u > max_u) raw_u = max_u;
    if (raw_u < -max_u) raw_u = -max_u;

    float actual_u = raw_u;
    if (b->hal.apply_drive) {
        float ret = b->hal.apply_drive(raw_u);
        if (isfinite(ret)) actual_u = ret;
    }

    TbLogFrame *f = &b->log[k];
    f->time_us = b->elapsed_us;
    f->drive = actual_u;
    f->speed = s.speed_rpm;
    f->target = target;
    f->raw_u = raw_u;
    f->current_A = s.current_A;
    f->pos_deg = rel_deg;
    f->dt_us = (dt_us > 65535u) ? 65535u : (uint16_t)dt_us;
    f->reset = reset_flag;
    f->mode = b->plan.mode;

    b->tick_idx = k + 1u;
    if (b->tick_idx >= n) {
        if (b->hal.apply_drive) b->hal.apply_drive(0.0f);
        b->recorded_frames = n;
        b->upload_idx = 0u;
        b->upload_begin_pending = 1u;
        b->state = TB_STATE_UPLOADING;
    }
}

static void handle_line(TbBench *b, const char *line)
{
    TbCommand cmd;
    if (!tb_proto_parse(line, &cmd)) return;

    if (cmd.type == TB_CMD_STOP) {
        b->estop_req = 0u;
        if (b->hal.apply_drive) b->hal.apply_drive(0.0f);
        b->state = TB_STATE_IDLE;
        b->fault_pending = 0u;
        b->upload_begin_pending = 0u;
        memset(&b->staging_plan, 0, sizeof(b->staging_plan));
        send_ctrl(b, "STOPPED reason=HOST_STOP");
        return;
    }
    if (cmd.type == TB_CMD_BAD_CRC) {
        send_err(b, "CRC", "crc16_mismatch");
        return;
    }
    if (cmd.type == TB_CMD_BAD_FMT) {
        send_err(b, "FMT", "invalid_command_format");
        return;
    }
    if (cmd.type == TB_CMD_HELLO) {
        send_ready(b);
        return;
    }
    if (cmd.type == TB_CMD_PLAN) {
        if (b->state != TB_STATE_IDLE && b->state != TB_STATE_ARMED &&
            b->state != TB_STATE_FAULT && b->state != TB_STATE_CONFIGURING) {
            send_err(b, "BUSY", "board_not_idle");
            return;
        }
        const char *code = NULL;
        const char *msg = NULL;
        if (cmd.plan.mode >= 4u) {
            if (!validate_common(&cmd.plan, &code, &msg)) {
                b->state = TB_STATE_IDLE;
                memset(&b->staging_plan, 0, sizeof(b->staging_plan));
                send_err(b, code, msg);
                return;
            }
            b->staging_plan = cmd.plan;
            b->staging_plan.cfg_mask = 0x01u;
            b->arm_ms = b->hal.now_ms ? b->hal.now_ms() : 0u;
            b->fault_pending = 0u;
            b->state = TB_STATE_CONFIGURING;
            char body[96];
            snprintf(body, sizeof(body), "CFGOK tok=%08X stage=PLAN", (unsigned)cmd.plan.tok);
            send_ctrl(b, body);
            return;
        }
        if (!validate_plan(&cmd.plan, &code, &msg)) {
            b->state = TB_STATE_IDLE;
            send_err(b, code, msg);
            return;
        }
        b->plan = cmd.plan;
        b->plan.cfg_crc = tb_plan_cfg_crc(&b->plan);
        b->arm_ms = b->hal.now_ms ? b->hal.now_ms() : 0u;
        b->fault_pending = 0u;
        b->state = TB_STATE_ARMED;
        send_armed(b);
        return;
    }
    if (cmd.type == TB_CMD_VEL) {
        if (b->state != TB_STATE_CONFIGURING || cmd.tok != b->staging_plan.tok) {
            send_err(b, "CFG_SEQ", "vel_without_matching_plan");
            return;
        }
        b->staging_plan.kp = cmd.plan.kp;
        b->staging_plan.ki = cmd.plan.ki;
        b->staging_plan.kd = cmd.plan.kd;
        b->staging_plan.alpha = cmd.plan.alpha;
        b->staging_plan.v_limit = cmd.plan.v_limit;
        b->staging_plan.v_slew = cmd.plan.v_slew;
        b->staging_plan.cfg_mask |= 0x02u;
        b->arm_ms = b->hal.now_ms ? b->hal.now_ms() : 0u;
        char body[96];
        snprintf(body, sizeof(body), "CFGOK tok=%08X stage=VEL", (unsigned)cmd.tok);
        send_ctrl(b, body);
        return;
    }
    if (cmd.type == TB_CMD_POS) {
        if (b->state != TB_STATE_CONFIGURING || cmd.tok != b->staging_plan.tok ||
            b->staging_plan.mode != 5u) {
            send_err(b, "CFG_SEQ", "pos_without_matching_plan");
            return;
        }
        b->staging_plan.pkp = cmd.plan.pkp;
        b->staging_plan.pki = cmd.plan.pki;
        b->staging_plan.pkd = cmd.plan.pkd;
        b->staging_plan.palpha = cmd.plan.palpha;
        b->staging_plan.vlim = cmd.plan.vlim;
        b->staging_plan.kvf = cmd.plan.kvf;
        b->staging_plan.k_theta = cmd.plan.k_theta;
        b->staging_plan.pos_target = cmd.plan.pos_target;
        b->staging_plan.amax_rpm_s = cmd.plan.amax_rpm_s;
        b->staging_plan.cfg_mask |= 0x04u;
        b->arm_ms = b->hal.now_ms ? b->hal.now_ms() : 0u;
        char body[96];
        snprintf(body, sizeof(body), "CFGOK tok=%08X stage=POS", (unsigned)cmd.tok);
        send_ctrl(b, body);
        return;
    }
    if (cmd.type == TB_CMD_COMMIT) {
        if (b->state != TB_STATE_CONFIGURING || cmd.tok != b->staging_plan.tok) {
            send_err(b, "CFG_SEQ", "commit_without_matching_plan");
            return;
        }
        uint8_t req_mask = (b->staging_plan.mode == 5u) ? 0x07u : 0x03u;
        if ((b->staging_plan.cfg_mask & req_mask) != req_mask) {
            b->state = TB_STATE_IDLE;
            memset(&b->staging_plan, 0, sizeof(b->staging_plan));
            send_err(b, "CFG_INCOMPLETE", "missing_vel_or_pos_section");
            return;
        }
        const char *code = NULL;
        const char *msg = NULL;
        if (!validate_plan(&b->staging_plan, &code, &msg)) {
            b->state = TB_STATE_IDLE;
            memset(&b->staging_plan, 0, sizeof(b->staging_plan));
            send_err(b, code, msg);
            return;
        }
        b->plan = b->staging_plan;
        b->plan.cfg_crc = tb_plan_cfg_crc(&b->plan);
        memset(&b->staging_plan, 0, sizeof(b->staging_plan));
        b->arm_ms = b->hal.now_ms ? b->hal.now_ms() : 0u;
        b->state = TB_STATE_ARMED;
        send_armed(b);
        return;
    }
    if (cmd.type == TB_CMD_START) {
        if (b->state != TB_STATE_ARMED) {
            send_err(b, "NOT_ARMED", "send_plan_before_start");
            return;
        }
        if (cmd.tok != b->plan.tok) {
            b->state = TB_STATE_IDLE;
            send_err(b, "TOK", "start_token_mismatch");
            return;
        }
        start_armed_run(b);
    }
}

void tb_bench_poll(TbBench *b)
{
    if (!b) return;

    /* 1. 急停事件上报 */
    if (b->estop_req) {
        b->estop_req = 0u;
        if (b->hal.apply_drive) b->hal.apply_drive(0.0f);
        b->state = TB_STATE_IDLE;
        memset(&b->staging_plan, 0, sizeof(b->staging_plan));
        char body[128];
        snprintf(body, sizeof(body), "STOPPED reason=%s", b->fault_msg[0] ? b->fault_msg : "ESTOP");
        send_ctrl(b, body);
    }

    /* 2. 硬保护故障上报 */
    if (b->fault_pending) {
        b->fault_pending = 0u;
        char body[160];
        snprintf(body, sizeof(body), "FAULT code=%s msg=%s", b->fault_code, b->fault_msg);
        send_ctrl(b, body);
    }

    /* 3. 消费 UART 接收环形缓冲区（超长行整行丢弃，绝不把截断残片当成新命令） */
    while (b->rx_tail != b->rx_head) {
        uint8_t ch = b->rx_ring[b->rx_tail];
        b->rx_tail = (uint16_t)((b->rx_tail + 1u) % TB_RX_RING_SIZE);
        if (ch == '\r') continue;
        if (ch == '\n') {
            if (!b->line_overflow) {
                b->line_buf[b->line_len] = '\0';
                if (b->line_len > 0u) {
                    handle_line(b, b->line_buf);
                }
            } else {
                send_ctrl(b, "ERR code=LINE_TOO_LONG msg=line_exceeds_buffer");
            }
            b->line_len = 0u;
            b->line_overflow = 0u;
        } else if (b->line_overflow) {
            continue;
        } else if (b->line_len + 1u < TB_LINE_MAX_LEN) {
            b->line_buf[b->line_len++] = (char)ch;
        } else {
            b->line_len = 0u;
            b->line_overflow = 1u;
        }
    }

    /* 4. 板端实体确认键启动（仅在 ARMED 态生效） */
    if (b->confirm_btn_req) {
        b->confirm_btn_req = 0u;
        if (b->state == TB_STATE_ARMED) {
            start_armed_run(b);
        }
    }

    /* 5. CONFIGURING / ARMED 超时自动撤防 */
    if ((b->state == TB_STATE_ARMED || b->state == TB_STATE_CONFIGURING) && b->hal.now_ms) {
        uint32_t now_ms = b->hal.now_ms();
        if ((uint32_t)(now_ms - b->arm_ms) >= TB_ARM_TIMEOUT_MS) {
            b->state = TB_STATE_IDLE;
            memset(&b->staging_plan, 0, sizeof(b->staging_plan));
            send_ctrl(b, "STOPPED reason=ARM_TIMEOUT");
        }
    }

    /* 6. 运行启动通知 */
    if (b->run_notify_pending) {
        if (!b->hal.uart_tx_ready || b->hal.uart_tx_ready()) {
            b->run_notify_pending = 0u;
            char body[64];
            snprintf(body, sizeof(body), "RUN tok=%08X", (unsigned)b->plan.tok);
            send_ctrl(b, body);
        }
    }

    /* 7. 激励结束后自动上传 BEGIN + 11 通道 FireWater 帧 + DONE */
    if (b->state == TB_STATE_UPLOADING) {
        if (b->upload_begin_pending) {
            if (!b->hal.uart_tx_ready || b->hal.uart_tx_ready()) {
                b->upload_begin_pending = 0u;
                char body[128];
                snprintf(body, sizeof(body),
                         "BEGIN tok=%08X mode=%u frames=%u period_us=%u",
                         (unsigned)b->plan.tok,
                         (unsigned)b->plan.mode,
                         (unsigned)b->recorded_frames,
                         (unsigned)TB_CTRL_PERIOD_US);
                send_ctrl(b, body);
            }
            return;
        }

        for (uint32_t c = 0u; c < TB_UPLOAD_LINES_PER_POLL && b->upload_idx < b->recorded_frames; ++c) {
            if (b->hal.uart_tx_ready && !b->hal.uart_tx_ready()) break;
            const TbLogFrame *f = &b->log[b->upload_idx];
            char line[192];
            int n = snprintf(line, sizeof(line),
                             "%u,%u,%.7g,%.7g,%.7g,%.7g,%u,%u,%.6g,%.6g,%u\n",
                             (unsigned)f->time_us,
                             (unsigned)b->upload_idx,
                             (double)f->drive,
                             (double)f->speed,
                             (double)f->target,
                             (double)f->raw_u,
                             (unsigned)f->dt_us,
                             (unsigned)f->reset,
                             (double)f->current_A,
                             (double)f->pos_deg,
                             (unsigned)f->mode);
            if (n > 0 && b->hal.uart_tx_send) {
                if (b->hal.uart_tx_send(line, (size_t)n) != 0) break;
            }
            b->upload_idx++;
        }

        if (b->upload_idx >= b->recorded_frames) {
            if (!b->hal.uart_tx_ready || b->hal.uart_tx_ready()) {
                char body[96];
                snprintf(body, sizeof(body),
                         "DONE tok=%08X frames=%u",
                         (unsigned)b->plan.tok,
                         (unsigned)b->recorded_frames);
                send_ctrl(b, body);
                b->state = TB_STATE_IDLE;
            }
        }
    }
}
