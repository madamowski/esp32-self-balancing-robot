/* balance.c - see balance.h. Pure C99, no hardware access, no allocation. */
#include "balance.h"

#include <math.h>
#include <string.h>

#define DEG2RAD 0.017453292519943295f
#define RAD2DEG 57.29577951308232f

/* While not balancing (robot held by hand / lying down) the filter trusts the
   accelerometer more, so the estimate is right by the time you try to arm. */
#define FILTER_TAU_IDLE 0.2f

static float clampf(float v, float lim) {
    if (v > lim) return lim;
    if (v < -lim) return -lim;
    return v;
}

void bal_default_params(bal_params_t *p) {
    memset(p, 0, sizeof(*p));
    p->dt = 0.002f;          /* 500 Hz, one step per IMU sample */
    p->speed_div = 5;        /* 100 Hz */
    p->pos_div = 25;         /* 20 Hz */

    p->filter_tau = 2.0f;

    p->kp = 30.0f;
    p->ki = 30.0f;
    p->kd = 0.6f;
    p->angle_i_max = 30.0f;
    p->theta_trim = 0.0f;
    p->theta_max = 8.0f;
    p->u_max = 100.0f;

    p->kv = 20.0f;
    p->kvi = 10.0f;
    p->speed_i_max = 6.0f;
    p->speed_window = 0.2f;
    p->windup_hold_v = 0.2f;

    p->kx = 1.5f;
    p->hold_v_max = 0.10f;

    p->kh = 2.0f;
    p->steer_max = 30.0f;
    p->drive_v_max = 0.35f;
    p->drive_accel = 0.5f;
    p->turn_rate_max = 75.0f;

    p->wheel_radius = 0.0335f;  /* 67 mm wheel */
    p->track_width = 0.209f;
    p->counts_per_rev = 1320.0f;/* JGB37-520 30:1, 11 PPR hall, x4 decoding */

    p->arm_angle = 5.0f;
    p->arm_time = 0.2f;
    p->tilt_cutoff = 25.0f;
}

void bal_init(bal_state_t *s) { memset(s, 0, sizeof(*s)); }

static void reset_loops(bal_state_t *s, const bal_params_t *p, const bal_input_t *in) {
    s->angle_i = 0.0f;
    s->speed_i = 0.0f;
    s->theta_target = p->theta_trim;
    s->v_target = 0.0f;
    s->v_ref = 0.0f;
    s->x = 0.0f;
    s->v = 0.0f;
    s->x_home = 0.0f;
    s->heading = 0.0f;
    s->heading_target = 0.0f;
    s->driving = 0;
    s->pos_saturated = 0;
    s->enc0_left = in->enc_left;
    s->enc0_right = in->enc_right;
    s->hist_idx = 0;
    s->hist_count = 0;
    s->tick = 0;
}

void bal_step(bal_state_t *s, const bal_params_t *p, const bal_input_t *in, bal_output_t *out) {
    const float dt = p->dt;

    /* ---- 1. Sensor fusion: complementary filter ------------------------ */
    float pitch_acc = atan2f(-in->acc_fwd, in->acc_up) * RAD2DEG;
    if (!s->initialized) {
        s->pitch = pitch_acc;
        s->initialized = 1;
    }
    float tau = (s->mode == BAL_MODE_BALANCE) ? p->filter_tau : FILTER_TAU_IDLE;
    float k = dt / (tau + dt);
    s->pitch = (1.0f - k) * (s->pitch + in->gyro_pitch * dt) + k * pitch_acc;

    /* ---- 2. Odometry ---------------------------------------------------- */
    /* Encoders measure wheel rotation relative to the body; adding the body
       pitch gives rotation relative to the ground, i.e. true rolling. */
    float m_per_count = 2.0f * 3.14159265f * p->wheel_radius / p->counts_per_rev;
    float wl = (float)(in->enc_left - s->enc0_left) * m_per_count;
    float wr = (float)(in->enc_right - s->enc0_right) * m_per_count;
    s->x = 0.5f * (wl + wr) + p->wheel_radius * s->pitch * DEG2RAD;
    s->heading = (wr - wl) / p->track_width * RAD2DEG;

    /* ---- 3. Mode machine ------------------------------------------------ */
    if (in->disarm) s->mode = BAL_MODE_IDLE;

    switch (s->mode) {
    case BAL_MODE_IDLE:
    case BAL_MODE_FALLEN:
        if (in->arm) {
            s->mode = BAL_MODE_ARMING;
            s->arm_timer = 0.0f;
        }
        break;
    case BAL_MODE_ARMING:
        if (fabsf(s->pitch - p->theta_trim) < p->arm_angle)
            s->arm_timer += dt;
        else
            s->arm_timer = 0.0f;
        if (s->arm_timer >= p->arm_time) {
            reset_loops(s, p, in);
            s->x = 0.0f;
            s->heading = 0.0f;
            s->mode = BAL_MODE_BALANCE;
        }
        break;
    case BAL_MODE_BALANCE:
        if (fabsf(s->pitch) > p->tilt_cutoff) s->mode = BAL_MODE_FALLEN;
        break;
    default:
        s->mode = BAL_MODE_IDLE;
    }

    float u_left = 0.0f, u_right = 0.0f;

    if (s->mode == BAL_MODE_BALANCE) {
        s->tick++;

        /* ---- 4. Position loop (20 Hz) ----------------------------------- */
        if (s->tick % (uint32_t)p->pos_div == 0) {
            if (s->driving) {
                s->x_home = s->x; /* home follows the robot while driving */
                s->v_target = s->v_ref;
                s->pos_saturated = 0;
            } else {
                float vt = p->kx * (s->x_home - s->x);
                s->pos_saturated = fabsf(vt) >= p->hold_v_max;
                s->v_target = clampf(vt, p->hold_v_max);
            }
        }

        /* ---- 5. Speed loop (100 Hz) ------------------------------------- */
        if (s->tick % (uint32_t)p->speed_div == 0) {
            float dts = dt * (float)p->speed_div;

            /* drive command, ramped */
            float vcmd = clampf(in->drive_v, p->drive_v_max);
            float dv = clampf(vcmd - s->v_ref, p->drive_accel * dts);
            s->v_ref += dv;
            s->driving = (fabsf(vcmd) > 1e-3f) || (fabsf(s->v_ref) > 1e-3f);
            if (s->driving) s->v_target = s->v_ref;

            /* speed = slope of position over speed_window */
            int n = (int)(p->speed_window / dts + 0.5f);
            if (n < 1) n = 1;
            if (n > BAL_HIST - 1) n = BAL_HIST - 1;
            s->x_hist[s->hist_idx] = s->x;
            if (s->hist_count < BAL_HIST) s->hist_count++;
            int m = (s->hist_count - 1 < n) ? s->hist_count - 1 : n;
            if (m > 0) {
                int j = (s->hist_idx - m + BAL_HIST) % BAL_HIST;
                s->v = (s->x - s->x_hist[j]) / ((float)m * dts);
            }
            s->hist_idx = (s->hist_idx + 1) % BAL_HIST;

            float ev = s->v_target - s->v;
            /* anti-windup: hold the integral while the position loop asks for
               full speed and the robot is still moving away from home */
            int moving_away = (s->x_home - s->x) * s->v < 0.0f && fabsf(s->v) > p->windup_hold_v;
            if (!(s->pos_saturated && moving_away))
                s->speed_i = clampf(s->speed_i + p->kvi * ev * dts, p->speed_i_max);
            s->theta_target = p->theta_trim + clampf(p->kv * ev + s->speed_i, p->theta_max);
        }

        /* ---- 6. Angle loop (500 Hz) ------------------------------------- */
        float e = s->pitch - s->theta_target;
        s->angle_i = clampf(s->angle_i + p->ki * e * dt, p->angle_i_max);
        float u = p->kp * e + s->angle_i + p->kd * in->gyro_pitch;

        /* ---- 7. Heading loop -------------------------------------------- */
        s->heading_target += clampf(in->drive_turn, p->turn_rate_max) * dt;
        float steer = clampf(p->kh * (s->heading_target - s->heading), p->steer_max);

        u_left = clampf(u - steer, p->u_max);
        u_right = clampf(u + steer, p->u_max);
    }

    out->motor_left = u_left;
    out->motor_right = u_right;
    out->mode = s->mode;
    out->pitch = s->pitch;
    out->pitch_acc = pitch_acc;
    out->x = s->x;
    out->v = s->v;
    out->heading = s->heading;
    out->theta_target = s->theta_target;
    out->v_target = s->v_target;
    out->x_home = s->x_home;
}

int32_t bal_sizeof_params(void) { return (int32_t)sizeof(bal_params_t); }
int32_t bal_sizeof_input(void) { return (int32_t)sizeof(bal_input_t); }
int32_t bal_sizeof_output(void) { return (int32_t)sizeof(bal_output_t); }
int32_t bal_sizeof_state(void) { return (int32_t)sizeof(bal_state_t); }
