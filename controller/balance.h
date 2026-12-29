/*
 * balance.h - hardware-independent balancing controller.
 *
 * The SAME file is compiled into the ESP32 firmware (PlatformIO) and into a
 * shared library that the MuJoCo simulator calls through ctypes. What you tune
 * in simulation is exactly what runs on the robot.
 *
 * Structure (after build-mode-ak.com's ESP32 robot):
 *   complementary filter            -> pitch estimate          every step (500 Hz)
 *   angle PID   (pitch -> motor %)                             every step (500 Hz)
 *   speed PI    (speed -> pitch target)                        every speed_div steps (100 Hz)
 *   position P  (position -> speed target)                     every pos_div steps (20 Hz)
 *   heading P   (encoder difference -> left/right split)       every step
 *
 * Conventions (robot frame): +x forward, +y left, +z up.
 *   pitch > 0      = leaning forward
 *   motor % > 0    = wheel drives the robot forward
 *   encoder counts increase when the wheel rolls forward
 *   turn > 0       = turn left (counter-clockwise seen from above)
 * Units: degrees, deg/s, metres, m/s, motor command in percent (-100..100).
 *
 * If you change any struct below, also update sim/balance_ffi.py.
 */
#ifndef BALANCE_H
#define BALANCE_H

#include <stdint.h>

#if defined(_WIN32) && defined(BAL_BUILD_DLL)
#define BAL_API __declspec(dllexport)
#else
#define BAL_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

enum {
    BAL_MODE_IDLE = 0,    /* motors off, waiting for an arm request            */
    BAL_MODE_ARMING = 1,  /* motors off, waiting to be held upright arm_time s */
    BAL_MODE_BALANCE = 2, /* closed loop                                       */
    BAL_MODE_FALLEN = 3   /* tilt cutoff tripped, motors off until re-armed    */
};

typedef struct {
    float dt;            /* s, control period                                  */
    int32_t speed_div;   /* speed loop runs every speed_div steps              */
    int32_t pos_div;     /* position loop runs every pos_div steps             */

    float filter_tau;    /* s, complementary filter time constant              */

    float kp;            /* angle loop, % per deg                              */
    float ki;            /* angle loop, % per (deg*s)                          */
    float kd;            /* angle loop, % per (deg/s), uses the gyro rate      */
    float angle_i_max;   /* %, clamp on angle integral                         */
    float theta_trim;    /* deg, pitch at which the robot balances             */
    float theta_max;     /* deg, clamp on pitch target from the speed loop     */
    float u_max;         /* %, motor command limit                             */

    float kv;            /* speed loop, deg per (m/s)                          */
    float kvi;           /* speed loop, deg per m  (integral of speed error)   */
    float speed_i_max;   /* deg, clamp on speed integral                       */
    float speed_window;  /* s, speed averaging window                          */
    float windup_hold_v; /* m/s, speed integral is frozen while the position
                            loop is saturated and the robot moves away from
                            home faster than this                              */

    float kx;            /* position loop, (m/s) per m                         */
    float hold_v_max;    /* m/s, speed cap while returning home                */

    float kh;            /* heading loop, % per deg                            */
    float steer_max;     /* %, clamp on heading correction                     */
    float drive_v_max;   /* m/s, cap on driving speed command                  */
    float drive_accel;   /* m/s^2, ramp on driving speed command               */
    float turn_rate_max; /* deg/s, cap on turn rate command                    */

    float wheel_radius;  /* m                                                  */
    float track_width;   /* m, distance between wheel contact points           */
    float counts_per_rev;/* encoder counts per wheel revolution                */

    float arm_angle;     /* deg, must be within this of theta_trim to arm      */
    float arm_time;      /* s, ...for this long                                */
    float tilt_cutoff;   /* deg, motors off beyond this                        */
} bal_params_t;

typedef struct {
    float gyro_pitch;    /* deg/s, + = pitching forward                        */
    float acc_fwd;       /* accelerometer along robot +x (any unit, e.g. g)    */
    float acc_up;        /* accelerometer along robot +z (same unit)           */
    int32_t enc_left;    /* counts, + = rolling forward                        */
    int32_t enc_right;
    float drive_v;       /* m/s, requested driving speed (0 = hold position)   */
    float drive_turn;    /* deg/s, requested turn rate (+ = left)              */
    int32_t arm;         /* 1 = arm request this step                          */
    int32_t disarm;      /* 1 = disarm request this step                       */
} bal_input_t;

typedef struct {
    float motor_left;    /* %, -100..100                                       */
    float motor_right;
    int32_t mode;        /* BAL_MODE_*                                         */
    /* telemetry */
    float pitch;         /* deg, filtered                                      */
    float pitch_acc;     /* deg, accelerometer-only                            */
    float x;             /* m, distance travelled since arming                 */
    float v;             /* m/s, averaged speed                                */
    float heading;       /* deg, from encoders                                 */
    float theta_target;  /* deg, from speed loop                               */
    float v_target;      /* m/s, from position loop / drive command            */
    float x_home;        /* m                                                  */
} bal_output_t;

#define BAL_HIST 64

typedef struct {
    int32_t mode;
    int32_t initialized;
    uint32_t tick;
    float pitch;
    float x, v;
    float heading;
    float angle_i, speed_i;
    float theta_target, v_target, v_ref;
    float x_home, heading_target;
    float arm_timer;
    int32_t driving;
    int32_t pos_saturated;
    int32_t enc0_left, enc0_right;
    float x_hist[BAL_HIST];
    int32_t hist_idx, hist_count;
} bal_state_t;

BAL_API void bal_default_params(bal_params_t *p);
BAL_API void bal_init(bal_state_t *s);
BAL_API void bal_step(bal_state_t *s, const bal_params_t *p,
                      const bal_input_t *in, bal_output_t *out);

/* Struct sizes, so the Python side can check its mirror of the structs. */
BAL_API int32_t bal_sizeof_params(void);
BAL_API int32_t bal_sizeof_input(void);
BAL_API int32_t bal_sizeof_output(void);
BAL_API int32_t bal_sizeof_state(void);

#ifdef __cplusplus
}
#endif

#endif /* BALANCE_H */
