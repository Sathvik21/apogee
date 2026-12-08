#ifndef APOGEE_FLIGHT_H
#define APOGEE_FLIGHT_H

#include <stdint.h>
#include "kalman.h"
#include "telemetry.h"

typedef enum {
    FS_PAD = 0,
    FS_BOOST,
    FS_COAST,
    FS_DROGUE,   /* apogee detected, drogue deployed */
    FS_MAIN,     /* main deployed at MAIN_DEPLOY_ALT */
    FS_LANDED,
    FS_COUNT
} flight_state_t;

#define G0 9.80665f

/* tunables */
#ifdef BENCH_MODE
/* Bench demo only: relaxed thresholds so carrying the board up and down a
 * flight of stairs walks through every state. Not flight values. */
#define LAUNCH_ACCEL_THRESH   (1.2f * G0)  /* hand lifts only reach ~1.3 g   */
#define LAUNCH_CONFIRM_TICKS  3
#define BURNOUT_ACCEL_THRESH  (1.1f * G0) /* back to ~1 g once you hold it    */
#define BURNOUT_CONFIRM_TICKS 20
#define APOGEE_VEL_THRESH     (-0.2f)     /* clearly moving down              */
#define APOGEE_CONFIRM_TICKS  20
#define APOGEE_LOCKOUT_MS     1000
#define APOGEE_ALT_DROP       0.3f        /* filter alt must be this far below its peak */
#define APOGEE_MIN_ALT        3.0f        /* a hand lift is not a flight: must climb this high first */
#define PAD_BIAS_GATE         1.0f        /* m/s^2: don't learn hand bumps as sensor offset */
#define EJECT_BARO_BLANK_MS   0           /* no charges on the bench */
#define MAIN_DEPLOY_ALT       1.0f        /* m above the start point          */
#define LANDED_VEL_THRESH     0.3f
#else
#define LAUNCH_ACCEL_THRESH   (2.5f * G0) /* specific force to call liftoff   */
#define LAUNCH_CONFIRM_TICKS  5
#define BURNOUT_ACCEL_THRESH  (0.5f * G0) /* below this = motor out (coast)  */
#define BURNOUT_CONFIRM_TICKS 5
#define APOGEE_VEL_THRESH     0.0f
#define APOGEE_CONFIRM_TICKS  5
#define APOGEE_LOCKOUT_MS     3000        /* no deploy before T+3 s          */
#define APOGEE_ALT_DROP       0.0f        /* off in flight: v < 0 already implies past peak */
#define APOGEE_MIN_ALT        0.0f        /* off in flight */
#define PAD_BIAS_GATE         1e9f        /* off in flight: pad is bolted down */
#define EJECT_BARO_BLANK_MS   500         /* ignore baro after each ejection charge (pressure spike) */
#define MAIN_DEPLOY_ALT       150.0f      /* m AGL                           */
#define LANDED_VEL_THRESH     1.5f
#endif
#define LANDED_CONFIRM_TICKS  200         /* 2 s at 100 Hz                   */

/* Kalman tuning, from a bench test of the real sensors (MPU6050 + BMP390):
 *   baro noise measured ~0.25-0.36 m std  -> R = 0.1 m^2
 *   accel bias measured ~-0.54 m/s^2      -> Q raised to 1.0 so the filter
 *   leans on the baro instead of integrating an uncorrected bias. */
#define KF_Q_ACCEL            1.0f        /* (m/s^2)^2 */
#define KF_R_BARO             0.1f        /* m^2       */

/* Pad bias calibration: average the accelerometer while sitting on the pad
 * and subtract that offset in flight. */
#define PAD_BIAS_ALPHA        0.01f       /* EMA weight per tick (~1 s at 100 Hz) */
#define PAD_BIAS_SEED         100         /* first 1 s: straight average, no gate */

typedef struct {
    flight_state_t state;
    kalman_t kf;
    uint32_t t_ms;
    uint32_t launch_ms;
    uint32_t apogee_ms;
    uint32_t pyro_ms;         /* time of the last ejection event, for baro blanking */
    int      pyro_fired;
    uint32_t kf_resets;       /* times the filter had to restart from a non-finite state */
    float    apogee_alt;
    float    ground_alt;
    int      confirm;
    float    accel_bias;   /* pad-calibrated accel offset [m/s^2] */
    int      bias_ready;
    uint8_t  flags;
    uint16_t seq;
} flight_t;

/* sensor sample delivered each tick */
typedef struct {
    float accel_z;   /* vertical specific force [m/s^2], ~ +g at rest */
    float baro_alt;  /* pressure altitude [m] */
    int   baro_ok;
    int   imu_ok;
} sensors_t;

void flight_init(flight_t *fc, float ground_alt);
/* Advance one control tick. Returns 1 if a pyro event fired this tick. */
int  flight_step(flight_t *fc, const sensors_t *s, uint32_t dt_ms);
void flight_frame(const flight_t *fc, const sensors_t *s, tlm_frame_t *out);
const char *flight_state_name(flight_state_t s);

#endif
