#include <math.h>
#include "flight.h"

static const char *NAMES[FS_COUNT] = { "PAD", "BOOST", "COAST", "DROGUE", "MAIN", "LANDED" };

const char *flight_state_name(flight_state_t s)
{
    return (s >= 0 && s < FS_COUNT) ? NAMES[s] : "?";
}

void flight_init(flight_t *fc, float ground_alt)
{
    fc->state = FS_PAD;
    fc->t_ms = 0;
    fc->launch_ms = 0;
    fc->apogee_ms = 0;
    fc->pyro_ms = 0;
    fc->pyro_fired = 0;
    fc->kf_resets = 0;
    fc->apogee_alt = 0.0f;
    fc->ground_alt = ground_alt;
    fc->confirm = 0;
    fc->flags = 0;
    fc->seq = 0;
    fc->accel_bias = 0.0f;
    fc->bias_ready = 0;
    kalman_init(&fc->kf, 0.0f, KF_Q_ACCEL, KF_R_BARO);
}

static void transition(flight_t *fc, flight_state_t next)
{
    fc->state = next;
    fc->confirm = 0;
}

/* count consecutive ticks a condition holds */
static int confirmed(flight_t *fc, int cond, int need)
{
    fc->confirm = cond ? fc->confirm + 1 : 0;
    return fc->confirm >= need;
}

int flight_step(flight_t *fc, const sensors_t *s, uint32_t dt_ms)
{
    float dt = dt_ms / 1000.0f;
    int fired = 0;
    fc->t_ms += dt_ms;

    /* never let a garbage reading into the filter: one NaN poisons the
     * state and covariance for good */
    sensors_t clean = *s;
    if (!isfinite(clean.accel_z)) clean.imu_ok = 0;
    if (!isfinite(clean.baro_alt)) clean.baro_ok = 0;
    s = &clean;

    /* pad bias calibration: at rest the accel should read exactly +1 g,
     * so anything else is sensor offset. Track it with a slow average while
     * idle on the pad (not while a launch is being confirmed). */
    if (fc->state == FS_PAD && s->imu_ok && fc->confirm == 0) {
        float err = s->accel_z - G0;
        if (fc->bias_ready < PAD_BIAS_SEED) {   /* seed: plain mean of the first samples */
            fc->bias_ready++;
            fc->accel_bias += (err - fc->accel_bias) / (float)fc->bias_ready;
        } else if (fabsf(err - fc->accel_bias) < PAD_BIAS_GATE)  /* then skip bumps and lifts */
            fc->accel_bias += PAD_BIAS_ALPHA * (err - fc->accel_bias);
    }

    /* estimator: world-frame accel = specific force - g - bias. On the pad
     * we skip the IMU input so any leftover bias can't integrate into drift. */
    if (s->imu_ok && fc->state != FS_PAD && fc->state != FS_LANDED)
        kalman_predict(&fc->kf, s->accel_z - G0 - fc->accel_bias, dt);
    else
        kalman_predict(&fc->kf, 0.0f, dt);
    /* an ejection charge pressurizes the av bay for a moment, so the baro
     * reads falsely low; coast on the IMU through that window */
    int blanked = fc->pyro_fired && fc->t_ms - fc->pyro_ms < EJECT_BARO_BLANK_MS;
    if (s->baro_ok && !blanked)
        kalman_update(&fc->kf, s->baro_alt - fc->ground_alt);

    /* last line of defense: if the estimate ever goes non-finite, restart
     * the filter from the barometer instead of flying blind forever */
    if (!isfinite(fc->kf.h) || !isfinite(fc->kf.v) ||
        !isfinite(fc->kf.P[0][0]) || !isfinite(fc->kf.P[1][1])) {
        kalman_init(&fc->kf, s->baro_ok ? s->baro_alt - fc->ground_alt : 0.0f,
                    KF_Q_ACCEL, KF_R_BARO);
        fc->kf_resets++;
    }

    float h = fc->kf.h, v = fc->kf.v;

    switch (fc->state) {
    case FS_PAD:
        /* don't arm launch detection until the pad calibration has a full
         * second of data: launching on an unlearned offset means flying the
         * whole mission with a velocity drift */
        if (fc->bias_ready < PAD_BIAS_SEED) break;
        if (s->imu_ok && confirmed(fc, s->accel_z > LAUNCH_ACCEL_THRESH, LAUNCH_CONFIRM_TICKS)) {
            fc->launch_ms = fc->t_ms;
            transition(fc, FS_BOOST);
        }
        break;
    case FS_BOOST:
        if (confirmed(fc, s->accel_z < BURNOUT_ACCEL_THRESH, BURNOUT_CONFIRM_TICKS))
            transition(fc, FS_COAST);
        break;
    case FS_COAST:
        if (h > fc->apogee_alt) fc->apogee_alt = h;
        if (fc->t_ms - fc->launch_ms >= APOGEE_LOCKOUT_MS &&
            fc->apogee_alt >= APOGEE_MIN_ALT &&
            confirmed(fc, v < APOGEE_VEL_THRESH &&
                          h <= fc->apogee_alt - APOGEE_ALT_DROP,  /* altitude agrees */
                      APOGEE_CONFIRM_TICKS)) {
            fc->apogee_ms = fc->t_ms;
            fc->flags |= TLM_FLAG_DROGUE;
            fc->pyro_ms = fc->t_ms; fc->pyro_fired = 1;
            fired = 1;
            transition(fc, FS_DROGUE);
        }
        break;
    case FS_DROGUE:
        if (confirmed(fc, h < MAIN_DEPLOY_ALT, 3)) {
            fc->flags |= TLM_FLAG_MAIN;
            fc->pyro_ms = fc->t_ms; fc->pyro_fired = 1;
            fired = 1;
            transition(fc, FS_MAIN);
        }
        break;
    case FS_MAIN: {
        float speed = v < 0 ? -v : v;
        if (confirmed(fc, speed < LANDED_VEL_THRESH, LANDED_CONFIRM_TICKS))
            transition(fc, FS_LANDED);
        break;
    }
    default:
        break;
    }

    fc->flags = (uint8_t)((fc->flags & (TLM_FLAG_DROGUE | TLM_FLAG_MAIN)) |
                          (s->baro_ok ? TLM_FLAG_BARO_OK : 0) |
                          (s->imu_ok ? TLM_FLAG_IMU_OK : 0));
    return fired;
}

void flight_frame(const flight_t *fc, const sensors_t *s, tlm_frame_t *out)
{
    out->seq = fc->seq;
    out->t_ms = fc->t_ms;
    out->state = (uint8_t)fc->state;
    out->flags = fc->flags;
    out->alt_est = fc->kf.h;
    out->vel_est = fc->kf.v;
    out->accel_meas = s->accel_z;
    out->baro_alt = s->baro_alt - fc->ground_alt;
}
