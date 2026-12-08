#include "vehicle.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* roughly a 1.5 kg rocket on an H motor */
#define DRY_MASS    1.35   /* kg */
#define PROP_MASS   0.15
#define THRUST_NOM  90.0   /* N, flat thrust curve, ±5% per seed */
#define BURN_TIME   1.6    /* s */
#define BODY_CDA    0.0028 /* Cd*A, m^2 */
#define DROGUE_CDA  0.15
#define MAIN_CDA    1.10
#define RHO         1.20   /* kg/m^3 */

#define BARO_SIGMA  0.3    /* m, measured on BMP390 bench test */
#define ACCEL_SIGMA 0.4    /* m/s^2 */

double vehicle_rand(vehicle_t *r)
{
    r->rng ^= r->rng << 13; r->rng ^= r->rng >> 7; r->rng ^= r->rng << 17;
    return (r->rng >> 11) * (1.0 / 9007199254740992.0);
}

static double gauss(vehicle_t *r, double sigma)
{
    double u1 = vehicle_rand(r), u2 = vehicle_rand(r);
    if (u1 < 1e-12) u1 = 1e-12;
    return sigma * sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

void vehicle_init(vehicle_t *r, uint64_t seed)
{
    *r = (vehicle_t){0};
    r->rng = 0x9E3779B97F4A7C15ULL ^ (seed * 0x2545F4914F6CDD1DULL);
    if (!r->rng) r->rng = 1;
    r->thrust_n = THRUST_NOM * (1.0 + gauss(r, 0.05));
    r->accel_bias = gauss(r, 0.55);   /* measured MPU6050 offset ~0.54 m/s^2 */
}

void vehicle_step(vehicle_t *r, double dt)
{
    if (r->landed) { r->a_specific = G0; r->t += dt; return; }

    int burning = (r->t >= VEH_IGNITION_T && r->t < VEH_IGNITION_T + BURN_TIME);
    double burned = r->t < VEH_IGNITION_T ? 0.0 : fmin((r->t - VEH_IGNITION_T) / BURN_TIME, 1.0);
    double m = DRY_MASS + PROP_MASS * (1.0 - burned);
    double thrust = burning ? r->thrust_n : 0.0;

    double cda = BODY_CDA + (r->drogue ? DROGUE_CDA : 0.0) + (r->main ? MAIN_CDA : 0.0);
    double drag = 0.5 * RHO * cda * r->v * fabs(r->v);   /* opposes velocity */
    double a = (thrust - drag) / m - G0;

    /* on the ground: normal force cancels gravity */
    if (r->h <= 0.0 && a < 0.0 && r->v <= 0.0) {
        a = 0.0;
        r->v = 0.0;
        if (r->t > VEH_IGNITION_T + BURN_TIME) r->landed = 1;
    }

    r->a_specific = a + G0;  /* what an accelerometer reads */
    r->v += a * dt;
    r->h += r->v * dt;
    if (r->h < 0.0) { r->h = 0.0; if (r->v < 0) r->v = 0.0; }
    r->t += dt;
}

void vehicle_sense(vehicle_t *r, sensors_t *s)
{
    s->accel_z  = (float)(r->a_specific + r->accel_bias + gauss(r, ACCEL_SIGMA));
    s->baro_alt = (float)(VEH_PAD_ALT_MSL + r->h + gauss(r, BARO_SIGMA));
    s->baro_ok  = 1;
    s->imu_ok   = 1;
}

void vehicle_deploy(vehicle_t *r, flight_state_t state)
{
    if (state == FS_DROGUE) r->drogue = 1;
    if (state == FS_MAIN)   r->main = 1;
}
