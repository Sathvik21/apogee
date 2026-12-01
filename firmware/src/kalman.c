#include "kalman.h"

void kalman_init(kalman_t *kf, float h0, float q_accel, float r_baro)
{
    kf->h = h0;
    kf->v = 0.0f;
    kf->P[0][0] = 1.0f; kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f; kf->P[1][1] = 1.0f;
    kf->q_accel = q_accel;
    kf->r_baro = r_baro;
}

void kalman_predict(kalman_t *kf, float a, float dt)
{
    /* x = F x + B u, F = [1 dt; 0 1], B = [dt^2/2; dt] */
    kf->h += kf->v * dt + 0.5f * a * dt * dt;
    kf->v += a * dt;

    /* P = F P F^T + Q, Q from white accel noise through B */
    float p00 = kf->P[0][0], p01 = kf->P[0][1];
    float p10 = kf->P[1][0], p11 = kf->P[1][1];
    float dt2 = dt * dt, dt3 = dt2 * dt, dt4 = dt3 * dt;
    float q = kf->q_accel;

    kf->P[0][0] = p00 + dt * (p10 + p01) + dt2 * p11 + 0.25f * dt4 * q;
    kf->P[0][1] = p01 + dt * p11 + 0.5f * dt3 * q;
    kf->P[1][0] = p10 + dt * p11 + 0.5f * dt3 * q;
    kf->P[1][1] = p11 + dt2 * q;
}

void kalman_update(kalman_t *kf, float z)
{
    /* H = [1 0] */
    float s = kf->P[0][0] + kf->r_baro;
    float k0 = kf->P[0][0] / s;
    float k1 = kf->P[1][0] / s;
    float y = z - kf->h;

    kf->h += k0 * y;
    kf->v += k1 * y;

    float p00 = kf->P[0][0], p01 = kf->P[0][1];
    kf->P[0][0] -= k0 * p00;
    kf->P[0][1] -= k0 * p01;
    kf->P[1][0] -= k1 * p00;
    kf->P[1][1] -= k1 * p01;
}
