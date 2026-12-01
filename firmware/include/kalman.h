#ifndef APOGEE_KALMAN_H
#define APOGEE_KALMAN_H

/* 2-state (altitude, vertical velocity) Kalman filter.
 * Predict step uses IMU vertical specific force as a control input;
 * update step fuses barometric altitude. */
typedef struct {
    float h, v;        /* state: altitude [m], velocity [m/s] */
    float P[2][2];     /* state covariance */
    float q_accel;     /* accel process noise variance [(m/s^2)^2] */
    float r_baro;      /* baro measurement noise variance [m^2] */
} kalman_t;

void kalman_init(kalman_t *kf, float h0, float q_accel, float r_baro);
void kalman_predict(kalman_t *kf, float accel_world, float dt);
void kalman_update(kalman_t *kf, float baro_alt);

#endif
