#ifndef APOGEE_VEHICLE_H
#define APOGEE_VEHICLE_H

/* 1-D rocket physics + sensor models. Shared by the host SIL simulator
 * and the ESP32 build, which injects these synthetic sensor readings in
 * place of real IMU/baro drivers. */

#include <stdint.h>
#include "flight.h"

#define VEH_PAD_ALT_MSL 187.0   /* m, West Lafayette */
#define VEH_IGNITION_T  2.0     /* s after power-on */

typedef struct {
    double t, h, v, a_specific;
    double thrust_n, accel_bias;
    int drogue, main, landed;
    uint64_t rng;
} vehicle_t;

void   vehicle_init(vehicle_t *r, uint64_t seed);
void   vehicle_step(vehicle_t *r, double dt);
void   vehicle_sense(vehicle_t *r, sensors_t *out);
/* tell the model a pyro channel fired */
void   vehicle_deploy(vehicle_t *r, flight_state_t state);
double vehicle_rand(vehicle_t *r);

#endif
