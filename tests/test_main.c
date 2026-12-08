/* Unit tests for the flight software. No framework, just asserts. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "flight.h"
#include "kalman.h"
#include "telemetry.h"

static int fails = 0, passes = 0;
#define CHECK(cond) do { if (cond) passes++; else { fails++; \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)

static void test_crc_known_vector(void)
{
    /* CRC-16/CCITT-FALSE check value */
    CHECK(crc16_ccitt((const uint8_t *)"123456789", 9) == 0x29B1);
}

static void test_roundtrip(void)
{
    tlm_frame_t in = { .seq = 513, .t_ms = 123456, .state = FS_COAST, .flags = 0x0C,
                       .alt_est = 321.5f, .vel_est = -4.25f, .accel_meas = 9.81f, .baro_alt = 320.0f };
    uint8_t buf[TLM_PACKET_LEN];
    CHECK(tlm_encode(&in, buf, sizeof buf) == TLM_PACKET_LEN);
    tlm_frame_t out;
    CHECK(tlm_decode(buf, sizeof buf, &out) == 0);
    CHECK(out.seq == 513 && out.t_ms == 123456 && out.state == FS_COAST && out.flags == 0x0C);
    CHECK(out.alt_est == 321.5f && out.vel_est == -4.25f);
}

static void test_corruption_rejected(void)
{
    tlm_frame_t in = { .seq = 1, .alt_est = 100.0f };
    uint8_t buf[TLM_PACKET_LEN];
    tlm_encode(&in, buf, sizeof buf);
    tlm_frame_t out;
    for (int byte = 2; byte < TLM_PACKET_LEN; byte++) {
        uint8_t copy[TLM_PACKET_LEN];
        memcpy(copy, buf, sizeof copy);
        copy[byte] ^= 0x10;
        CHECK(tlm_decode(copy, sizeof copy, &out) == -2);
    }
    buf[0] = 0x00;
    CHECK(tlm_decode(buf, sizeof buf, &out) == -1);
    CHECK(tlm_decode(buf, 10, &out) == -1);
}

static void test_kalman_tracks_constant_velocity(void)
{
    kalman_t kf;
    kalman_init(&kf, 0.0f, 0.25f, 1.0f);
    float h = 0.0f;
    for (int i = 0; i < 1000; i++) {      /* 10 s at 100 Hz, 20 m/s climb */
        h += 20.0f * 0.01f;
        kalman_predict(&kf, 0.0f, 0.01f);
        kalman_update(&kf, h);
    }
    CHECK(fabsf(kf.h - h) < 0.5f);
    CHECK(fabsf(kf.v - 20.0f) < 0.5f);
}

static void test_no_launch_on_pad_noise(void)
{
    flight_t fc;
    flight_init(&fc, 0.0f);
    sensors_t s = { .accel_z = G0, .baro_alt = 0.0f, .baro_ok = 1, .imu_ok = 1 };
    for (int i = 0; i < 6000; i++) {
        s.accel_z = G0 + ((i % 7) - 3) * 0.5f;  /* jitter */
        flight_step(&fc, &s, 10);
    }
    CHECK(fc.state == FS_PAD);
}

static void test_single_spike_does_not_launch(void)
{
    flight_t fc;
    flight_init(&fc, 0.0f);
    sensors_t s = { .accel_z = G0, .baro_ok = 1, .imu_ok = 1 };
    for (int i = 0; i < 300; i++) {
        s.accel_z = (i == 200 || i == 201) ? 5 * G0 : G0;  /* bumped rail, after arming */
        flight_step(&fc, &s, 10);
    }
    CHECK(fc.state == FS_PAD);
}

static void test_apogee_lockout(void)
{
    /* launch, then immediately report descending: deploy must wait for lockout */
    flight_t fc;
    flight_init(&fc, 0.0f);
    sensors_t s = { .accel_z = G0, .baro_alt = 0.0f, .baro_ok = 1, .imu_ok = 1 };
    for (int i = 0; i < PAD_BIAS_SEED; i++) flight_step(&fc, &s, 10);  /* calibrate on the pad */
    s.accel_z = 4 * G0;
    for (int i = 0; i < LAUNCH_CONFIRM_TICKS; i++) flight_step(&fc, &s, 10);
    CHECK(fc.state == FS_BOOST);
    s.accel_z = 0.0f;
    for (int i = 0; i < BURNOUT_CONFIRM_TICKS; i++) flight_step(&fc, &s, 10);
    CHECK(fc.state == FS_COAST);
    uint32_t t_coast = fc.t_ms;
    int fired_at = -1;
    for (int i = 0; i < 1000 && fired_at < 0; i++)
        if (flight_step(&fc, &s, 10)) fired_at = (int)fc.t_ms;
    CHECK(fired_at >= (int)(fc.launch_ms + APOGEE_LOCKOUT_MS));
    CHECK((uint32_t)fired_at > t_coast);
}

static void test_pad_bias_calibration(void)
{
    /* MPU6050 bench test showed a ~-0.54 m/s^2 offset; the pad average
     * should learn it before launch */
    flight_t fc;
    flight_init(&fc, 0.0f);
    sensors_t s = { .accel_z = G0 - 0.54f, .baro_ok = 1, .imu_ok = 1 };
    for (int i = 0; i < 1000; i++) flight_step(&fc, &s, 10);   /* 10 s on the pad */
    CHECK(fc.state == FS_PAD);
    CHECK(fabsf(fc.accel_bias - (-0.54f)) < 0.01f);
}

static void test_ejection_spike_blanked(void)
{
    /* right after the drogue charge the baro reads falsely low; the filter
     * must not follow it. Compare against an identical run with no spike. */
    flight_t a, b;
    flight_init(&a, 0.0f);
    sensors_t s = { .accel_z = G0, .baro_alt = 0.0f, .baro_ok = 1, .imu_ok = 1 };
    for (int i = 0; i < PAD_BIAS_SEED; i++) flight_step(&a, &s, 10);
    s.accel_z = 4 * G0;
    for (int i = 0; i < LAUNCH_CONFIRM_TICKS; i++) flight_step(&a, &s, 10);
    s.accel_z = 0.0f;
    for (int i = 0; i < 2000 && a.state != FS_DROGUE; i++) {
        s.baro_alt = a.kf.h;       /* baro agrees with the estimate */
        flight_step(&a, &s, 10);
    }
    CHECK(a.state == FS_DROGUE);
    b = a;
    sensors_t sa = s, sb = s;
    sa.accel_z = sb.accel_z = G0;  /* steady descent under drogue */
    for (int i = 0; i < 30; i++) {
        sa.baro_alt = a.kf.h;
        sb.baro_alt = b.kf.h - 40.0f;  /* 40 m spike for 300 ms */
        flight_step(&a, &sa, 10);
        flight_step(&b, &sb, 10);
    }
    CHECK(fabsf(a.kf.h - b.kf.h) < 0.5f);
}

static void test_nan_never_poisons_filter(void)
{
    /* a glitched I2C read can produce a NaN altitude; the filter must ignore
     * it, and must recover if its own state ever goes non-finite */
    flight_t fc;
    flight_init(&fc, 0.0f);
    sensors_t s = { .accel_z = G0, .baro_alt = 2.0f, .baro_ok = 1, .imu_ok = 1 };
    for (int i = 0; i < 100; i++) flight_step(&fc, &s, 10);
    s.baro_alt = NAN;
    s.accel_z = NAN;
    for (int i = 0; i < 10; i++) flight_step(&fc, &s, 10);
    CHECK(isfinite(fc.kf.h) && isfinite(fc.kf.v));
    fc.kf.h = NAN;                      /* force a poisoned state */
    s.baro_alt = 2.0f; s.accel_z = G0;
    flight_step(&fc, &s, 10);
    CHECK(isfinite(fc.kf.h) && fabsf(fc.kf.h - 2.0f) < 0.5f && fc.kf_resets == 1);
}

static void test_no_launch_before_calibration(void)
{
    /* a lift in the first second (before the offset is learned) must not
     * launch; the same lift afterwards must */
    flight_t fc;
    flight_init(&fc, 0.0f);
    sensors_t s = { .accel_z = 4 * G0, .baro_alt = 0.0f, .baro_ok = 1, .imu_ok = 1 };
    for (int i = 0; i < 20; i++) flight_step(&fc, &s, 10);
    CHECK(fc.state == FS_PAD);
    s.accel_z = G0;
    for (int i = 0; i < PAD_BIAS_SEED; i++) flight_step(&fc, &s, 10);
    s.accel_z = 4 * G0;
    for (int i = 0; i < LAUNCH_CONFIRM_TICKS; i++) flight_step(&fc, &s, 10);
    CHECK(fc.state == FS_BOOST);
}

int main(void)
{
    test_crc_known_vector();
    test_roundtrip();
    test_corruption_rejected();
    test_kalman_tracks_constant_velocity();
    test_no_launch_on_pad_noise();
    test_single_spike_does_not_launch();
    test_apogee_lockout();
    test_pad_bias_calibration();
    test_ejection_spike_blanked();
    test_nan_never_poisons_filter();
    test_no_launch_before_calibration();
    printf("%d passed, %d failed\n", passes, fails);
    return fails ? 1 : 0;
}
