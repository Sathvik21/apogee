/* ESP32 flight computer.
 *
 * 100 Hz control loop driven off esp_timer. Each tick:
 *   read sensors -> Kalman update -> state machine -> pyro outputs
 * and every 5th tick a 28-byte telemetry frame goes out (20 Hz).
 *
 * Two builds:
 *   esp32dev  - sensors are served by the same vehicle model used in the
 *               host SIL sim (sensor injection), for Wokwi / desk testing.
 *   esp32hw   - real MPU6050 (0x68) + BMP390 (0x77) on I2C, SDA 21 / SCL 22
 *               (-DAPOGEE_HW). With -DBENCH_MODE the flight thresholds are
 *               relaxed so a stairs walk exercises every state. The baro
 *               reads in its own task on core 0 (it blocks ~16 ms).
 *
 * Telemetry goes to Serial as "TLM <hex>" lines; tools/serial_bridge.py
 * forwards them to the ground station over UDP. Define WIFI_SSID /
 * GS_HOST at build time to send UDP straight from the board instead.
 */
#include <Arduino.h>
#include <esp_timer.h>

extern "C" {
#include "flight.h"
#include "telemetry.h"
#include "vehicle.h"
}

#ifdef APOGEE_HW
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_BMP3XX.h>
static Adafruit_MPU6050 mpu;
static Adafruit_BMP3XX bmp;
static bool imu_up = false, baro_up = false;
static const float SEA_LEVEL_HPA = 1013.25f;  /* only differences matter */

/* The BMP390 read blocks ~16 ms (forced-mode conversion), longer than the
 * 10 ms tick, so it runs in its own task on core 0 and the control loop on
 * core 1 just picks up the newest sample. Each sample is used once: feeding
 * the same baro reading to the filter twice would double-count it. */
static portMUX_TYPE baro_mux = portMUX_INITIALIZER_UNLOCKED;
static float baro_latest = 0.0f;
static uint32_t baro_count = 0, baro_used = 0, baro_fails = 0;

static void baro_task(void *)
{
    for (;;) {
        if (bmp.performReading()) {
            float alt = bmp.readAltitude(SEA_LEVEL_HPA);
            /* a glitched bus can hand back garbage pressure, which turns
             * into NaN or an absurd altitude; count it as a failed read */
            if (!isfinite(alt) || alt < -1000.0f || alt > 30000.0f) {
                baro_fails++;
                vTaskDelay(pdMS_TO_TICKS(5));
                continue;
            }
            portENTER_CRITICAL(&baro_mux);
            baro_latest = alt;
            baro_count++;
            portEXIT_CRITICAL(&baro_mux);
        } else {
            baro_fails++;
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        vTaskDelay(1);  /* let the idle task run so the watchdog stays happy */
    }
}

/* Read accel Z straight off the bus so a dead bus shows up as an error.
 * (The library call reports success even when the I2C read fails, which is
 * how a loose wire froze the last value and the filter integrated it.) */
static uint32_t imu_fails = 0;
static int16_t imu_last_raw = 0;
static int imu_same = 0;
static const int IMU_STUCK_SAMPLES = 20;   /* real accel always has noise */

static bool imu_read_z(float *az)
{
    Wire.beginTransmission(0x68);
    Wire.write(0x3F);                       /* ACCEL_ZOUT_H */
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(0x68, 2) != 2) return false;
    int16_t raw = (int16_t)((Wire.read() << 8) | Wire.read());
    imu_same = (raw == imu_last_raw) ? imu_same + 1 : 0;
    imu_last_raw = raw;
    if (imu_same >= IMU_STUCK_SAMPLES) return false;
    *az = raw * (9.80665f / 2048.0f);       /* +/-16 g range: 2048 LSB/g */
    return true;
}
#endif

#ifdef WIFI_SSID
#include <WiFi.h>
#include <WiFiUdp.h>
static WiFiUDP udp;
#endif

/* outputs: e-matches on the real thing, LEDs in Wokwi */
static const int PIN_DROGUE = 25;
static const int PIN_MAIN   = 26;
static const int PIN_STATUS = 2;
static const uint32_t PYRO_PULSE_MS = 500;

static const uint32_t TICK_US = 10000;   /* 100 Hz */
static const int TLM_EVERY = 5;

static flight_t fc;
#ifndef APOGEE_HW
static vehicle_t veh;
#endif
static uint32_t pyro_off_ms[2] = {0, 0};

/* loop timing stats, reported every second */
static int64_t next_tick_us;
static uint32_t overruns = 0, max_exec_us = 0, ticks = 0;

static void read_sensors(sensors_t *s)
{
#ifdef APOGEE_HW
    s->imu_ok = 0;
    s->baro_ok = 0;
    s->accel_z = 0.0f;
    s->baro_alt = 0.0f;

    if (imu_up) {
        if (imu_read_z(&s->accel_z)) s->imu_ok = 1;   /* ~+9.8 at rest, flat */
        else { s->accel_z = 0.0f; imu_fails++; }
    }
    if (baro_up) {
        portENTER_CRITICAL(&baro_mux);
        uint32_t n = baro_count;
        float alt = baro_latest;
        portEXIT_CRITICAL(&baro_mux);
        if (n != baro_used) {                /* only a fresh sample counts */
            s->baro_alt = alt;
            s->baro_ok = 1;
            baro_used = n;
        }
    }
#else
    vehicle_step(&veh, TICK_US / 1e6);
    vehicle_sense(&veh, s);
#endif
}

static void fire(int idx, int pin)
{
    digitalWrite(pin, HIGH);
    pyro_off_ms[idx] = fc.t_ms + PYRO_PULSE_MS;
}

static void send_frame(const sensors_t *s)
{
    tlm_frame_t f;
    uint8_t buf[TLM_PACKET_LEN];
    flight_frame(&fc, s, &f);
    tlm_encode(&f, buf, sizeof buf);
    fc.seq++;

#ifdef WIFI_SSID
    if (WiFi.status() == WL_CONNECTED) {
        udp.beginPacket(GS_HOST, GS_PORT);
        udp.write(buf, sizeof buf);
        udp.endPacket();
    }
#endif
    static const char HEX_[] = "0123456789ABCDEF";
    char line[4 + 2 * TLM_PACKET_LEN + 1];
    memcpy(line, "TLM ", 4);
    for (int i = 0; i < TLM_PACKET_LEN; i++) {
        line[4 + 2 * i] = HEX_[buf[i] >> 4];
        line[5 + 2 * i] = HEX_[buf[i] & 0xF];
    }
    line[sizeof line - 1] = '\0';
    Serial.println(line);
}

void setup()
{
    Serial.begin(115200);
    /* pyro pins: set the output latch low before enabling the driver, so the
     * pin never glitches high on boot or after a reset */
    digitalWrite(PIN_DROGUE, LOW);
    digitalWrite(PIN_MAIN, LOW);
    pinMode(PIN_DROGUE, OUTPUT);
    pinMode(PIN_MAIN, OUTPUT);
    pinMode(PIN_STATUS, OUTPUT);

#ifdef WIFI_SSID
    WiFi.begin(WIFI_SSID, WIFI_PASS);
#endif

#ifdef APOGEE_HW
    Wire.begin(21, 22);
    Wire.setClock(400000);                     /* fast-mode I2C */
    Wire.setTimeOut(5);                        /* ms; a dead bus fails fast */
    imu_up = mpu.begin(0x68, &Wire);
    if (imu_up) {
        mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
        mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);
    }
    baro_up = bmp.begin_I2C(0x77, &Wire);
    if (baro_up) {
        /* light oversampling so a read fits inside the 10 ms tick */
        bmp.setPressureOversampling(BMP3_OVERSAMPLING_2X);
        bmp.setTemperatureOversampling(BMP3_NO_OVERSAMPLING);
        bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
        bmp.setOutputDataRate(BMP3_ODR_100_HZ);
    }
    Serial.printf("# sensors: MPU6050 %s, BMP390 %s\n",
                  imu_up ? "ok" : "MISSING", baro_up ? "ok" : "MISSING");

    /* ground altitude: average ~2 s of baro on the pad */
    double sum = 0;
    int n = 0;
    for (int i = 0; i < 100; i++) {
        if (baro_up && bmp.performReading()) {
            float a = bmp.readAltitude(SEA_LEVEL_HPA);
            if (isfinite(a) && a > -1000.0f && a < 30000.0f) { sum += a; n++; }
        }
        delay(20);
    }
    float ground = n ? (float)(sum / n) : 0.0f;
    Serial.printf("# ground altitude %.2f m (%d samples)\n", ground, n);
    flight_init(&fc, ground);
    if (baro_up)
        xTaskCreatePinnedToCore(baro_task, "baro", 4096, NULL, 2, NULL, 0);
#ifdef BENCH_MODE
    Serial.println("# BENCH MODE: relaxed thresholds, not flight values");
#endif
#else
    vehicle_init(&veh, (uint64_t)esp_random());
    flight_init(&fc, (float)VEH_PAD_ALT_MSL);
#endif
    Serial.println("# apogee flight computer up, 100 Hz loop");
    next_tick_us = esp_timer_get_time() + TICK_US;
}

void loop()
{
    /* fixed-rate scheduling against absolute deadlines, so jitter in one
     * tick doesn't accumulate into drift */
    int64_t now = esp_timer_get_time();
    if (now < next_tick_us) return;
    if (now - next_tick_us > (int64_t)TICK_US) {
        overruns++;
        next_tick_us = now;  /* skip missed ticks rather than bursting */
    }
    next_tick_us += TICK_US;
    int64_t t0 = now;

    sensors_t s;
    read_sensors(&s);
    flight_state_t before = fc.state;
    if (flight_step(&fc, &s, TICK_US / 1000)) {
#ifndef APOGEE_HW
        vehicle_deploy(&veh, fc.state);
#endif
        if (fc.state == FS_DROGUE) fire(0, PIN_DROGUE);
        if (fc.state == FS_MAIN)   fire(1, PIN_MAIN);
    }
    static bool armed_msg = false;
    if (!armed_msg && fc.bias_ready >= PAD_BIAS_SEED) {
        Serial.println("# pad calibration done, launch detection armed");
        armed_msg = true;
    }
    if (pyro_off_ms[0] && fc.t_ms >= pyro_off_ms[0]) { digitalWrite(PIN_DROGUE, LOW); pyro_off_ms[0] = 0; }
    if (pyro_off_ms[1] && fc.t_ms >= pyro_off_ms[1]) { digitalWrite(PIN_MAIN, LOW);   pyro_off_ms[1] = 0; }

    if (fc.state != before)
        Serial.printf("# T=%lu ms  %s -> %s  h=%.1f\n", (unsigned long)fc.t_ms,
                      flight_state_name(before), flight_state_name(fc.state), fc.kf.h);

    if (++ticks % TLM_EVERY == 0 || fc.state != before)
        send_frame(&s);

    /* status LED: slow blink on pad, solid in flight, fast blink landed */
    uint32_t period = fc.state == FS_PAD ? 1000 : fc.state == FS_LANDED ? 200 : 0;
    digitalWrite(PIN_STATUS, period ? ((fc.t_ms / (period / 2)) & 1) : HIGH);

    uint32_t exec = (uint32_t)(esp_timer_get_time() - t0);
    if (exec > max_exec_us) max_exec_us = exec;
    if (ticks % 100 == 0) {
        Serial.printf("# loop: max exec %lu us / %lu us budget, overruns %lu\n",
                      (unsigned long)max_exec_us, (unsigned long)TICK_US, (unsigned long)overruns);
#ifdef APOGEE_HW
        static uint32_t last_baro = 0;
        Serial.printf("# sensors: baro %lu Hz, imu errors %lu, baro errors %lu, filter resets %lu\n",
                      (unsigned long)(baro_count - last_baro),
                      (unsigned long)imu_fails, (unsigned long)baro_fails,
                      (unsigned long)fc.kf_resets);
        last_baro = baro_count;
#endif
        max_exec_us = 0;
    }
}
