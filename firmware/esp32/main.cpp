/* ESP32 flight computer.
 *
 * 100 Hz control loop driven off esp_timer. Each tick:
 *   read sensors -> Kalman update -> state machine -> pyro outputs
 * and every 5th tick a 28-byte telemetry frame goes out (20 Hz).
 *
 * No physical IMU/baro is attached: the sensor read is served by the
 * same vehicle model used in the host SIL sim (sensor injection). Swapping
 * read_sensors() for real MPU6050/BMP390 drivers is the only change
 * needed for hardware.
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
static vehicle_t veh;
static uint32_t pyro_off_ms[2] = {0, 0};

/* loop timing stats, reported every second */
static int64_t next_tick_us;
static uint32_t overruns = 0, max_exec_us = 0, ticks = 0;

static void read_sensors(sensors_t *s)
{
    vehicle_step(&veh, TICK_US / 1e6);
    vehicle_sense(&veh, s);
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
    pinMode(PIN_DROGUE, OUTPUT);
    pinMode(PIN_MAIN, OUTPUT);
    pinMode(PIN_STATUS, OUTPUT);

#ifdef WIFI_SSID
    WiFi.begin(WIFI_SSID, WIFI_PASS);
#endif

    vehicle_init(&veh, (uint64_t)esp_random());
    flight_init(&fc, (float)VEH_PAD_ALT_MSL);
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
        vehicle_deploy(&veh, fc.state);
        if (fc.state == FS_DROGUE) fire(0, PIN_DROGUE);
        if (fc.state == FS_MAIN)   fire(1, PIN_MAIN);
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
        max_exec_us = 0;
    }
}
