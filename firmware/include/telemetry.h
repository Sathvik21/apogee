#ifndef APOGEE_TELEMETRY_H
#define APOGEE_TELEMETRY_H

#include <stdint.h>
#include <stddef.h>

#define TLM_SYNC0 0xA5
#define TLM_SYNC1 0x5A
#define TLM_PACKET_LEN 28

/* flags */
#define TLM_FLAG_DROGUE   0x01
#define TLM_FLAG_MAIN     0x02
#define TLM_FLAG_BARO_OK  0x04
#define TLM_FLAG_IMU_OK   0x08

typedef struct {
    uint16_t seq;
    uint32_t t_ms;
    uint8_t  state;
    uint8_t  flags;
    float    alt_est;     /* m   */
    float    vel_est;     /* m/s */
    float    accel_meas;  /* m/s^2, vertical specific force */
    float    baro_alt;    /* m, raw */
} tlm_frame_t;

/* Wire format (little-endian, 28 bytes):
 *  0  sync0 0xA5      1 sync1 0x5A
 *  2  seq   u16       4 t_ms  u32
 *  8  state u8        9 flags u8
 * 10  alt_est f32    14 vel_est f32
 * 18  accel f32      22 baro f32
 * 26  crc16 (CCITT-FALSE over bytes 2..25) */

uint16_t crc16_ccitt(const uint8_t *data, size_t len);
size_t   tlm_encode(const tlm_frame_t *f, uint8_t *out, size_t cap);
int      tlm_decode(const uint8_t *in, size_t len, tlm_frame_t *f);

#endif
