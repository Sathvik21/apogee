#include "telemetry.h"
#include <string.h>

uint16_t crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

static void put_u16(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
static void put_u32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (v >> (8 * i)) & 0xFF; }
static void put_f32(uint8_t *p, float f) { uint32_t v; memcpy(&v, &f, 4); put_u32(p, v); }
static uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static float get_f32(const uint8_t *p) { uint32_t v = get_u32(p); float f; memcpy(&f, &v, 4); return f; }

size_t tlm_encode(const tlm_frame_t *f, uint8_t *out, size_t cap)
{
    if (cap < TLM_PACKET_LEN) return 0;
    out[0] = TLM_SYNC0;
    out[1] = TLM_SYNC1;
    put_u16(out + 2, f->seq);
    put_u32(out + 4, f->t_ms);
    out[8] = f->state;
    out[9] = f->flags;
    put_f32(out + 10, f->alt_est);
    put_f32(out + 14, f->vel_est);
    put_f32(out + 18, f->accel_meas);
    put_f32(out + 22, f->baro_alt);
    put_u16(out + 26, crc16_ccitt(out + 2, 24));
    return TLM_PACKET_LEN;
}

/* returns 0 on success, -1 bad length/sync, -2 bad CRC */
int tlm_decode(const uint8_t *in, size_t len, tlm_frame_t *f)
{
    if (len < TLM_PACKET_LEN || in[0] != TLM_SYNC0 || in[1] != TLM_SYNC1) return -1;
    if (crc16_ccitt(in + 2, 24) != get_u16(in + 26)) return -2;
    f->seq = get_u16(in + 2);
    f->t_ms = get_u32(in + 4);
    f->state = in[8];
    f->flags = in[9];
    f->alt_est = get_f32(in + 10);
    f->vel_est = get_f32(in + 14);
    f->accel_meas = get_f32(in + 18);
    f->baro_alt = get_f32(in + 22);
    return 0;
}
