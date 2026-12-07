#include "GimbalLinkProtocol.h"
#include <float.h>
#include <math.h>
#include <string.h>
_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128,
    "Gimbal link requires binary32 float");

static void put16(uint8_t *p, uint16_t x)
{
    p[0] = (uint8_t)x;
    p[1] = (uint8_t)(x >> 8);
}

static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static void put32(uint8_t *p, uint32_t x)
{
    for (unsigned i = 0; i < 4; i++)
        p[i] = (uint8_t)(x >> (8 * i));
}

static uint32_t get32(const uint8_t *p)
{
    uint32_t x = 0;
    for (unsigned i = 0; i < 4; i++)
        x |= (uint32_t)p[i] << (8 * i);
    return x;
}

static int16_t signed16(const uint8_t *p)
{
    uint16_t x = get16(p);
    return x <= INT16_MAX ? (int16_t)x : (int16_t)(-1 - (int32_t)(UINT16_MAX - x));
}

static void putfloat(uint8_t *p, float x)
{
    uint32_t bits;
    memcpy(&bits, &x, 4);
    put32(p, bits);
}

static float getfloat(const uint8_t *p)
{
    uint32_t bits = get32(p);
    float x;
    memcpy(&x, &bits, 4);
    return x;
}

void GimbalLink_EncodeCommand(uint8_t out[GIMBAL_LINK_SIZE], const gimbal_link_command_t *v)
{
    memset(out, 0, GIMBAL_LINK_SIZE);
    out[0] = GIMBAL_LINK_VERSION;
    out[1] = v->flags;
    out[2] = v->chassis_mode;
    out[3] = v->view;
    put16(out + 4, (uint16_t)v->yaw_stick);
    put16(out + 6, (uint16_t)v->pitch_stick);
    put16(out + 8, v->keys);
    out[10] = v->mouse_buttons;
    out[11] = v->ammo_mode;
    put32(out + 12, v->mouse_x_total);
    put32(out + 16, v->mouse_y_total);
    put32(out + 20, v->input_sequence);
    put32(out + 24, v->input_epoch);
    put16(out + 28, v->source_age_ms);
    put16(out + 30, (uint16_t)v->raw_wheel);
}

bool GimbalLink_DecodeCommand(const uint8_t *d, unsigned size, gimbal_link_command_t *out)
{
    if (!d || !out || size != GIMBAL_LINK_SIZE || d[0] != GIMBAL_LINK_VERSION || (d[1] & ~7U) || d[2] > 2 ||
        d[3] > 2 || (d[10] & ~7U) || d[11] > 2)
        return false;
    gimbal_link_command_t v = {.flags = d[1],
        .chassis_mode = d[2],
        .view = d[3],
        .keys = get16(d + 8),
        .mouse_buttons = d[10],
        .ammo_mode = d[11],
        .yaw_stick = signed16(d + 4),
        .pitch_stick = signed16(d + 6),
        .mouse_x_total = get32(d + 12),
        .mouse_y_total = get32(d + 16),
        .input_sequence = get32(d + 20),
        .input_epoch = get32(d + 24),
        .source_age_ms = get16(d + 28),
        .raw_wheel = signed16(d + 30)};
    if (v.yaw_stick < -1000 || v.yaw_stick > 1000 || v.pitch_stick < -1000 || v.pitch_stick > 1000)
        return false;
    *out = v;
    return true;
}

void GimbalLink_EncodeFeedback(uint8_t out[GIMBAL_LINK_SIZE], const gimbal_link_feedback_t *v)
{
    memset(out, 0, GIMBAL_LINK_SIZE);
    out[0] = GIMBAL_LINK_VERSION;
    out[1] = v->flags;
    out[2] = v->view;
    out[3] = v->fault;
    putfloat(out + 4, v->yaw_deg);
    putfloat(out + 8, v->yaw_speed_rad_s);
    putfloat(out + 12, v->pitch1_deg);
    putfloat(out + 16, v->pitch2_deg);
    putfloat(out + 20, v->yaw_stick_rate_deg_s);
    putfloat(out + 24, v->yaw_mouse_rate_deg_s);
}

bool GimbalLink_DecodeFeedback(const uint8_t *d, unsigned size, gimbal_link_feedback_t *out)
{
    if (!d || !out || size != GIMBAL_LINK_SIZE || d[0] != GIMBAL_LINK_VERSION || (d[1] & ~31U) || d[2] > 2 ||
        get32(d + 28) != 0)
        return false;
    gimbal_link_feedback_t v = {.flags = d[1],
        .view = d[2],
        .fault = d[3],
        .yaw_deg = getfloat(d + 4),
        .yaw_speed_rad_s = getfloat(d + 8),
        .pitch1_deg = getfloat(d + 12),
        .pitch2_deg = getfloat(d + 16),
        .yaw_stick_rate_deg_s = getfloat(d + 20),
        .yaw_mouse_rate_deg_s = getfloat(d + 24)};
    if (!isfinite(v.yaw_deg) || !isfinite(v.yaw_speed_rad_s) || !isfinite(v.pitch1_deg) ||
        !isfinite(v.pitch2_deg) || !isfinite(v.yaw_stick_rate_deg_s) || !isfinite(v.yaw_mouse_rate_deg_s))
        return false;
    *out = v;
    return true;
}
