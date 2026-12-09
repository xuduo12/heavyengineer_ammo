/**
  * @file    LinkProtocol.c
  * @brief   应用层 32 字节报文的逐字段编解码
  *
  * 实现要点：
  *   - 所有多字节读写都走本文件内的 put16/get16/put32/get32，不依赖结构体布局，
  *     也不依赖编译器是否会在结构体里插入对齐填充。
  *   - 解码采用"先解析到临时变量，全部检查通过后一次性写回 out"的策略，
  *     这样调用方拿到的永远是全部字段都合法的完整结构。
  *   - 小端 + IEEE-754 binary32；用 _Static_assert 在编译期锁死浮点格式。
  */
#include "LinkProtocol.h"

#include <float.h>
#include <math.h>
#include <string.h>

_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128,
               "Link protocol requires IEEE-754 binary32 float");

/* ==========================================================================
 * 基础读写工具
 * ========================================================================== */

/** @brief 写 16 位小端。 */
static void put16(uint8_t *p, uint16_t x)
{
    p[0] = (uint8_t)x;
    p[1] = (uint8_t)(x >> 8);
}

/** @brief 读 16 位小端。 */
static uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

/** @brief 写 32 位小端。 */
static void put32(uint8_t *p, uint32_t x)
{
    for (unsigned i = 0; i < 4; i++)
        p[i] = (uint8_t)(x >> (8 * i));
}

/** @brief 读 32 位小端。 */
static uint32_t get32(const uint8_t *p)
{
    uint32_t x = 0;
    for (unsigned i = 0; i < 4; i++)
        x |= (uint32_t)p[i] << (8 * i);
    return x;
}

/**
  * @brief 读有符号 16 位
  * @note  不用强制类型转换实现，避免依赖"int16_t 转换 uint16_t 是实现定义行为"
  *        这一细节（GCC 上是二进制补码回绕，但显式写出来更安全）。
  */
static int16_t signed16(const uint8_t *p)
{
    uint16_t x = get16(p);
    return x <= INT16_MAX ? (int16_t)x : (int16_t)(-1 - (int32_t)(UINT16_MAX - x));
}

/** @brief 按位模式写浮点（小端，不经过任何数值转换，保证位精确）。 */
static void putfloat(uint8_t *p, float x)
{
    uint32_t bits;
    memcpy(&bits, &x, 4);
    put32(p, bits);
}

/** @brief 按位模式读浮点。 */
static float getfloat(const uint8_t *p)
{
    uint32_t bits = get32(p);
    float x;
    memcpy(&x, &bits, 4);
    return x;
}

/**
  * @brief 判断一个 float 是否可以用在控制回路上（排除 NaN/Inf）
  * @note  必须写成 static inline：这样 GCC 会把它内联成单条
  *        "vabs + vcmp #FLT_MAX"，而不是为每个浮点字段做一次函数调用。
  *        语义等价于 isfinite()，但生成的代码路径对浮点控制回路更友好
  *        （vcmp 对 NaN 一律置无序标志，bhi 不会跳，因此 NaN/Inf 都被拒绝）。
  */
static inline bool finite_f(float x)
{
    return isfinite(x) ? true : false;
}

/* ==========================================================================
 * 操控命令帧
 * ========================================================================== */

void Link_EncodeInstruction(uint8_t out[LINK_PROTO_SIZE], const link_command_t *v)
{
    memset(out, 0, LINK_PROTO_SIZE);   /* 尾部保留字节自然为 0 */
    out[0] = LINK_PROTO_VERSION;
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

bool Link_DecodeInstruction(const uint8_t *d, unsigned size, link_command_t *out)
{
    /* ---- 帧头与枚举范围检查 ---- */
    if (!d || !out || size != LINK_PROTO_SIZE || d[0] != LINK_PROTO_VERSION ||
        (d[1] & ~(LINK_CMD_INPUT_VALID | LINK_CMD_MOTION_ALLOWED | LINK_CMD_STAIR_DEBUG)) ||
        d[2] > 2 || d[3] > 2 || (d[10] & ~7U) || d[11] > 2)
        return false;

    /* ---- 逐字段解析到临时结构 ---- */
    link_command_t v = {.flags = d[1],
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

    /* ---- 摇杆范围检查（±1000，超出说明对端算错了，整帧作废） ---- */
    if (v.yaw_stick < -1000 || v.yaw_stick > 1000 || v.pitch_stick < -1000 || v.pitch_stick > 1000)
        return false;

    *out = v;
    return true;
}

/* ==========================================================================
 * 实测反馈帧
 * ========================================================================== */

void Link_EncodeFeedback(uint8_t out[LINK_PROTO_SIZE], const link_feedback_t *v)
{
    memset(out, 0, LINK_PROTO_SIZE);   /* byte 28..31 保留为 0，对端会检查 */
    out[0] = LINK_PROTO_VERSION;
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

bool Link_DecodeFeedback(const uint8_t *d, unsigned size, link_feedback_t *out)
{
    static const uint8_t valid_flags = LINK_FB_YAW_READY | LINK_FB_PITCH1_READY |
                                       LINK_FB_PITCH2_READY | LINK_FB_IMU_VALID |
                                       LINK_FB_COMPENSATING;

    /* ---- 帧头、flags 与保留字节检查 ---- */
    if (!d || !out || size != LINK_PROTO_SIZE || d[0] != LINK_PROTO_VERSION ||
        (d[1] & (uint8_t)~valid_flags) || d[2] > 2 || get32(d + 28) != 0)
        return false;

    /* ---- 逐字段解析 ---- */
    link_feedback_t v = {.flags = d[1],
                         .view = d[2],
                         .fault = d[3],
                         .yaw_deg = getfloat(d + 4),
                         .yaw_speed_rad_s = getfloat(d + 8),
                         .pitch1_deg = getfloat(d + 12),
                         .pitch2_deg = getfloat(d + 16),
                         .yaw_stick_rate_deg_s = getfloat(d + 20),
                         .yaw_mouse_rate_deg_s = getfloat(d + 24)};

    /* ---- 所有浮点必须是有限值 ---- */
    if (!finite_f(v.yaw_deg) || !finite_f(v.yaw_speed_rad_s) || !finite_f(v.pitch1_deg) ||
        !finite_f(v.pitch2_deg) || !finite_f(v.yaw_stick_rate_deg_s) ||
        !finite_f(v.yaw_mouse_rate_deg_s))
        return false;

    *out = v;
    return true;
}
