/**
  * @file    LinkProtocol.h
  * @brief   应用层报文：32 字节操控命令帧 / 实测反馈帧
  *          多字节整数小端，浮点 IEEE-754 binary32，逐字段编码（不能 memcpy）
  */
#ifndef LINK_PROTOCOL_H
#define LINK_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#include "LinkConfig.h"

/* 命令帧 flags（byte 1） */
typedef enum
{
    LINK_CMD_INPUT_VALID = 1 << 0,
    LINK_CMD_MOTION_ALLOWED = 1 << 1,
    LINK_CMD_STAIR_DEBUG = 1 << 2,
} link_cmd_flag_t;

/* 反馈帧 flags（byte 1）：每位表示对应字段是可信实测 */
typedef enum
{
    LINK_FB_YAW_READY = 1 << 0,
    LINK_FB_PITCH1_READY = 1 << 1,
    LINK_FB_PITCH2_READY = 1 << 2,
    LINK_FB_IMU_VALID = 1 << 3,
    LINK_FB_COMPENSATING = 1 << 4,
} link_fb_flag_t;

typedef enum
{
    LINK_FAULT_NONE = 0,
    LINK_FAULT_LINK = 1,
    LINK_FAULT_DATA = 2,
} link_fault_t;

/* 操控命令帧（0x510）：偏移 宽 字段
 *  0  1  version   1  1  flags   2  1  chassis_mode  3  1  view
 *  4  2  yaw_stick  6  2  pitch_stick  8  2  keys  10 1  mouse_buttons
 *  11 1  ammo_mode  12 4  mouse_x_total  16 4  mouse_y_total
 *  20 4  input_sequence  24 4  input_epoch  28 2  source_age_ms  30 2 raw_wheel
 */
typedef struct
{
    uint8_t  flags, chassis_mode, view, mouse_buttons, ammo_mode;
    int16_t  yaw_stick, pitch_stick, raw_wheel;
    uint16_t keys;
    uint16_t source_age_ms;
    uint32_t mouse_x_total, mouse_y_total, input_sequence, input_epoch;
} link_command_t;

/* 实测反馈帧（0x511）：偏移 宽 字段
 *  0 1 version  1 1 flags  2 1 view  3 1 fault
 *  4 4 yaw_deg  8 4 yaw_speed_rad_s  12 4 pitch1_deg  16 4 pitch2_deg
 *  20 4 yaw_stick_rate_deg_s  24 4 yaw_mouse_rate_deg_s  28 4 保留(0)
 */
typedef struct
{
    uint8_t flags, view, fault;
    float   yaw_deg, yaw_speed_rad_s, pitch1_deg, pitch2_deg;
    float   yaw_stick_rate_deg_s, yaw_mouse_rate_deg_s;
} link_feedback_t;

typedef link_feedback_t link_feedback_snapshot_t;

/** @brief 编码操控命令帧 */
void Link_EncodeInstruction(uint8_t out[LINK_PROTO_SIZE], const link_command_t *v);

/** @brief 解码操控命令帧（严格校验，失败不改 out） */
bool Link_DecodeInstruction(const uint8_t *data, unsigned size, link_command_t *out);

/** @brief 编码实测反馈帧 */
void Link_EncodeFeedback(uint8_t out[LINK_PROTO_SIZE], const link_feedback_t *v);

/** @brief 解码反馈帧（浮点必须有限） */
bool Link_DecodeFeedback(const uint8_t *data, unsigned size, link_feedback_t *out);

#endif
