#ifndef GIMBAL_LINK_PROTOCOL_H
#define GIMBAL_LINK_PROTOCOL_H
#include <stdbool.h>
#include <stdint.h>
#define GIMBAL_LINK_SIZE 32U
#define GIMBAL_LINK_VERSION 1U
#define GIMBAL_LINK_PERIOD_MS 10U
#define GIMBAL_LINK_TIMEOUT_MS 150U
#define GIMBAL_LINK_FEEDBACK_TIMEOUT_MS 100U
#define GIMBAL_LINK_INPUT_VALID 1U
#define GIMBAL_LINK_MOTION_ALLOWED 2U
#define GIMBAL_LINK_STAIR_DEBUG 4U
#define GIMBAL_LINK_YAW_READY 1U
#define GIMBAL_LINK_PITCH1_READY 2U
#define GIMBAL_LINK_PITCH2_READY 4U
#define GIMBAL_LINK_IMU_VALID 8U
#define GIMBAL_LINK_COMPENSATING 16U

/* 内存结构仅供程序使用；线上始终逐字段编码，不能直接发送sizeof(struct)。 */
typedef struct
{
    uint8_t flags, chassis_mode, view, mouse_buttons, ammo_mode;
    int16_t yaw_stick, pitch_stick, raw_wheel;
    uint16_t keys, source_age_ms;
    uint32_t mouse_x_total, mouse_y_total, input_sequence, input_epoch;
} gimbal_link_command_t;

typedef struct
{
    uint8_t flags, view, fault;
    float yaw_deg, yaw_speed_rad_s, pitch1_deg, pitch2_deg;
    float yaw_stick_rate_deg_s, yaw_mouse_rate_deg_s;
} gimbal_link_feedback_t;

/** @brief 编码32字节操控；协议多字节整数及IEEE754浮点均为小端。 */
void GimbalLink_EncodeCommand(uint8_t out[GIMBAL_LINK_SIZE], const gimbal_link_command_t *v);
/** @brief 检查版本、保留位、枚举和摇杆范围，成功才替换输出。 */
bool GimbalLink_DecodeCommand(const uint8_t *data, unsigned size, gimbal_link_command_t *out);
void GimbalLink_EncodeFeedback(uint8_t out[GIMBAL_LINK_SIZE], const gimbal_link_feedback_t *v);
/** @brief 反馈数值须有限；就绪来自控制任务真实状态，不由通信在线推断。 */
bool GimbalLink_DecodeFeedback(const uint8_t *data, unsigned size, gimbal_link_feedback_t *out);
#endif
