#include "GimbalLink.h"
#include "RobotC2C.h"
#include "control_time.h"
#include "main.h"
#include <string.h>
gimbal_link_input_t gimbal_link_input;
static gimbal_link_feedback_t actual;
static uint32_t actual_ms;
static bool actual_seen;

void GimbalLink_SetFeedback(const gimbal_link_feedback_t *feedback, uint32_t sample_ms)
{
    if (!feedback)
        return;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    actual = *feedback;
    actual_ms = sample_ms;
    actual_seen = true;
    __set_PRIMASK(mask);
}

bool GimbalLink_GetInput(gimbal_link_input_t *out)
{
    if (!out)
        return false;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = gimbal_link_input;
    __set_PRIMASK(mask);
    /* Ammo为独立任务；即使Gimbal任务停更，也不能一直沿用旧发射许可。 */
    out->online = out->online &&
        (uint64_t)out->command.source_age_ms + ControlTime_AgeMs(HAL_GetTick(), out->received_ms) <
            GIMBAL_LINK_TIMEOUT_MS;
    if (!out->online)
    {
        out->motion_allowed = false;
        out->firing_allowed = false;
        out->ammo_mode = 0;
        out->mouse_dx = out->mouse_dy = 0;
        out->keys_pressed = 0;
    }
    return out->online;
}

/** @brief 求uint32累计差，避免跨零时产生未定义的有符号溢出。 */
static int32_t delta32(uint32_t a, uint32_t b)
{
    uint32_t d = a - b;
    return d <= INT32_MAX ? (int32_t)d : -1 - (int32_t)(UINT32_MAX - d);
}

void GimbalLink_Update(uint32_t now)
{
    static bool tracking, was_allowed, seen;
    static bool rearm = true;
    static uint16_t previous_keys, sequence;
    static uint32_t epoch, x, y, received;
    c2c_snapshot_t msg = {0};
    gimbal_link_command_t cmd = {0};
    bool fresh = RobotC2C_GetSnapshot(ROBOT_C2C_GIMBAL_COMMAND, &msg, now);
    bool new_message = msg.received && (!seen || sequence != msg.sequence || received != msg.received_ms);
    if (new_message)
    {
        seen = true;
        sequence = msg.sequence;
        received = msg.received_ms;
    }
    bool decoded = fresh && GimbalLink_DecodeCommand(msg.data, msg.size, &cmd);
    /* 加上原始输入年龄，不能让“反复发送旧遥控数据”保持运动许可。 */
    bool online = decoded && (cmd.flags & GIMBAL_LINK_INPUT_VALID) &&
        (uint64_t)cmd.source_age_ms + msg.age_ms < GIMBAL_LINK_TIMEOUT_MS;
    bool allowed = online && (cmd.flags & GIMBAL_LINK_MOTION_ALLOWED) &&
        (cmd.chassis_mode == 1 || cmd.chassis_mode == 2);
    gimbal_link_input_t next = {.command = cmd,
        .online = online,
        .motion_allowed = allowed,
        .received_ms = msg.received_ms,
        .invalid_messages = gimbal_link_input.invalid_messages,
        .tx_rejected = gimbal_link_input.tx_rejected};
    if (new_message && !decoded)
        next.invalid_messages++;
    bool same_session = tracking && epoch == cmd.input_epoch;
    if (!allowed || !was_allowed || !same_session)
        rearm = true;
    if (allowed && cmd.ammo_mode == 0 && cmd.mouse_buttons == 0)
        rearm = false;
    if (allowed && was_allowed && same_session)
    {
        next.mouse_dx = delta32(cmd.mouse_x_total, x);
        next.mouse_dy = delta32(cmd.mouse_y_total, y);
        next.keys_pressed = cmd.keys & ~previous_keys;
    }
    if (cmd.flags & GIMBAL_LINK_STAIR_DEBUG)
    {
        next.command.pitch_stick = 0;
        next.mouse_dy = 0;
    }
    next.rearm_required = rearm;
    next.ammo_mode = allowed && !rearm && !(cmd.flags & GIMBAL_LINK_STAIR_DEBUG) ? cmd.ammo_mode : 0;
    next.firing_allowed = next.ammo_mode != 0;
    /* 任何发射入口都须检查此有效挡位；原始command字段只供观察。 */
    tracking = online;
    was_allowed = allowed;
    epoch = cmd.input_epoch;
    x = cmd.mouse_x_total;
    y = cmd.mouse_y_total;
    previous_keys = cmd.keys;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    gimbal_link_feedback_t fb = actual;
    uint32_t sample = actual_ms;
    bool have = actual_seen;
    gimbal_link_input = next;
    __set_PRIMASK(mask);
    if (!have || ControlTime_AgeMs(now, sample) > GIMBAL_LINK_FEEDBACK_TIMEOUT_MS)
    {
        memset(&fb, 0, sizeof(fb));
        fb.fault = 1;
    }
    /* 非法业务反馈不能污染底盘；标记未就绪，而不是回显命令冒充实测。 */
    uint8_t packet[GIMBAL_LINK_SIZE];
    gimbal_link_feedback_t checked;
    GimbalLink_EncodeFeedback(packet, &fb);
    if (!GimbalLink_DecodeFeedback(packet, sizeof(packet), &checked))
    {
        memset(&fb, 0, sizeof(fb));
        fb.fault = 2;
        GimbalLink_EncodeFeedback(packet, &fb);
    }
    if (!RobotC2C_Publish(ROBOT_C2C_GIMBAL_STATUS, packet, sizeof(packet)))
        gimbal_link_input.tx_rejected++;
}
