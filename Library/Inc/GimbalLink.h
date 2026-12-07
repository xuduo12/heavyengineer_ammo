#ifndef GIMBAL_LINK_H
#define GIMBAL_LINK_H
#include "GimbalLinkProtocol.h"

typedef struct
{
    gimbal_link_command_t command;
    bool online, motion_allowed, rearm_required, firing_allowed;
    uint8_t ammo_mode;
    uint16_t keys_pressed;
    int32_t mouse_dx, mouse_dy;
    uint32_t received_ms, invalid_messages, tx_rejected;
} gimbal_link_input_t;

extern gimbal_link_input_t gimbal_link_input;
/** @brief Gimbal任务每10ms调用；状态0/失联禁止新动作，恢复后发射先回0挡。 */
void GimbalLink_Update(uint32_t now);
/** @brief 控制负责人每轮提交真实测量；不提交时反馈就绪标志保持0。 */
void GimbalLink_SetFeedback(const gimbal_link_feedback_t *feedback, uint32_t sample_ms);
/** @brief 跨任务读取完整输入；false表示当前操控消息不可用。 */
bool GimbalLink_GetInput(gimbal_link_input_t *out);
#endif
