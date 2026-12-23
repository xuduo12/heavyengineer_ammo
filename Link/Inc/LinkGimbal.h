/**
  * @file    LinkGimbal.h
  * @brief   云台侧板间通信业务：操控帧 -> 控制量，实测 -> 反馈帧
  */
#ifndef LINK_GIMBAL_H
#define LINK_GIMBAL_H

#include <stdbool.h>
#include <stdint.h>

#include "LinkProtocol.h"

/** 从对端解出来、已做过时效与联锁的控制量 */
typedef struct
{
    link_command_t command;      /* 原始解码结果（仅供观察） */

    bool     online;             /* 操控数据在线且未过期 */
    bool     motion_allowed;     /* 允许运动 */
    bool     firing_allowed;     /* 允许发射 */
    bool     rearm_required;     /* 链路恢复后要求先回 0 挡（诊断用） */
    uint8_t  ammo_mode;          /* 0=停 1=发射 2=起轮；已叠加联锁 */

    int16_t  yaw_stick;
    int16_t  pitch_stick;
    int16_t  raw_wheel;

    int32_t  mouse_dx, mouse_dy;
    uint16_t keys_pressed;

    uint8_t  chassis_mode, view, mouse_buttons;

    uint32_t last_rx_ms;
    uint32_t invalid_messages;
    uint32_t tx_rejected;
} link_input_t;

extern link_input_t link_input;

/** @brief 提交本板实测快照（可不提交，本层会自动采集） */
void Link_SetFeedback(const link_feedback_snapshot_t *feedback, uint32_t sample_ms);

/** @brief 通信业务主循环：收命令 + 发反馈；由 Link_Update 调（5ms） */
void LinkGimbal_Update(uint32_t now);

/** @brief 读完整输入快照（含读取时刻的时效检查）；返回是否在线 */
bool LinkGimbal_GetInput(link_input_t *out);

#endif
