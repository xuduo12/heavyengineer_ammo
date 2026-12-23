/**
  * @file    LinkChannel.h
  * @brief   通道表：一张 const 数组描述所有通道，按本节点号自动定收发方向
  */
#ifndef LINK_CHANNEL_H
#define LINK_CHANNEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "LinkTransport.h"
#include "LinkTypes.h"

/** 通道名（数量必须与 LinkChannel.c 的 link_table 一致，有编译期检查） */
typedef enum
{
    LINK_CH_CHASSIS_HEARTBEAT = 0, /* 0x500 底盘心跳（收） */
    LINK_CH_GIMBAL_HEARTBEAT,      /* 0x501 云台心跳（发） */
    LINK_CH_ARM_HEARTBEAT,         /* 0x502 机械臂心跳 */
    LINK_CH_GIMBAL_COMMAND,        /* 0x510 底盘 -> 云台 操控命令 */
    LINK_CH_GIMBAL_STATUS,         /* 0x511 云台 -> 底盘 实测反馈 */
    LINK_CH_COUNT
} link_channel_t;

/** 通道层状态 */
typedef struct
{
    bool     initialized;
    bool     config_error;
    uint32_t service_ms;
} link_channel_status_t;

extern link_channel_status_t link_channel_status;

/** @brief 登记通道表；必须在 CAN 启动之后调一次 */
bool LinkChannel_Init(void);

/** @brief 周期服务：发心跳 + 驱动传输层；唯一任务调用 */
void LinkChannel_Service(uint32_t now);

/** @brief CAN 中断转交：只入队 */
bool LinkChannel_OnCanFrame(uint8_t bus, uint16_t id, const uint8_t *data, size_t size,
                            uint32_t now);

/** @brief 向通道提交待发数据（仅发送通道可用） */
bool LinkChannel_Publish(link_channel_t channel, const void *data, size_t size);

/** @brief 读接收通道快照；返回是否在线 */
bool LinkChannel_GetSnapshot(link_channel_t channel, c2c_snapshot_t *out, uint32_t now);

/** @brief 读通道收发计数 */
bool LinkChannel_GetStats(link_channel_t channel, c2c_stats_t *out);

/** @brief 发送白名单：bus/id 是否是本板的发送通道 */
bool LinkChannel_TxAllowed(uint8_t bus, uint16_t id);

/** @brief 对端心跳是否在线（peer: 1=底盘 3=机械臂） */
bool LinkChannel_PeerOnline(uint8_t peer, uint32_t now, uint32_t *age_ms);

#endif
