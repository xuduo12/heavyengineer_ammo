/**
  * @file    LinkConfig.h
  * @brief   双板通信唯一配置入口
  */
#ifndef LINK_CONFIG_H
#define LINK_CONFIG_H

#include "RobotConfig.h"

/* ---- 需要按硬件改的 3 个开关 ---- */
#define ROBOT_LINK_ENABLED 1   /* 0=整层编掉 */
#define ROBOT_LINK_BUS     2   /* 本板板间通信走哪颗 CAN：1=CAN1 2=CAN2 */
#define LINK_LOCAL_NODE    2   /* 本板节点号：1=底盘 2=云台 3=机械臂 */

/* ---- CAN ID（板间占 0x500~0x5FF） ---- */
typedef enum
{
    LINK_ID_CHASSIS_HEARTBEAT = 0x500,
    LINK_ID_GIMBAL_HEARTBEAT  = 0x501,
    LINK_ID_ARM_HEARTBEAT     = 0x502,
    LINK_ID_GIMBAL_COMMAND    = 0x510,  /* 底盘 -> 云台：32 字节操控命令 */
    LINK_ID_GIMBAL_STATUS     = 0x511,  /* 云台 -> 底盘：32 字节实测反馈 */
} link_can_id_t;

/* ---- 报文格式 ---- */
#define LINK_PROTO_VERSION 1
#define LINK_PROTO_SIZE    32

/* ---- 时间（ms） ---- */
#define LINK_HEARTBEAT_MS       100
#define LINK_PEER_TIMEOUT_MS    500
#define LINK_CHANNEL_TIMEOUT_MS 150
#define LINK_CONTROL_TIMEOUT_MS 150
#define LINK_FEEDBACK_TIMEOUT_MS 100
#define LINK_GROUP_TIMEOUT_MS   30
#define LINK_RESYNC_MS          100  /* 对端重启判定的静默窗口 */
#define LINK_REARM_HOLD_MS      200

/* ---- 数组容量 ---- */
#define LINK_MAX_CHANNELS 16
#define LINK_MAX_PAYLOAD  64
#define LINK_RX_QUEUE     32
#define LINK_TX_FRAMES_PER_SERVICE 5  /* 每次 Service 最多发几片，通道间轮转 */

#endif
