/**
  * @file    LinkChannel.h
  * @brief   具名通道表：把 "通道名 -> 总线/ID/方向" 的映射固定成一张表
  *
  * 设计意图：上层业务代码只认 "发 GIMBAL_STATUS 通道" / "读 GIMBAL_COMMAND 通道"，
  * 不再关心它是 CAN1 还是 CAN2、ID 是多少、是不是分片。换总线或改 ID 时
  * 只改 LinkConfig.h 一处，所有调用点自动跟随。
  *
  * 方向判定：每条通道都写了 "来源节点 / 目的节点(0=广播)"，
  * 本板节点号由 LINK_LOCAL_NODE 决定：
  *   source == 本节点                    -> 发送通道（本板发布）
  *   destination == 0 或 == 本节点       -> 接收通道（本板接收）
  *   其它通道                            -> 与本板无关，不登记，不占内存
  * 因此同一份通道表可以随 LINK_LOCAL_NODE 一起烧到任意一块板子上。
  */
#ifndef LINK_CHANNEL_H
#define LINK_CHANNEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "LinkTransport.h"
#include "LinkTypes.h"

/* ==========================================================================
 * 通道定义表（X-macro）
 * --------------------------------------------------------------------------
 * 每行参数含义：
 *   X(名称, 总线, 标准帧ID, 来源节点, 目的节点(0=广播), 是否单帧, 超时ms)
 *
 * 新增一条通道 = 在这里加一行 + 在 LinkChannel.h 的枚举里自动得到同名 topic。
 * 注意：同一物理总线上的 ID 必须唯一，C2C_Init 会在启动时检查并把冲突暴露出来。
 * ========================================================================== */

/* 心跳：三块板互相广播，单帧 8 字节（前 2 字节序号 + 2 字节版本 + 1 字节节点 + 4 字节时间戳） */
#define LINK_CHANNEL_TABLE(X)                                                                     \
    X(CHASSIS_HEARTBEAT, ROBOT_LINK_BUS, LINK_ID_CHASSIS_HEARTBEAT, LINK_NODE_CHASSIS, 0U, 1,     \
      LINK_PEER_TIMEOUT_MS)                                                                       \
    X(GIMBAL_HEARTBEAT, ROBOT_LINK_BUS, LINK_ID_GIMBAL_HEARTBEAT, LINK_NODE_GIMBAL, 0U, 1,        \
      LINK_PEER_TIMEOUT_MS)                                                                       \
    X(ARM_HEARTBEAT, ROBOT_LINK_BUS, LINK_ID_ARM_HEARTBEAT, LINK_NODE_ARM, 0U, 1,                 \
      LINK_PEER_TIMEOUT_MS)                                                                       \
    /* 云台命令：底盘 -> 云台，32 字节操控帧，分片传输 */                                         \
    X(GIMBAL_COMMAND, ROBOT_LINK_BUS, LINK_ID_GIMBAL_COMMAND, LINK_NODE_CHASSIS, LINK_NODE_GIMBAL, \
      0, LINK_CHANNEL_TIMEOUT_MS)                                                                 \
    /* 云台反馈：云台 -> 底盘，32 字节实测帧，分片传输 */                                         \
    X(GIMBAL_STATUS, ROBOT_LINK_BUS, LINK_ID_GIMBAL_STATUS, LINK_NODE_GIMBAL, LINK_NODE_CHASSIS,  \
      0, LINK_CHANNEL_TIMEOUT_MS)                                                                 \
    /* 机械臂相关：预留，云台板不参与收发，只做 ID 占位避免冲突 */                                \
    X(ARM_COMMAND, ROBOT_LINK_BUS, LINK_ID_ARM_COMMAND, LINK_NODE_CHASSIS, LINK_NODE_ARM, 0,      \
      LINK_CHANNEL_TIMEOUT_MS)                                                                    \
    X(ARM_STATUS, ROBOT_LINK_BUS, LINK_ID_ARM_STATUS, LINK_NODE_ARM, LINK_NODE_CHASSIS, 0,        \
      LINK_CHANNEL_TIMEOUT_MS)                                                                    \
    X(ARM_PERMISSION, ROBOT_LINK_BUS, LINK_ID_ARM_PERMISSION, LINK_NODE_CHASSIS, LINK_NODE_ARM, 1, \
      LINK_CHANNEL_TIMEOUT_MS)                                                                    \
    /* 联调测试通道：不产生任何电机动作，仅用于验证链路连通性 */                                   \
    X(TEST_TO_PEER, ROBOT_LINK_BUS, LINK_ID_TEST_TO_PEER, LINK_NODE_CHASSIS, LINK_NODE_ARM, 0,    \
      LINK_CHANNEL_TIMEOUT_MS)                                                                    \
    X(TEST_TO_CHASSIS, ROBOT_LINK_BUS, LINK_ID_TEST_TO_CHASSIS, LINK_NODE_ARM, LINK_NODE_CHASSIS, \
      0, LINK_CHANNEL_TIMEOUT_MS)                                                                 \
    X(TEST_TO_GIMBAL, ROBOT_LINK_BUS, LINK_ID_TEST_TO_GIMBAL, LINK_NODE_CHASSIS, LINK_NODE_GIMBAL, \
      0, LINK_CHANNEL_TIMEOUT_MS)                                                                 \
    X(TEST_FROM_GIMBAL, ROBOT_LINK_BUS, LINK_ID_TEST_FROM_GIMBAL, LINK_NODE_GIMBAL,               \
      LINK_NODE_CHASSIS, 0, LINK_CHANNEL_TIMEOUT_MS)

/* ==========================================================================
 * topic 枚举：由通道表自动生成，顺序与表一致
 * ========================================================================== */
#define LINK_TOPIC_ENUM(name, bus, id, src, dst, short_, timeout) LINK_TOPIC_##name,

typedef enum
{
    LINK_CHANNEL_TABLE(LINK_TOPIC_ENUM)
    LINK_TOPIC_COUNT  /**< 通道总数（仅用于遍历与边界检查） */
} link_topic_t;

#undef LINK_TOPIC_ENUM

/* ==========================================================================
 * 通道层状态
 * ========================================================================== */

/** 通道层初始化的结果，供上位诊断读取。 */
typedef struct
{
    bool     initialized;  /**< C2C_Init 已被调用过（无论成功与否，只尝试一次） */
    bool     config_error; /**< 通道表检查失败：本板所有板间收发都被禁用 */
    uint32_t service_ms;   /**< 最近一次 Link_Service 的时刻 */
} link_channel_status_t;

extern link_channel_status_t link_channel_status;

/* ==========================================================================
 * 对外接口
 * ========================================================================== */

/**
  * @brief 把通道表登记到传输层
  * @retval true  登记成功（或本模块被编译关闭）
  * @retval false 通道表有冲突/总线未启用/传输层拒绝
  * @note  必须在 link_can_filter_init() 之后调用：先让 CAN 进入 LISTENING 并且
  *        打开 FIFO0 中断，之后才能正常收帧。只能在任务启动前调用一次。
  */
bool LinkChannel_Init(void);

/**
  * @brief 通信服务：发心跳 + 驱动传输层
  * @param now HAL_GetTick()
  * @note  只做通信维护，不产生任何电机动作，可放在低优先级任务里。
  *        必须被唯一一个任务周期调用。
  */
void LinkChannel_Service(uint32_t now);

/**
  * @brief CAN 接收中断转交（仅复制帧，不执行任何动作）
  */
bool LinkChannel_OnCanFrame(uint8_t bus, uint16_t id, const uint8_t *data, size_t size,
                            uint32_t now);

/**
  * @brief 向某个 topic 提交待发数据
  * @retval true  已缓存，将在后续周期发出
  * @retval false topic 非法 / 该 topic 在本板上不是发送方向 / 长度不符
  * @note  单帧 topic 的前两字节会被库写成消息序号。
  */
bool LinkChannel_Publish(link_topic_t topic, const void *data, size_t size);

/**
  * @brief 读取某个接收 topic 的完整快照
  * @retval true  通道在线（收到过且未超时）；注意"在线"不等于"允许运动"
  */
bool LinkChannel_GetSnapshot(link_topic_t topic, c2c_snapshot_t *out, uint32_t now);

/** @brief 读取某个 topic 的收发计数，诊断用。 */
bool LinkChannel_GetStats(link_topic_t topic, c2c_stats_t *out);

/**
  * @brief 发送白名单：bus/id 是否是本板已登记的发送通道
  * @retval true 允许发送
  * @note  LinkCan_Send 用它兜底，保证板间层绝不会把电机控制帧误发到总线上。
  */
bool LinkChannel_TxAllowed(uint8_t bus, uint16_t id);

/**
  * @brief 心跳是否收到过 / 多久没收到
  * @param peer 对端节点号（可以是 LINK_NODE_CHASSIS / LINK_NODE_ARM）
  * @param out_age_ms 可选，输出心跳年龄
  * @retval true 对端心跳在线
  * @note  心跳只回答"对端板子活着吗"，与"命令通道是否在线"是两件事：
  *        命令通道还要叠加应用层 source_age_ms 与序号新鲜度检查。
  */
bool LinkChannel_PeerOnline(uint8_t peer, uint32_t now, uint32_t *out_age_ms);

#endif
