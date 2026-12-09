/**
  * @file    LinkChannel.h
  * @brief   双板通信的通道表：一张 const 数组同时描述所有通道
  *
  * 设计要点：
  *   1. 通道用**枚举**命名，不再用 X-macro 生成——枚举可以直接在调试器里看到
  *      名字，通道表也是一个普通的 const 数组，读起来就是一张表。
  *   2. 收发方向不需要手写：由"来源/目的"与本板节点号比较自动得出，
  *      所以同一张表可以随 LINK_LOCAL_NODE 一起烧到任意一块板子上。
  */
#ifndef LINK_CHANNEL_H
#define LINK_CHANNEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "LinkTransport.h"
#include "LinkTypes.h"

/* ==========================================================================
 * 通道名
 * --------------------------------------------------------------------------
 * 顺序不限，但每加一个 LINK_CH_* 就必须在 LinkChannel.c 的通道表里加一行，
 * 二者数量不一致时会有编译期检查报错（LINK_CH_COUNT）。
 * ========================================================================== */
typedef enum
{
    LINK_CH_CHASSIS_HEARTBEAT = 0, /**< 0x500 底盘心跳（收） */
    LINK_CH_GIMBAL_HEARTBEAT,      /**< 0x501 云台心跳（发） */
    LINK_CH_ARM_HEARTBEAT,         /**< 0x502 机械臂心跳（本板不参与） */
    LINK_CH_GIMBAL_COMMAND,        /**< 0x510 底盘 -> 云台 操控命令（收） */
    LINK_CH_GIMBAL_STATUS,         /**< 0x511 云台 -> 底盘 实测反馈（发） */
    LINK_CH_COUNT                  /**< 通道总数（仅用于边界检查） */
} link_channel_t;

/* ==========================================================================
 * 通道层状态
 * ========================================================================== */

/** 通道层初始化结果，供上位诊断读取。 */
typedef struct
{
    bool initialized;   /**< 是否已尝试过初始化（只尝试一次） */
    bool config_error;  /**< 通道表检查失败：本板所有板间收发都被禁用 */
    uint32_t service_ms;/**< 最近一次 LinkChannel_Service 的时刻 */
} link_channel_status_t;

extern link_channel_status_t link_channel_status;

/* ==========================================================================
 * 对外接口
 * ========================================================================== */

/**
  * @brief 把通道表登记到传输层
  * @retval true  登记成功（或本模块被编译关闭）
  * @retval false 通道表有冲突 / 对应总线未启用 / 传输层拒绝
  * @note  必须在 link_can_filter_init() 之后调用：先让 CAN 进入 LISTENING
  *        并且打开 FIFO0 中断，之后才能正常收帧。启动前调用一次即可。
  */
bool LinkChannel_Init(void);

/**
  * @brief 通信服务：发心跳 + 驱动传输层
  * @param now HAL_GetTick()
  * @note  只做通信维护，不产生任何电机动作。必须由唯一一个任务周期调用。
  */
void LinkChannel_Service(uint32_t now);

/** @brief CAN 接收中断转交：只复制帧入队，不解码、不执行动作。 */
bool LinkChannel_OnCanFrame(uint8_t bus, uint16_t id, const uint8_t *data, size_t size,
                            uint32_t now);

/**
  * @brief 向某个通道提交待发数据
  * @retval true  已缓存，将在后续周期发出
  * @retval false 通道非法 / 该通道在本板上不是发送方向 / 长度不符
  */
bool LinkChannel_Publish(link_channel_t channel, const void *data, size_t size);

/**
  * @brief 读取某个接收通道的完整快照
  * @retval true 通道在线（收到过且未超时）；"在线"不等于"允许运动"
  */
bool LinkChannel_GetSnapshot(link_channel_t channel, c2c_snapshot_t *out, uint32_t now);

/** @brief 读取某个通道的收发计数，诊断用。 */
bool LinkChannel_GetStats(link_channel_t channel, c2c_stats_t *out);

/**
  * @brief 发送白名单：bus/id 是否是本板已登记的发送通道
  * @note  LinkCan_Send 用它兜底，保证板间层绝不会把电机控制帧误发到总线上。
  */
bool LinkChannel_TxAllowed(uint8_t bus, uint16_t id);

/**
  * @brief 对端心跳是否在线
  * @param peer  对端节点号（1 = 底盘，3 = 机械臂）
  * @param age_ms 可选，输出心跳年龄
  * @note  心跳只回答"对端板子活着吗"，与"命令通道是否在线"是两件事。
  */
bool LinkChannel_PeerOnline(uint8_t peer, uint32_t now, uint32_t *age_ms);

#endif
