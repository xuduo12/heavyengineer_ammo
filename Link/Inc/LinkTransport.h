/**
  * @file    LinkTransport.h
  * @brief   分片传输层：把报文切成 8 字节 CAN 帧并反向重组
  *
  * 帧格式（由通道的 short_frame 决定）：
  *   单帧：byte0..1 序号 | byte2..7 数据
  *   分片：byte0..1 序号 | byte2 分片号 | byte3 净载荷长度 | byte4..7 数据
  *         净载荷后跟 2 字节 CRC16（CCITT-FALSE，初值 0xFFFF，多项式 0x1021）
  *
  * 并发：C2C_OnCanFrame 只在 CAN 中断里调（只入队）；
  *       C2C_Service 由唯一任务周期调（组包/校验/发片）；
  *       C2C_Publish / GetSnapshot / GetStats 任意任务可调。
  */
#ifndef LINK_TRANSPORT_H
#define LINK_TRANSPORT_H

#include "LinkTypes.h"

/** 一条单向通道的物理描述 */
typedef struct
{
    uint8_t  bus;        /* 1=CAN1 2=CAN2 */
    uint16_t id;         /* 标准帧 ID */
    bool     tx;         /* true=本板发布，false=本板接收 */
    bool     short_frame;/* true=8 字节单帧（无分片头/CRC） */
    uint32_t timeout_ms;
} c2c_route_t;

/** @brief 登记通道并绑定发送回调；只能在 CAN 启动前调一次 */
bool C2C_Init(const c2c_route_t *routes, size_t count, c2c_send_fn send);

/** @brief 提交待发消息（同通道只保留最新一条）；task 调用 */
bool C2C_Publish(unsigned channel, const void *data, size_t size);

/** @brief CAN 中断入口：只入队；返回 true 表示 ID 归本模块 */
bool C2C_OnCanFrame(uint8_t bus, uint16_t id, const uint8_t *data, size_t size, uint32_t now);

/** @brief 主循环：排空接收队列 + 按预算推片；唯一任务周期调用（本工程 5ms） */
void C2C_Service(uint32_t now);

/** @brief 读接收通道快照；返回是否在线 */
bool C2C_GetSnapshot(unsigned channel, c2c_snapshot_t *out, uint32_t now);

/** @brief 读通道收发计数 */
bool C2C_GetStats(unsigned channel, c2c_stats_t *out);

#endif
