/**
  * @file    LinkCan.h
  * @brief   板间通信专用的 CAN 底层驱动（发送 + 滤波器初始化）
  *
  * 为什么单独一份，而不复用电机的 CAN 收发：
  *   - 电机控制帧的发件箱争用策略与板间帧不同（电机帧宁可丢也别拖住周期，
  *     板间帧宁可排队也必须发完），所以两者的发送路径分开更清晰。
  *   - 板间发送需要一条"白名单"边界：即使上层传错 ID，也不会把电机控制帧
  *     发到总线上。这个检查放在这里（LinkChannel_TxAllowed），是最后一道闸。
  *
  * 本文件只负责"把 8 字节放到 CAN 硬件上"和"把 CAN 打开"，
  * 不做任何分片/组包/业务解析 —— 那些在 LinkTransport / LinkProtocol 里。
  */
#ifndef LINK_CAN_H
#define LINK_CAN_H

#include "LinkConfig.h"
#include "can.h"
#include "main.h"

/**
  * @brief 板间通信发送一帧（DLC 固定 8）
  * @param bus  1=CAN1，2=CAN2
  * @param id   11 位标准帧 ID（<= 0x7FF）
  * @param data 8 字节负载
  * @retval HAL_OK    已进入发件箱
  * @retval HAL_BUSY  三个发件箱全满，调用方应在下一周期重试
  * @retval HAL_ERROR 总线号非法 / 指针为空 / ID 越界 / 未被白名单允许 /
  *                   总线尚未进入 LISTENING / 处于 Bus-Off
  * @note  内部短暂关中断，避免与 CAN 中断里同时抢发件箱。
  *        必须在任务上下文调用（不要在中断里调用）。
  */
uint8_t LinkCan_Send(uint8_t bus, uint16_t id, const uint8_t data[8]);

/**
  * @brief 启动 CAN1/CAN2 并打开 FIFO0 接收中断
  * @note  必须在 Link_Init() 之前调用：先让总线进入 LISTENING 且中断使能，
  *        否则初始化窗口内收到的帧会丢。
  *        滤波器配置为"全接收（掩码全 0）到 FIFO0"，
  *        板间帧与电机帧都进同一个中断，由 LinkIsr 里的 ID 分发区分。
  *        在 main() 的 USER CODE 2 段调用一次即可。
  */
void link_can_filter_init(void);

#endif
