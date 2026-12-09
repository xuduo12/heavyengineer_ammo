/**
  * @file    LinkCan.h
  * @brief   板间通信的 CAN 发送（带白名单）
  *
  * 注意：CAN 的启动与滤波器初始化**不在本模块**，仍然由
  * Library/Src/CAN_receive.c 的 can_filter_init() 负责，保持原样。
  * 本文件只提供"发一帧板间数据"这一件事。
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
  * @note  必须在任务上下文调用（传输层只会从 C2C_Service 里调用它）。
  */
uint8_t LinkCan_Send(uint8_t bus, uint16_t id, const uint8_t data[8]);

#endif
