/**
  * @file    LinkIsr.h
  * @brief   板间通信的 CAN 接收入口
  *
  * 本模块**不接管** CAN 接收中断。中断函数仍然是
  * Library/Src/CAN_receive.c 里的 HAL_CAN_RxFifo0MsgPendingCallback，
  * 由它在处理电机反馈之前/之后顺路调用一次 Link_RxIsr()。
  *
  * 这样做的好处：
  *   - CAN_receive.c 里你的电机分发逻辑一行都不用改（只多一行调用）；
  *   - Link 层不需要 include 任何电机/App 头文件，保持独立；
  *   - 中断里只有"入队"这一步，组包和 CRC 都在任务里做。
  */
#ifndef LINK_ISR_H
#define LINK_ISR_H

#include <stddef.h>
#include <stdint.h>

/**
  * @brief 板间帧入队（在 CAN 接收中断里调用）
  * @param bus  1=CAN1，2=CAN2
  * @param id   标准帧 ID
  * @param data 8 字节负载
  * @param size 实际 DLC
  * @param now  HAL_GetTick()（调用方取一次传入，避免中断里重复读时基）
  * @note  不认识的 ID 会被忽略，不会影响调用方后续的电机分发。
  *        必须在中断上下文调用；不可阻塞、不可 osDelay。
  */
void Link_RxIsr(uint8_t bus, uint16_t id, const uint8_t *data, size_t size, uint32_t now);

#endif
