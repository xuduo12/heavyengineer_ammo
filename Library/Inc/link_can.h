#ifndef LINK_CAN_H
#define LINK_CAN_H
#include "main.h"
#include "can.h"

/* 板间通信用的CAN发送包装。
 *
 * 说明: 老框架的 can_send_data 定义在 c2c.c 里，can_filter_init 定义在
 * CAN_receive.c 里，因此本文件不再提供这两个同名函数，避免重复定义。
 * 新框架原版 bsp_can.c 里额外带了一份 can_send_data/can_filter_init 和
 * CAN1/2_SCE_IRQHandler，那些属于新框架的完整BSP，与老框架冲突，这里已去掉。
 *
 * 本文件只保留新框架最关键的机制: 发送白名单 RobotC2C_TxAllowed，
 * 保证板间通信只允许发送通道表里登记过的ID，不会把电机指令误发到总线。
 */

/** @brief 板间通信用发送；会被 RobotC2C_TxAllowed 过滤。 */
uint8_t link_can_send(uint8_t bus, uint16_t id, const uint8_t data[8]);

#endif
