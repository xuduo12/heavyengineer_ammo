#ifndef DATA_H
#define DATA_H

#include "main.h"

/* Data_Task 依赖的公共类型（裁判系统、串口上位机的结构体都在这些头文件里） */
#include "UART_miniPC.h"
#include "referee.h"

/* ==========================================================================
 * 数据采集任务
 * ========================================================================== */

/**
  * @brief 数据采集任务（5ms / 200Hz）
  * @note  负责：裁判系统解析、遥控器解析、板间通信周期服务(Link_Service)。
  *        本任务不做控制决策，也不驱动任何电机。
  */
void Data_Task(void const *argument);

/**
  * @brief 带可变参数的串口打印（内部走 DMA，不阻塞调用者）
  * @param huart 目标串口
  * @param fmt   printf 风格格式串
  * @note  使用静态缓冲区，不可在多任务中并发调用。
  */
void usart_printf(UART_HandleTypeDef *huart, const char *fmt, ...);

#endif
