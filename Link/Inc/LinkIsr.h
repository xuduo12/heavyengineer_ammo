#ifndef LINK_ISR_H
#define LINK_ISR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "LinkConfig.h"
#include "can.h"

/* ==========================================================================
 * 电机反馈帧的处理函数原型
 * ========================================================================== */

/**
  * @brief 电机反馈帧处理函数（钩子）
  * @param id   帧的标准 ID
  * @param data 8 字节负载
  * @param size 实际 DLC
  * @retval true  已处理
  * @retval false 不认识的 ID，中断里忽略
  * @note  运行在 CAN 接收中断上下文：禁止阻塞、osDelay、动态内存和打印。
  */
typedef bool (*LinkFrameHandler)(uint16_t id, const uint8_t *data, size_t size);

/* ==========================================================================
 * ID 分发边界
 * ========================================================================== */

/**
  * @brief 判定某个 ID 是否属于板间通信段（0x500~0x5FF）
  * @note  板间帧优先匹配；未命中再交给电机钩子。这样即使将来电机 ID
  *        与板间段有重叠（不应发生），也可通过这段代码的先后顺序定夺。
  */
#define LINK_ID_IS_RESERVED(id) ((id) >= LINK_ID_FIRST && (id) <= LINK_ID_LAST)

/* ==========================================================================
 * 对外接口
 * ========================================================================== */

/**
  * @brief 登记电机反馈帧处理钩子
  * @param handler 处理函数；传 NULL 表示不处理任何电机帧
  * @note  在启动调度器之前调用一次即可（本工程在 main 的 USER CODE 2 段）。
  *        钩子必须在固件整个生命周期内有效（通常是常量函数）。
  */
void Link_Isr_Init(LinkFrameHandler handler);

/**
  * @brief CAN FIFO0 接收中断的统一入口
  * @note  这是 HAL 弱函数 HAL_CAN_RxFifo0MsgPendingCallback 的具体实现，
  *        由 CAN1_RX0_IRQHandler / CAN2_RX0_IRQHandler 间接调用。
  *        全工程只能有这一处定义，否则链接期会报重复定义。
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);

#endif
