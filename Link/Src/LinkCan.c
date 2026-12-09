/**
  * @file    LinkCan.c
  * @brief   板间通信的 CAN 发送（带白名单）
  *
  * 只负责"把 8 字节放到 CAN 硬件上"。
  * 总线启动与滤波器配置**不在这里**——那仍然由 Library/Src/CAN_receive.c 的
  * can_filter_init() 负责，保持原样。
  *
  * 与电机发送函数 canx_send_data 的区别：
  *   - 本函数带白名单（LinkChannel_TxAllowed），只允许发通道表里登记的 ID，
  *     保证板间层绝不会把电机控制帧误发到总线上；
  *   - 返回真实状态（HAL_OK / HAL_BUSY / HAL_ERROR），供传输层决定重试。
  */
#include "LinkCan.h"

#include "LinkChannel.h"

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

/**
  * @brief 把板上的 CAN 编号映射到 HAL 句柄
  * @param bus 1=CAN1，2=CAN2
  * @retval 句柄指针；总线号非法返回 NULL
  */
static CAN_HandleTypeDef *link_can_handle(uint8_t bus)
{
    if (bus == 1)
        return &hcan1;
    if (bus == 2)
        return &hcan2;
    return NULL;
}

uint8_t LinkCan_Send(uint8_t bus, uint16_t id, const uint8_t data[8])
{
    CAN_HandleTypeDef *hcan = link_can_handle(bus);
    if (!hcan || !data || id > 0x7FFU)
        return HAL_ERROR;

    /* ---- 最后一道闸：只允许发通道表里登记过的本板发送 ID ---- */
    if (!LinkChannel_TxAllowed(bus, id))
        return HAL_ERROR;

    CAN_TxHeaderTypeDef tx_header = {0};
    tx_header.StdId = id;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 8U;

    /* 这里不需要关中断：CAN 接收中断只做接收（入队），从不在中断里发送；
     * 唯一的发送者是任务上下文里的 C2C_Service，天然串行。 */
    uint32_t mailbox;
    HAL_StatusTypeDef result;
    if (HAL_CAN_GetState(hcan) != HAL_CAN_STATE_LISTENING || __HAL_CAN_GET_FLAG(hcan, CAN_FLAG_BOF))
        result = HAL_ERROR; /* 总线没起来或已 Bus-Off */
    else if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0U)
        result = HAL_BUSY; /* 三个邮箱都满，下一周期重试 */
    else
        result = HAL_CAN_AddTxMessage(hcan, &tx_header, (uint8_t *)data, &mailbox);

    return (uint8_t)result;
}
