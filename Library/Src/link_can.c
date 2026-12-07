#include "link_can.h"
#include "RobotC2C.h"

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

/**
  * @brief 板间通信用发送，经 RobotC2C_TxAllowed 白名单过滤。
  * @param bus  1=CAN1, 2=CAN2
  * @param id   标准帧ID
  * @param data 8字节负载
  * @retval HAL_OK / HAL_ERROR / HAL_BUSY
  * @note  只允许发送 ROBOT_C2C_CHANNEL_TABLE 里登记过的本节点ID，
  *        这样即使上层误传了电机ID也不会真的发到总线上。
  */
uint8_t link_can_send(uint8_t bus, uint16_t id, const uint8_t data[8])
{
    CAN_HandleTypeDef *hcan;

    if (bus == 1U)
        hcan = &hcan1;
    else if (bus == 2U)
        hcan = &hcan2;
    else
        return HAL_ERROR;

    if (id > 0x7FFU || !data)
        return HAL_ERROR;

    if (!RobotC2C_TxAllowed(bus, id))
        return HAL_ERROR;

    CAN_TxHeaderTypeDef tx_header = {0};
    tx_header.StdId = id;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 8U;

    uint32_t mailbox;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    HAL_StatusTypeDef result;
    if (HAL_CAN_GetState(hcan) != HAL_CAN_STATE_LISTENING || __HAL_CAN_GET_FLAG(hcan, CAN_FLAG_BOF))
        result = HAL_ERROR;
    else if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0U)
        result = HAL_BUSY;
    else
        result = HAL_CAN_AddTxMessage(hcan, &tx_header, (uint8_t *)data, &mailbox);
    __set_PRIMASK(mask);

    return (uint8_t)result;
}
