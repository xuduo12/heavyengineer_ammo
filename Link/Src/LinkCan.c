/**
  * @file    LinkCan.c
  * @brief   板间通信 CAN 底层：白名单发送 + 总线启动与滤波器配置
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
    if (bus == ROBOT_CAN1_BUS)
        return &hcan1;
    if (bus == ROBOT_CAN2_BUS)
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

    /* 关中断：CAN 中断与任务可能同时调用 HAL_CAN_AddTxMessage 抢发件箱，
     * 这里把"查空闲 -> 选择邮箱 -> 写入"整段做成原子操作，避免并发选到同一个邮箱。 */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();

    uint32_t mailbox;
    HAL_StatusTypeDef result;
    if (HAL_CAN_GetState(hcan) != HAL_CAN_STATE_LISTENING || __HAL_CAN_GET_FLAG(hcan, CAN_FLAG_BOF))
        result = HAL_ERROR;                                    /* 总线没起来或已 Bus-Off */
    else if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0U)
        result = HAL_BUSY;                                     /* 三个邮箱都满 */
    else
        result = HAL_CAN_AddTxMessage(hcan, &tx_header, (uint8_t *)data, &mailbox);

    __set_PRIMASK(mask);
    return (uint8_t)result;
}

void link_can_filter_init(void)
{
    CAN_FilterTypeDef filter = {0};

    /* 全接收：ID 与掩码全 0，任意标准帧都进 FIFO0。
     * 好处是板间帧 + 电机反馈帧共用同一个中断入口，只有一个分发点；
     * 代价是软件里需要按 ID 自行判断归属（见 LinkIsr.c）。 */
    filter.FilterActivation     = ENABLE;
    filter.FilterMode           = CAN_FILTERMODE_IDMASK;
    filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh         = 0x0000;
    filter.FilterIdLow          = 0x0000;
    filter.FilterMaskIdHigh     = 0x0000;
    filter.FilterMaskIdLow      = 0x0000;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;

    /* ---- CAN1：使用滤波器组 0 ---- */
    filter.FilterBank = 0;
    HAL_CAN_ConfigFilter(&hcan1, &filter);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

    /* ---- CAN2：CAN2 的滤波器组编号从 SlaveStartFilterBank 起算，用 14 ---- */
    filter.SlaveStartFilterBank = 14;
    filter.FilterBank = 14;
    HAL_CAN_ConfigFilter(&hcan2, &filter);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
}
