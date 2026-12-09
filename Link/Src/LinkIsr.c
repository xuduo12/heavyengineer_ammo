/**
  * @file    LinkIsr.c
  * @brief   CAN 接收中断的唯一入口：按 ID 把帧分发给板间通信层或电机钩子
  *
  * 执行原则（对中断安全至关重要）：
  *   - 中断里只做"取帧 + 入队/转发"，绝不做组包、CRC、浮点解算或控制运算。
  *   - 不调用任何可能阻塞的 HAL 函数。
  *   - HAL_GetTick 只取一次，向下传递，避免同一次中断里出现两个不同的时间戳。
  */
#include "LinkIsr.h"

#include "LinkChannel.h"

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

/** 电机反馈帧的处理钩子，由 App 层在启动前登记（见 App/Src/CAN_motor.c）。 */
static LinkFrameHandler motor_handler;

void Link_Isr_Init(LinkFrameHandler handler)
{
    motor_handler = handler;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    /* ---- 总线号：只认 hcan1/hcan2，其它句柄直接忽略 ----
     * 用显式比较而不是 "hcan1 ? 1 : 2"，否则一旦将来多出一路 CAN，
     * 不认识的句柄会被静默当成 CAN2，把帧分发到错误的分支上。 */
    uint8_t bus;
    if (hcan == &hcan1)
        bus = 1;
    else if (hcan == &hcan2)
        bus = 2;
    else
        return;

    /* 取帧失败（FIFO 空或被更高优先级抢先）直接返回，不重试 */
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
        return;

    /* 统一时基：一次中断只读一次 tick */
    const uint32_t now = HAL_GetTick();
    const uint16_t id = (uint16_t)rx_header.StdId;
    const size_t size = (size_t)rx_header.DLC;

    /* ---- 1. 板间通信段优先：交给传输层入队（不解码、不执行动作） ---- */
    if (LinkChannel_OnCanFrame(bus, id, rx_data, size, now))
        return;

    /* ---- 2. 其余帧交给电机反馈钩子：钩子内部按"总线 + ID"自行判断 ---- */
    if (motor_handler)
        (void)motor_handler(bus, id, rx_data, size);

    /* 3. 不认识的 ID：静默丢弃 */
}
