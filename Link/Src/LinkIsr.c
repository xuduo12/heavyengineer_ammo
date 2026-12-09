/**
  * @file    LinkIsr.c
  * @brief   板间通信的 CAN 接收入口
  *
  * 注意：**本模块不定义 HAL_CAN_RxFifo0MsgPendingCallback**。
  *       那个中断函数在 Library/Src/CAN_receive.c 里，属于 App/驱动层，
  *       负责按 ID 把电机反馈分发到 data_motor。
  *
  *       双板通信只是在那里面"顺路"被调一下：
  *
  *         CAN1_RX0_IRQHandler / CAN2_RX0_IRQHandler
  *           └ HAL_CAN_IRQHandler
  *               └ HAL_CAN_RxFifo0MsgPendingCallback   (CAN_receive.c)
  *                   ├ Link_RxIsr(...)                 <- 本文件，板间帧入队
  *                   └ switch(StdId)                   <- 电机反馈解析
  *
  *       这样 CAN_receive.c 保持原样，本模块也不依赖任何电机相关的头文件。
  */
#include "LinkIsr.h"

#include "LinkChannel.h"

void Link_RxIsr(uint8_t bus, uint16_t id, const uint8_t *data, size_t size, uint32_t now)
{
    /* 只把帧交给传输层入队：不解码、不执行动作、不做 CRC。
     * 组包与校验都在任务上下文里的 C2C_Service 完成。
     * 不属于板间通道的 ID 会被原样忽略（返回 false），不影响调用方的电机分支。 */
    (void)LinkChannel_OnCanFrame(bus, id, data, size, now);
}
