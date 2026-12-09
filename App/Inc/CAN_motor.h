/**
  * @file    CAN_motor.h
  * @brief   电机 CAN 反馈帧的解析入口（由 Link 层的中断分发器回调）
  *
  * 背景：全工程只有一个 CAN 接收中断入口（Link/Src/LinkIsr.c）。
  * 板间通信帧由 Link 层自己消费，剩下的帧（电机反馈）通过一个函数指针钩子
  * 回调到这里。这样：
  *   - 中断函数只有唯一一份定义，不会出现重复定义的链接错误；
  *   - "哪些 ID 对应哪个电机"这种业务知识留在 App 层，Link 层保持通用；
  *   - 新增电机时只改本文件，不动任何通信代码。
  *
  * 总线号会和 ID 一起传进来，因为同一 ID 在不同 CAN 上可能是不同设备
  * （本板 0x11 在 CAN1 是俯仰电机，将来底盘侧也可能有同名 ID）。
  */
#ifndef CAN_MOTOR_H
#define CAN_MOTOR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
  * @brief 电机反馈帧分发
  * @param bus  1=CAN1，2=CAN2
  * @param id   标准帧 ID
  * @param data 8 字节负载
  * @param size 实际 DLC（大疆/DM 电机反馈固定为 8）
  * @retval true  已处理
  * @retval false 不认识的 ID
  * @note  运行在 CAN 接收中断上下文：本函数只做纯内存拷贝与定点数换算，
  *        不阻塞、不打打印、不做浮点滤波（滤波在任务里做）。
  */
bool CanMotor_OnFrame(uint8_t bus, uint16_t id, const uint8_t *data, size_t size);

/**
  * @brief 把电机反馈钩子登记到 Link 层
  * @note  必须在启动调度器之前（main 的 USER CODE 2 段）调用一次。
  */
void CanMotor_Init(void);

#endif
