/**
  * @file    RobotDevices.h
  * @brief   整车设备接线约定（与具体外设"接在哪"有关的信息）
  *
  * 注意：CAN 总线编号（ROBOT_CAN1_BUS / ROBOT_CAN2_BUS）已经统一由
  *       Link/Inc/LinkConfig.h 唯一定义，本文件不再重复定义，
  *       以免将来只改一处导致两处不一致。
  */
#ifndef ROBOT_DEVICES_H
#define ROBOT_DEVICES_H

#include "LinkConfig.h" /* 提供 ROBOT_CAN1_BUS / ROBOT_CAN2_BUS */

/* 电机反馈超时：超过这么久没收到反馈就认为该电机失联。 */
#define ROBOT_MOTOR_TIMEOUT_MS 100U

/* --------------------------------------------------------------------------
 * 电机反馈 ID 的填写位置
 * --------------------------------------------------------------------------
 * 电机反馈地址不在本文件里配置，而是集中在一处：
 *   App/Src/CAN_motor.c 的 on_can1() / on_can2()
 *
 * 这样做的原因：中断里必须按"总线 + ID"一起分发（同一 ID 在 CAN1 与 CAN2
 * 上可能是完全不同的设备），把这个映射集中在一张 switch 里最不容易出错。
 *
 * 命令帧 ID 沿用 Library/Inc/motor.h 里的原框架宏。
 *
 * 约束：
 *   - CAN2 上的电机地址与成组命令帧必须避开板间通信段 0x500~0x5FF；
 *       LinkIsr 会优先把这一段交给 Link 层，落在这里的分支永远收不到。
 *   - 同一个 (总线, ID) 只能出现在一个 case 里，禁止冗余 ID。
 * -------------------------------------------------------------------------- */

#endif
