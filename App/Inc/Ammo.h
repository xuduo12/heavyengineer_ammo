#ifndef AMMO_H
#define AMMO_H

#include "main.h"

#include "Gimbal.h"
#include "PID.h"
#include "motor.h"
#include "referee.h"
#include "remote_control.h"

/* ==========================================================================
 * 发射任务
 * ========================================================================== */

/**
  * @brief 发射任务（2ms / 500Hz）
  * @note  职责：
  *          - 六路摩擦轮速度环（PID 或 ADRC，见 Ammo.c 的 USE_PID/USE_ADRC）
  *          - 拨盘电机状态机：正常拨弹 / 卡弹检测 / 退弹 / 连续卡弹停车保护
  *          - 发弹检测：靠摩擦轮掉速峰值计数，带滞回防止一发算两次
  *          - 发数补偿：每打一发把摩擦轮设定值升一步，抵消弹速衰减
  *        只有 status_ammo == 1 时才驱动电机，其余挡位一律停机。
  */
void Ammo_Task(void const *argument);

#endif
