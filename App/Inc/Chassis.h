#ifndef CHASSIS_H
#define CHASSIS_H

#include "main.h"

#include "INS.h"
#include "VT13_rc_ctrl.h"
#include "motor.h"

/* ==========================================================================
 * 底盘任务
 * ========================================================================== */

/**
  * @brief 底盘任务（本仓库为占位实现，只做空转）
  * @note  云台板固件不控制底盘电机；保留该任务是为了在
  *        "云台/底盘合并到一块板"的场合可以直接填入控制代码。
  */
void Chassis_Task(void const *argument);

#endif
