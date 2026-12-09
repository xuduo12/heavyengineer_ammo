#ifndef GIMBAL_H
#define GIMBAL_H

#include "main.h"

#include "INS.h"
#include "PID.h"
#include "VT13_rc_ctrl.h"
#include "cmsis_os.h"
#include "dm_imu.h"
#include "motor.h"
#include "referee.h"
#include "remote_control.h"

/* ==========================================================================
 * 云台俯仰模式
 * ========================================================================== */

/**
  * @brief 云台俯仰模式
  * @param GIMBAL_MODE_ZERO       停机（默认），电机零力矩
  * @param GIMBAL_MODE_FRONT      前向角度
  * @param GIMBAL_MODE_BACK       后向角度，摇杆可微调 pitch
  * @param GIMBAL_MODE_FRONT2BACK FRONT -> BACK 的过渡态
  * @param GIMBAL_MODE_BACK2FRONT BACK -> FRONT 的过渡态
  * @param GIMBAL_MODE_DIAOSHE    吊射（pitch0 = 0.34，pitch1 = BACK 角度）
  */
typedef enum
{
    GIMBAL_MODE_ZERO = 0,
    GIMBAL_MODE_FRONT,
    GIMBAL_MODE_BACK,
    GIMBAL_MODE_FRONT2BACK,
    GIMBAL_MODE_BACK2FRONT,
    GIMBAL_MODE_DIAOSHE
} gimbal_mode_e;

/** 云台当前俯仰模式，由 Gimbal_Task 维护，全局可读（调试器里观察很方便）。 */
extern gimbal_mode_e gimbal_mode;

/* ==========================================================================
 * 任务
 * ========================================================================== */

/**
  * @brief 云台任务（4ms / 250Hz）
  * @note  职责：俯仰/横滚状态机、Yaw 目标计算与限位、
  *        每周期调用 Link_Update() 刷新板间通信、上报本板实测反馈。
  */
void Gimbal_Task(void const *argument);

#endif
