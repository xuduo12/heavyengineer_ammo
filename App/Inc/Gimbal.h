
#ifndef GIMBAL_H
#define GIMBAL_H
#include "main.h"
#include "Chassis.h"
#include "c2c.h"
#include "cmsis_os.h"
#include "PID.h"
#include "INS.h"
#include "referee.h"
#include "remote_control.h"

/**
  * @brief 云台俯仰模式
  * @param GIMBAL_MODE_ZERO       禁用电机(默认)
  * @param GIMBAL_MODE_FRONT      1 号角度
  * @param GIMBAL_MODE_BACK       2 号角度
  * @param GIMBAL_MODE_FRONT2BACK FRONT -> BACK 的过渡态
  * @param GIMBAL_MODE_BACK2FRONT BACK -> FRONT 的过渡态
  * @param GIMBAL_MODE_DIAOSHE    吊射: pitch0 = 0.34, pitch1 = BACK 角度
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

/* 云台当前俯仰模式, 由 Gimbal_Task 维护, 可全局读取 */
extern gimbal_mode_e gimbal_mode;

#endif
