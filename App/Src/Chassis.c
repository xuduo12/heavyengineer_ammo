/**
  * @file    Chassis.c
  * @brief   底盘任务占位实现
  *
  * 本仓库是"云台板"固件，不控制底盘电机。这里保留一个空任务是为了：
  *   1. freertos.c 的任务表结构保持稳定，将来若把云台/底盘合并到一块板子上，
  *      直接在下面的 while 里填控制代码即可，不用动任务创建部分；
  *   2. 保留 osThreadCreate 的钩子，方便调试时确认调度器工作正常。
  *
  * 板间通信里底盘相关的数据（速度指令等）走 Link 层，
  * 由 LinkProtocol.h 定义的命令帧承载，不需要在这里做任何事。
  */
#include "Chassis.h"

#include "cmsis_os.h"

void Chassis_Task(void const *argument)
{
    (void)argument;

    while (1)
    {
        /* 本板不控制底盘：占住任务即可，不产生任何 CAN 输出 */
        osDelay(10);
    }
}
