#include "Data.h"
#include "cmsis_os.h"
#include "remote_control.h"
#include "VT13_rc_ctrl.h"
#include "UART_miniPC.h"
#include "Gimbal.h"      /* 用到 GIMBAL_USE_AIM 开关 */
#include "Link.h"
#include "referee.h"

data_rc_t data_rc;   /* DT7 遥控器数据（摇杆积分、档位状态），Gimbal/Ammo 都读它 */
extern VT13_data_rc_t VT13_data_rc;   /* VT13 图传遥控数据（VT13_rc_ctrl.c 定义，这里每周期刷新） */

void Data_Task(void const * argument)
{
    (void)argument;
    referee_Init();
    Link_Init();
#if GIMBAL_USE_AIM
    miniPC_Init();                /* 自瞄上位机 USART1 初始化 */
#endif
    data_rc.RC_ctrl = get_remote_control_point();
    VT13_data_rc.VT13_ctrl = &VT13_rc_ctrl;

    const uint8_t tick_div_max = 5;   /* 1ms 基准每 5 拍执行一次 = 200Hz */
    uint8_t tick_div = 0;
    uint8_t mon_div  = 0;

    while (1)
    {
        if (++tick_div < tick_div_max)
        {
            osDelay(1);
            continue;
        }
        tick_div = 0;

        referee_unpack_fifo_data();   /* 解析裁判系统数据 */
#if GIMBAL_USE_AIM
        miniPC_PollTask();            /* 处理上位机发来的目标帧 */
#endif
        rc_read_data(&data_rc);
        VT13_read_data(&VT13_data_rc);

        /* 板间通信收发维护：必须每 5ms 调一次，否则底盘收不到云台心跳 */
        Link_Service(HAL_GetTick());
        Link_Update(HAL_GetTick());

        /* 每 1s 刷新一次栈/堆余量，调试器可直接看 dbg_* 变量 */
        if (++mon_div >= 200)
        {
            mon_div = 0;
            RtosMemMonitor_Update();
        }

        osDelay(1);
    }
}
