#include "Data.h"
#include "cmsis_os.h"
#include "remote_control.h"
#include "VT13_rc_ctrl.h"
#include "UART_miniPC.h"
#include "Gimbal.h"      /* 提供 GIMBAL_USE_AIM 开关 */
#include "c2c.h"
#include "dm_imu.h"
#include "usart.h"
#include <stdarg.h>
#include <stdio.h>
#include "Link.h"
#include "ammo.h"
#include "ADRC.h"
#include "referee.h"
extern data_motor_t data_motor;
extern data_g2c_gimbal_t data_g2c_gimbal;
extern data_g2c_chassis_t data_g2c_chassis;
extern data_c2g_chassis_t data_c2g_chassis;
extern data_ins_t data_ins;
extern VT13_data_rc_t VT13_data_rc;
extern float ammo_speed_lpf[6];   /* Ammo.c 里滑动平均滤波后的转? */
/* Ammo.c 里打弹掉速记录（每发更新?次） */
extern float    ammo_dip_peak[6];
extern float    ammo_dip_max[6];
extern uint16_t ammo_drop_count;
extern volatile float    ammo_dip_trig_rpm;
extern volatile float    ammo_dip_rearm_rpm;
extern volatile uint16_t ammo_rearm_quiet_ms;
extern volatile uint16_t ammo_min_interval_ms;
extern volatile uint8_t  motor_flt_ma_win;
extern volatile float    motor_flt_lp_fc;
data_rc_t data_rc;
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

/* 任务周期: 统一 1ms 基准, 每 DATA_TICK_DIV 拍执行一次(200Hz) */
#define DATA_TICK_DIV   5

void Data_Task(void const * argument)
{
    referee_Init();
    Link_Init();
#if GIMBAL_USE_AIM
    miniPC_Init();                /* 自瞄上位机: USART1 接收（GIMBAL_USE_AIM=1 时才有） */
#endif
    data_rc.RC_ctrl = get_remote_control_point();
    VT13_data_rc.VT13_ctrl = &VT13_rc_ctrl;

    /* 统一 1ms 基准 + 分频: 每 DATA_TICK_DIV 拍执行一次(200Hz) */
    uint8_t tick_div = 0;
    uint8_t mon_div  = 0;

    while (1)
    {
        if (++tick_div < DATA_TICK_DIV)
        {
            osDelay(1);
            continue;
        }
        tick_div = 0;

        referee_unpack_fifo_data();   /* 解析裁判系统 0310/0311 等帧 */
#if GIMBAL_USE_AIM
        miniPC_PollTask();            /* 自瞄: 处理 USART1 收到的目标帧 */
#endif
        rc_read_data(&data_rc);
        VT13_read_data(&VT13_data_rc);

        /* 板间通信收发维护: 推进分片重组、发心跳(0x501)、驱动发送队列。
         * 必须每周期调用, 否则底盘收不到云台心跳, 0x511 也发不出去。 */
        Link_Service(HAL_GetTick());
        /* 收 0x510 命令 + 发 0x511 反馈(内部已调用 build_feedback) */
        Link_Update(HAL_GetTick());

        /* FreeRTOS 栈/堆余量监控：每 200 拍(1s) 刷新一次，EmberProbe 可看 dbg_* 变量 */
        if (++mon_div >= 200)
        {
            mon_div = 0;
            RtosMemMonitor_Update();
        }

        osDelay(1);   /* 1ms 基准, 由 tick_div 分频到 5ms */
    }
}

void usart_printf(UART_HandleTypeDef *huart, const char *fmt, ...)
{
    static uint8_t tx_buf[256];
    va_list ap;
    int len;
    va_start(ap, fmt);
    len = vsnprintf((char *)tx_buf, sizeof(tx_buf), fmt, ap);
    va_end(ap);
    if (len <= 0) return;  
    if (len > (int)sizeof(tx_buf) - 1)
        len = sizeof(tx_buf) - 1;
    HAL_UART_Transmit_DMA(huart, tx_buf, (uint16_t)len);
}
