/**
  * @file    Data.c
  * @brief   数据采集任务 + 板间通信服务
  *
  * 本任务负责"把外部世界搬进内存"，不做任何控制决策：
  *   裁判系统帧解析、遥控器/键鼠解析、板间通信的周期服务。
  *
  * 时序约定（重要）：
  *   - 任务以 1ms 为基准循环，用 DATA_TICK_DIV 分频到 5ms 执行一次（200Hz）。
  *   - 板间通信的 Link_Service 必须在这里每周期调用一次，否则：
  *       心跳不发（0x501）→ 底盘判定云台掉线；
  *       分片不推进     → 0x511 反馈永远发不出去。
  *   - Link_Update（收命令 + 发反馈）在 Gimbal_Task 里调用，频率与之相同。
  *     两个任务都调用是安全的：传输层内部用关中断保护共享状态。
  *
  * 编码：本文件与全工程统一为 UTF-8（无 BOM）。
  */
#include "Data.h"

#include "ADRC.h"
#include "Ammo.h"
#include "Link.h"
#include "UART_miniPC.h"
#include "VT13_rc_ctrl.h"
#include "cmsis_os.h"
#include "dm_imu.h"
#include "referee.h"
#include "remote_control.h"
#include "usart.h"

#include <stdarg.h>
#include <stdio.h>

/* ==========================================================================
 * 外部数据（各模块的全局单例）
 * ========================================================================== */
extern data_ins_t data_ins;
extern data_motor_t data_motor;
extern VT13_data_rc_t VT13_data_rc;

/* ---- Ammo.c 里对外暴露的调试/可调量 ----
 * ammo_speed_lpf : 六路摩擦轮低通后的转速
 * ammo_dip_*     : 掉速（打弹）检测的峰值记录与门限
 * motor_flt_*    : 电机转速滤波开关与参数（在 CAN 中断路径上使用） */
extern float ammo_speed_lpf[6];
extern float ammo_dip_peak[6];
extern float ammo_dip_max[6];
extern uint16_t ammo_drop_count;
extern volatile float ammo_dip_trig_rpm;
extern volatile float ammo_dip_rearm_rpm;
extern volatile uint16_t ammo_rearm_quiet_ms;
extern volatile uint16_t ammo_min_interval_ms;
extern volatile uint8_t motor_flt_ma_win;
extern volatile float motor_flt_lp_fc;

/** 大疆遥控器解析结果（remote_control.c 维护） */
data_rc_t data_rc;

/* ==========================================================================
 * 任务周期
 * ========================================================================== */
/* 统一 1ms 基准，每 DATA_TICK_DIV 拍执行一次（5ms / 200Hz）。
 * 注意：这与 Link_Service 的调用周期直接相关 ——
 *       一条 32 字节报文要 9 个周期才能发完，5ms × 9 = 45ms。 */
#define DATA_TICK_DIV 5

/**
  * @brief 数据采集任务
  * @param argument 未使用
  * @note  初始化部分放了 referee_Init 与遥控器指针绑定；
  *        Link_Init 已经在 main() 里调用过（依赖 CAN 先启动），这里不再重复。
  */
void Data_Task(void const *argument)
{
    (void)argument;

    referee_Init();
    data_rc.RC_ctrl = get_remote_control_point();
    VT13_data_rc.VT13_ctrl = &VT13_rc_ctrl;

    uint8_t tick_div = 0;

    while (1)
    {
        /* ---- 1ms 基准分频：未到 5ms 直接跳过 ---- */
        if (++tick_div < DATA_TICK_DIV)
        {
            osDelay(1);
            continue;
        }
        tick_div = 0;

        /* ---- 1. 外部数据源：裁判系统 / 大疆遥控器 / VT13 遥控器 ---- */
        referee_unpack_fifo_data(); /* 解析裁判系统 0x0310 / 0x0311 等帧 */
        rc_read_data(&data_rc);
        VT13_read_data(&VT13_data_rc);

        /* ---- 2. 板间通信：心跳 + 分片收发 ----
         * 只做通信维护，不产生任何电机动作，可放心放在中等优先级任务里。 */
        Link_Service(HAL_GetTick());

        osDelay(1); /* 回到 1ms 基准，由 tick_div 分频到 5ms */
    }
}

/**
  * @brief 带可变参数的串口打印（DMA 发送，不阻塞）
  * @param huart 目标串口
  * @param fmt   printf 格式串
  * @note  内部使用 256 字节静态缓冲：不是线程安全的，
  *        不要在多任务里同时调用，否则会互相覆盖缓冲区。
  */
void usart_printf(UART_HandleTypeDef *huart, const char *fmt, ...)
{
    static uint8_t tx_buf[256];
    va_list ap;
    int len;

    va_start(ap, fmt);
    len = vsnprintf((char *)tx_buf, sizeof(tx_buf), fmt, ap);
    va_end(ap);

    if (len <= 0)
        return;
    if (len > (int)sizeof(tx_buf) - 1)
        len = (int)sizeof(tx_buf) - 1;

    HAL_UART_Transmit_DMA(huart, tx_buf, (uint16_t)len);
}
