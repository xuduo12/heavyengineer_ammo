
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

/* 云台俯仰模式：ZERO=禁用(默认)，FRONT/BACK 为两个档位，其余为过渡态或吊射 */
typedef enum
{
    GIMBAL_MODE_ZERO = 0,
    GIMBAL_MODE_FRONT,
    GIMBAL_MODE_BACK,
    GIMBAL_MODE_FRONT2BACK,
    GIMBAL_MODE_BACK2FRONT,
    GIMBAL_MODE_DIAOSHE
} gimbal_mode_e;

extern gimbal_mode_e gimbal_mode;   /* 当前模式，由 Gimbal_Task 维护 */
extern volatile uint32_t gimbal_tick_cnt;   /* 控制拍计数（5ms/拍，200Hz核对用） */
extern volatile uint32_t gimbal_fb_cnt[3];  /* 0x1/0x2/0x3 达妙反馈帧计数 */

/* 自瞄开关：0=遥控器摇杆，1=USART1 绝对目标角（同时控制 Data.c 的自瞄串口收发） */
#define GIMBAL_USE_AIM  1

#if GIMBAL_USE_AIM
/* 自瞄目标与在线调参量（角度单位 rad，前馈力矩单位 Nm；volatile 均可在线写） */
extern float aim_yaw, aim_pitch;                 /* 本拍目标角 */
extern float aim_start_yaw, aim_start_pitch;     /* 进 BACK 时的编码器角 */
extern float aim_acc_yaw, aim_acc_pitch;         /* 目标相对起点的偏移（仅调试） */
extern volatile float aim_yaw_kp, aim_yaw_kd;             /* yaw 环 KP / KD */
extern volatile float aim_pitch_kp, aim_pitch_kd;         /* pitch 环 KP / KD */
extern volatile float aim_pitch_int_ki, aim_pitch_int_min, aim_pitch_int_max; /* 积分增益与限幅 */
extern volatile float aim_pitch_int_gate, aim_pitch_int_out;                  /* 积分门限与当前输出 */
extern float pitch_grav_tab[9];                          /* 重力前馈表(0.40~1.20 rad 线性插值) */
extern volatile uint8_t pitch_grav_tab_en;               /* 1=用角度前馈表，0=固定 -7.5 */
extern volatile uint8_t pitch_grav_cal_cmd;              /* 写 1 启动标定，写 2 中止 */
extern volatile uint8_t pitch_grav_cal_state, pitch_grav_cal_step; /* 状态(0闲/1中/2成/3止)与步号 */
extern volatile uint8_t pitch_manual_en;                 /* 1=手动测试覆盖 pitch 目标（测完归 0） */
extern volatile float pitch_manual_target;
extern volatile uint8_t aim_active;                      /* 1=BACK 当前处于自瞄接管，0=摇杆手动 */
extern volatile float man_pitch_kp, man_pitch_kd, man_pitch_torq;  /* BACK 手动 pitch 环参数 */
extern volatile float man_yaw_kp, man_yaw_kd;                      /* BACK 手动 yaw 环参数 */
extern volatile float man_pitch_target, man_yaw_target;            /* BACK 手动当前目标角(rad) */
#endif

/* 假目标开关：1=强制用 aim_test_*（甩开上位机测位置环，调完改回 0） */
#define GIMBAL_TEST_TARGET  0
extern float aim_test_yaw, aim_test_pitch;   /* 假目标 yaw / pitch (rad) */

/* 遥控数据源：0=VT13 图传，1=DT7（status 含义一致：0=停 1=BACK 2=FRONT） */
#define GIMBAL_RC_SOURCE  1

#if GIMBAL_RC_SOURCE == 0
#define GIMBAL_RC  VT13_data_rc
#else
#define GIMBAL_RC  data_rc
#endif

#endif
