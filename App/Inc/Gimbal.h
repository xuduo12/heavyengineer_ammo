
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

/* ==========================================================================
 * 自瞄开关：0=用遥控器摇杆控制，1=用 USART1 自瞄目标角控制
 * （同时决定 Data.c 里要不要初始化/轮询 USART1 自瞄接收）
 * ========================================================================== */
#define GIMBAL_USE_AIM  1

#if GIMBAL_USE_AIM
/* 自瞄调试与在线调参量（绝对角单位均为 rad） */
extern float aim_yaw, aim_pitch;                 /* 本拍下发的目标角 */
extern float aim_start_yaw, aim_start_pitch;     /* 进 BACK 时的起点参考 */
extern float aim_acc_yaw, aim_acc_pitch;         /* 目标相对起点的偏移 */
extern volatile float aim_yaw_kp, aim_yaw_kd;             /* yaw 环 KP/KD */
extern volatile float aim_pitch_kp, aim_pitch_kd;         /* pitch 环 KP/KD */
extern volatile float aim_pitch_int_ki, aim_pitch_int_min, aim_pitch_int_max;
extern volatile float aim_pitch_int_gate, aim_pitch_int_out;
extern float pitch_grav_tab[9];                          /* pitch 角度重力前馈表(Nm) */
extern volatile uint8_t pitch_grav_tab_en;               /* 1=启用角度前馈表 */
extern volatile uint8_t pitch_grav_cal_cmd;              /* 写1启动标定 写2中止 */
extern volatile uint8_t pitch_grav_cal_state, pitch_grav_cal_step;
extern volatile uint8_t pitch_manual_en;                 /* 1=手动指定 pitch 测试目标 */
extern volatile float pitch_manual_target;
#endif

/* ==========================================================================
 * 调参用：假赋值目标（甩开上位机，只看 MIT 位置环跟随）
 *   1 = 生效：aim_yaw/aim_pitch 直接取 aim_test_yaw / aim_test_pitch
 *   0 = 正常用自瞄数据
 * 两个 test 变量是全局的，可用 EmberProbe / 调试器实时改，不用重新烧录。
 * 调完参数记得改回 0。
 * ========================================================================== */
#define GIMBAL_TEST_TARGET  0
extern float aim_test_yaw;      /* 假目标：yaw  (弧度) */
extern float aim_test_pitch;    /* 假目标：pitch(弧度) */

/* ==========================================================================
 * 遥控器遥控数据源
 *   0 = VT13（图传链路，USART6 上的 0xA9/0x53 帧）
 *   1 = DT7（remote_control.c 的 RC_ctrl_t）
 * 两个数据源的 status 含义一致：0=停 1=BACK 2=FRONT
 * ========================================================================== */
#define GIMBAL_RC_SOURCE  1

#if GIMBAL_RC_SOURCE == 0
#define GIMBAL_RC  VT13_data_rc
#else
#define GIMBAL_RC  data_rc
#endif

#endif
