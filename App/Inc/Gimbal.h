#ifndef GIMBAL_H
#define GIMBAL_H
#include "main.h"
#include "cmsis_os.h"
#include "remote_control.h"

/* 云台模式：ZERO=停，FRONT=前向，BACK=后向，另外两个是前后切换的过渡态 */
typedef enum
{
    GIMBAL_MODE_ZERO = 0,
    GIMBAL_MODE_FRONT,
    GIMBAL_MODE_BACK,
    GIMBAL_MODE_FRONT2BACK,
    GIMBAL_MODE_BACK2FRONT
} gimbal_mode_e;

extern gimbal_mode_e gimbal_mode;           /* 当前模式，由 Gimbal_Task 维护 */
extern volatile uint32_t gimbal_fb_cnt[3];  /* 0x1/0x2/0x3 三个达妙电机的反馈帧计数（CAN 中断里加 1） */

/* 自瞄开关：1=用上位机 USART1 发的目标角，0=只用遥控器摇杆 */
#define GIMBAL_USE_AIM  1

#if GIMBAL_USE_AIM
/* 自瞄相关变量，全部 online 可调（角度 rad，力矩 Nm） */
extern float aim_yaw, aim_pitch;            /* 当前目标角 */
extern float aim_start_yaw, aim_start_pitch;/* 进 BACK 时的编码器角 */
extern float aim_acc_yaw, aim_acc_pitch;    /* 目标相对起点的偏移（调试用） */
extern volatile float aim_yaw_kp, aim_yaw_kd;             /* yaw 环 KP / KD */
extern volatile float aim_pitch_kp, aim_pitch_kd;         /* pitch 环 KP / KD（kp=500 为达妙 MIT kp 上限；kd=2.8） */
extern volatile float aim_pitch_int_ki, aim_pitch_int_min, aim_pitch_int_max; /* pitch 积分增益 Nm/(rad·s)（每拍乘 5ms 周期）与限幅(Nm) */
extern volatile float aim_pitch_int_gate, aim_pitch_int_out;                  /* pitch 积分门限（|err|<gate 才累加/保持）与当前输出 */
extern volatile float aim_pitch_int_idb;                                      /* pitch 积分保持死区(rad)：|err|<=该值时积分力矩保持不变（不累加） */
extern float pitch_grav_tab[9];                          /* 有摩擦轮反馈时的重力前馈表（0.82~1.30 rad，9 点等距 0.06 rad，线性插值；表外取端点值） */
extern float pitch_grav_tab_nofb[9];                     /* 无摩擦轮反馈（无头负载）时的重力前馈表（同节点） */
extern volatile uint8_t pitch_grav_tab_en;               /* 1=用重力前馈表，0=用固定值 -7.5 Nm */
extern volatile uint32_t grav_fric_fb_timeout_ms;        /* 摩擦轮 CAN 反馈在线判定的超时(ms)，默认 100 */
extern volatile uint8_t grav_fric_fb_ok;                 /* 观测：1=摩擦轮反馈在线（走 pitch_grav_tab），0=离线（走 pitch_grav_tab_nofb） */
extern volatile uint8_t pitch_grav_cal_cmd;              /* 写 1 开始标定，写 2 中止 */
extern volatile uint8_t pitch_grav_cal_state, pitch_grav_cal_step; /* 状态(0闲/1中/2成/3止)与步号 */
extern volatile uint8_t pitch_manual_en;                 /* 1=手动指定的 pitch 目标生效 */
extern volatile float pitch_manual_target;
extern volatile uint8_t aim_active;                      /* 1=BACK 模式下正在自瞄，0=摇杆手动 */
extern volatile float man_pitch_kp, man_pitch_kd, man_pitch_torq;  /* BACK 手动 pitch 环参数 */
extern volatile float man_yaw_kp, man_yaw_kd;                      /* BACK 手动 yaw 环参数 */
extern volatile float man_pitch_target, man_yaw_target;            /* BACK 手动当前目标角(rad) */

/* 滑模力控（SMC）：编译期默认由 Gimbal.c 的 GIMBAL_AIM_SMC_MODE 决定；
 * 运行时写 aim_smc_en = 1 切 SMC 自瞄，写 0 回原 MIT 位置环 */
extern volatile uint8_t aim_smc_en;
extern volatile float aim_smc_lam, aim_smc_K, aim_smc_phi;
extern volatile float aim_smc_J, aim_smc_Jp, aim_smc_b, aim_smc_fc;
#endif

/* 遥控数据源：0=VT13 图传，1=DT7 遥控器（status 含义：0=停 1=BACK 2=FRONT） */
#define GIMBAL_RC_SOURCE  1

#if GIMBAL_RC_SOURCE == 0
#define GIMBAL_RC  VT13_data_rc
#else
#define GIMBAL_RC  data_rc
#endif

#endif
