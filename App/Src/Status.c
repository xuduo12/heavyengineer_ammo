#include "Status.h"
extern data_rc_t data_rc;
extern data_motor_t data_motor;
extern data_ins_t data_ins;
extern data_g2c_gimbal_t data_g2c_gimbal;
extern data_g2c_chassis_t data_g2c_chassis;
extern data_c2g_gimbal_t data_c2g_gimbal;
extern data_referee_t data_referee;
extern data_miniPC_t data_miniPC;
ammo_state_t ammo_state = AMMO_ZERO;
pid_type_def pid_chassis[4];
uint16_t ecd;
#define PITCH_WAIT_TICKS 50 /* shooting后等待的拍数再判定转速，1拍 = 10ms */
#define BACK_TICKS 50       /* 退弹倒转执行50拍（500ms），1拍 = 10ms */
#define STALL_RPM (-40)     /* 转速高于该值视为卡弹（目标 -300rpm） */
#define STALL_TICKS 3       /* 需连续STALL_TICKS拍都满足才判定卡弹 */
#define STALL_MAX 3         /* 连续卡弹STALL_MAX次后停车保护 */
static uint16_t pitch_ticks = 0;
static uint16_t back_ticks = 0;
static uint16_t stall_ticks = 0;
static uint16_t stall_cnt = 0;
void Ammo_Task()
{
    PID_init(&pid_chassis[2], 12.0f, 0.2f, 2.0f, 0.0f, 8000.0f);
    while(1)
    {
        switch (ammo_state)
        {
        case AMMO_ZERO:
            DJ_124_ctrl(&hcan1, 0x1FF, 0, 0, 0, 0);
            if(data_rc.status_chassis == 2)
            {
                pitch_ticks = 0;                    /* 进入shooting，重新计拍 */
                back_ticks = 0;                     /* 同步清零退弹计数 */
                stall_ticks = 0;
                stall_cnt = 0;
                /* 清PID中间量，避免上一次的积分残留导致起步猛冲 */
                pid_chassis[2].iout = 0.0f;
                pid_chassis[2].error = 0.0f;
                ammo_state = AMMO_SHOOTING;
            }
            break;
        case AMMO_SHOOTING:
            DJ_124_ctrl_vel(&hcan1, 0x1FF, pid_chassis, data_motor.Chassis_motor_measure, 0, 0, -1000, 0);
            pitch_ticks++;                          /* 记录已运行拍数，每拍 10ms */
            if(pitch_ticks > PITCH_WAIT_TICKS)      /* 等PITCH_WAIT_TICKS拍（500ms）后再判定转速 */
            {
                if(data_motor.Chassis_motor_measure[2].speed_rpm > STALL_RPM)
                {
                    stall_ticks++;                  /* 连续计数，单拍穿越不判卡弹 */
                    if(stall_ticks >= STALL_TICKS)
                    {
                        back_ticks = 0;             /* 进入退弹，重新计拍 */
                        stall_ticks = 0;
                        ammo_state = AMMO_BACK;
                    }
                }
                else
                {
                    stall_ticks = 0;                /* 转速正常，打断卡弹判断 */
                }
            }
            if(data_rc.status_chassis == 1) ammo_state = AMMO_ZERO;
            break;
        case AMMO_BACK:
            DJ_124_ctrl_vel(&hcan1, 0x1FF, pid_chassis, data_motor.Chassis_motor_measure, 0, 0, 600, 0);
            back_ticks++;                           /* 记录已退弹拍数，每拍 10ms */
            if(back_ticks >= BACK_TICKS)            /* 退弹执行BACK_TICKS拍（500ms）后回到shooting正转 */
            {
                pitch_ticks = 0;                    /* 重新进入shooting，重新计拍 */
                back_ticks = 0;                     /* 退弹计数清零 */
                stall_ticks = 0;
                stall_cnt++;
                if(stall_cnt >= STALL_MAX)          /* 连续卡弹多次，停车保护，避免来回顶弹 */
                {
                    stall_cnt = 0;
                    ammo_state = AMMO_ZERO;
                }
                else
                {
                    ammo_state = AMMO_SHOOTING;
                }
            }
            if(data_rc.status_chassis == 1) ammo_state = AMMO_ZERO;
            break;
        default:
            break;
        }
        osDelay(10);
    }
}
