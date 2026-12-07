#include "Gimbal.h"
#include "cmsis_os.h"
#include "struct_typedef.h"
#include "motor.h"
#include "UART_miniPC.h"
#include "VT13_rc_ctrl.h"
#include "dm_imu.h"
#include "CAN_receive.h"
#include "Chassis.h"
#include "remote_control.h"
#define rad2angle 57.29577951308402f
extern data_g2c_gimbal_t data_g2c_gimbal;
extern data_ins_t data_ins;
extern data_motor_t data_motor;
extern data_rc_t data_rc;
extern VT13_data_rc_t VT13_data_rc;
extern RC_ctrl_t rc_ctrl;
extern data_referee_t data_referee;
extern data_miniPC_aim_send_t data_miniPC_aim_send ;
extern data_miniPC_aim_send_t data_miniPC_nav_send ;
extern data_c2g_gimbal_t data_c2g_gimbal;
extern data_c2g_chassis_t data_c2g_chassis;

/* 云台俯仰模式, 全局可读, 默认 ZERO */
gimbal_mode_e gimbal_mode = GIMBAL_MODE_ZERO;

void Gimbal_Task(void const * argument)
{
    /* ---------------- 云台模式状态机 ----------------
     * ZERO       : 禁用两个电机(默认)
     * FRONT      : 1 号角度 (pos1 = 0)
     * BACK       : 2 号角度 (pos2)
     * FRONT2BACK : 从 FRONT 往 BACK 切换的过渡态
     * BACK2FRONT : 从 BACK 往 FRONT 切换的过渡态
     *
     * 切换规则(status_gimbal 由遥控器拨杆给出):
     *   0 -> 1 : 进入 BACK2FRONT, 当 pos <  0.0 后切到 FRONT
     *   1 -> 2 : 进入 FRONT2BACK, 当 pos >  1.1 后切到 BACK
     *   其它    : 按 status_gimbal 直接落到 ZERO / FRONT / BACK
     *
     * 所有切换条件都写在对应状态的 case 内部, 每个状态自带"何时离开"的判断
     */
    static uint8_t last_status = 0;

    while (1)
    {
    uint8_t status = VT13_data_rc.status_gimbal;
    float   pos    = data_motor.Pit_motor_measure[1].pos;

    /* 按当前模式输出；所有切换条件(status 跳变 / pos 到达)都写在各状态内部 */
    switch (gimbal_mode)
    {
        case GIMBAL_MODE_ZERO:
            DM_motor_disable(&hcan1, 0x1);
            DM_motor_disable(&hcan1, 0x2);
            /* status 跳变: 0->1 进过渡态往回走, 其它直接对齐 */
            if (status != last_status)
            {
                if (last_status == 0 && status == 1)
                {
                    gimbal_mode = GIMBAL_MODE_BACK2FRONT;
                }
                else if (status == 1)
                {
                    gimbal_mode = GIMBAL_MODE_FRONT;
                }
                else if (status == 2)
                {
                    gimbal_mode = GIMBAL_MODE_BACK;
                }
            }
            break;

        case GIMBAL_MODE_FRONT:
            if (data_motor.Pit_motor_measure[0].err == 0) DM_motor_enable(&hcan1, 0x1);
            if (data_motor.Pit_motor_measure[1].err == 0) DM_motor_enable(&hcan1, 0x2);
            DM_motor_MIT_ctrl(&hcan1, 0x1, 0, 0, 0, 0, 0);
            DM_motor_MIT_ctrl(&hcan1, 0x2, -0.0536f, -0.1f, 5.0f, 1.0f, -0.8f);
            /* status 跳变: 1->2 进过渡态往后走, 其它直接对齐 */
            if (status != last_status)
            {
                if (last_status == 1 && status == 2)
                {
                    gimbal_mode = GIMBAL_MODE_FRONT2BACK;
                }
                else if (status == 0)
                {
                    gimbal_mode = GIMBAL_MODE_ZERO;
                }
                else if (status == 2)
                {
                    gimbal_mode = GIMBAL_MODE_BACK;
                }
            }
            break;

        case GIMBAL_MODE_BACK:
            if (data_motor.Pit_motor_measure[0].err == 0) DM_motor_enable(&hcan1, 0x1);
            if (data_motor.Pit_motor_measure[1].err == 0) DM_motor_enable(&hcan1, 0x2);
            DM_motor_MIT_ctrl(&hcan1, 0x1, 0, 0, 0, 0, 0);
            DM_motor_MIT_ctrl(&hcan1, 0x2, 1.11906f, 0.1f, 5.0f, 1.0f, 0.8f);
            /* status 跳变: 按新状态直接对齐 */
            if (status != last_status)
            {
                if (status == 0)
                {
                    gimbal_mode = GIMBAL_MODE_ZERO;
                }
                else if (status == 1)
                {
                    gimbal_mode = GIMBAL_MODE_FRONT;
                }
            }
            break;

        case GIMBAL_MODE_BACK2FRONT:
            /* 从大角度往 0 走, 直到 pos < 0 再切到 FRONT */
            if (data_motor.Pit_motor_measure[0].err == 0) DM_motor_enable(&hcan1, 0x1);
            if (data_motor.Pit_motor_measure[1].err == 0) DM_motor_enable(&hcan1, 0x2);
            DM_motor_MIT_ctrl(&hcan1, 0x1, 0, 0, 0, 0, 0);
            DM_motor_MIT_ctrl(&hcan1, 0x2, -0.0536f, -0.1f, 5.0f, 1.0f, -0.8f);
            if (status != last_status)
            {
                /* 过渡中 status 又变: 按新状态直接对齐(不再进另一个过渡态) */
                if (status == 0)
                {
                    gimbal_mode = GIMBAL_MODE_ZERO;
                }
                else if (status == 1)
                {
                    gimbal_mode = GIMBAL_MODE_FRONT;
                }
                else if (status == 2)
                {
                    gimbal_mode = GIMBAL_MODE_BACK;
                }
            }
            else if (pos < 0.0f)
            {
                gimbal_mode = GIMBAL_MODE_FRONT;
            }
            break;

        case GIMBAL_MODE_FRONT2BACK:
            /* 从 0 往大角度走, 直到 pos > 1.1 再切到 BACK */
            if (data_motor.Pit_motor_measure[0].err == 0) DM_motor_enable(&hcan1, 0x1);
            if (data_motor.Pit_motor_measure[1].err == 0) DM_motor_enable(&hcan1, 0x2);
            DM_motor_MIT_ctrl(&hcan1, 0x1, 0, 0, 0, 0, 0);
            DM_motor_MIT_ctrl(&hcan1, 0x2, 1.11906f, 0.1f, 5.0f, 1.0f, 0.8f);
            if (status != last_status)
            {
                /* 过渡中 status 又变: 按新状态直接对齐(不再进另一个过渡态) */
                if (status == 0)
                {
                    gimbal_mode = GIMBAL_MODE_ZERO;
                }
                else if (status == 1)
                {
                    gimbal_mode = GIMBAL_MODE_FRONT;
                }
                else if (status == 2)
                {
                    gimbal_mode = GIMBAL_MODE_BACK;
                }
            }
            else if (pos > 1.1f)
            {
                gimbal_mode = GIMBAL_MODE_BACK;
            }
            break;

        default:
            gimbal_mode = GIMBAL_MODE_ZERO;
            break;
    }

    /* 只在检测到跳变时更新, 与原逻辑保持一致 */
    if (status != last_status)
    {
        last_status = status;
    }

    osDelay(5);
    }
}
