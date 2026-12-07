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
     */
    static uint8_t last_status = 0;

    while (1)
    {
    uint8_t  status = VT13_data_rc.status_gimbal;
    float    pos    = data_motor.Pit_motor_measure[1].pos;

    /* 1. status_gimbal 闁告瑦鍨归弫鎾诲矗濡搫顕ч柡鍐硾閸犲懐?瑙勪亢缁绘﹢宕楅妷銉︽喛濞戞搩浜濊啯鐎??? */
    if (status != last_status)
    {
        if (last_status == 0 && status == 1)
        {
            gimbal_mode = GIMBAL_MODE_BACK2FRONT;
        }
        else if (last_status == 1 && status == 2)
        {
            gimbal_mode = GIMBAL_MODE_FRONT2BACK;
        }
        else
        {
            /* 闁稿繗娉涢悾鐘垫崉閸愭彃缍?(闁告凹鍋勫ú? 0): 闁烩晛鐡ㄧ敮瀵??闈涚秺缂嶅牓宕氶幍顔界獥闁哄秴娲ㄦ慨鎼佸箑? */
            switch (status)
            {
                case 0:  gimbal_mode = GIMBAL_MODE_ZERO;  break;
                case 1:  gimbal_mode = GIMBAL_MODE_FRONT; break;
                case 2:  gimbal_mode = GIMBAL_MODE_BACK;  break;
                default: gimbal_mode = GIMBAL_MODE_ZERO;  break;
            }
        }
        last_status = status;
    }

    /* 2. 閺夆晛娲﹀ù顕?骞?娴ｅ憡韬柛鎺撳閹活亪鎯勯鐣屽灱閻熸瑦甯掔?规娊宕ユ惔銈嗙ギ濞戞捁娅ｈ彊闁??? */
    if (gimbal_mode == GIMBAL_MODE_BACK2FRONT && pos < 0.0f)
    {
        gimbal_mode = GIMBAL_MODE_FRONT;
    }
    else if (gimbal_mode == GIMBAL_MODE_FRONT2BACK && pos > 1.1f)
    {
        gimbal_mode = GIMBAL_MODE_BACK;
    }

    /* 3. 闁圭ǹ顦紞瀣礈瀹ュ枺浣割嚕韫囨氨缈婚柛?? */
    switch (gimbal_mode)
    {
        case GIMBAL_MODE_ZERO:
            DM_motor_disable(&hcan1, 0x1);
            DM_motor_disable(&hcan1, 0x2);
            break;

        case GIMBAL_MODE_FRONT:
            if (data_motor.Pit_motor_measure[0].err == 0) DM_motor_enable(&hcan1, 0x1);
            if (data_motor.Pit_motor_measure[1].err == 0) DM_motor_enable(&hcan1, 0x2);
            DM_motor_MIT_ctrl(&hcan1, 0x1, 0, 0, 0, 0, 0);
            DM_motor_MIT_ctrl(&hcan1, 0x2, -0.0536f, -0.1f, 5.0f, 1.0f, -0.8f);
            break;

        case GIMBAL_MODE_BACK:
            if (data_motor.Pit_motor_measure[0].err == 0) DM_motor_enable(&hcan1, 0x1);
            if (data_motor.Pit_motor_measure[1].err == 0) DM_motor_enable(&hcan1, 0x2);
            DM_motor_MIT_ctrl(&hcan1, 0x1, 0, 0, 0, 0, 0);
            DM_motor_MIT_ctrl(&hcan1, 0x2, 1.11906f, 0.1f, 5.0f, 1.0f, 0.8f);
            break;

        case GIMBAL_MODE_BACK2FRONT:
            /* 濞寸姴楠搁妵鍥╂喆閹烘垵顔婄???? 0 閻???, 闁烩晜娼欓崺? pos < 0 闁告劕绉冲锔剧磼? FRONT */
            if (data_motor.Pit_motor_measure[0].err == 0) DM_motor_enable(&hcan1, 0x1);
            if (data_motor.Pit_motor_measure[1].err == 0) DM_motor_enable(&hcan1, 0x2);
            DM_motor_MIT_ctrl(&hcan1, 0x1, 0, 0, 0, 0, 0);
            DM_motor_MIT_ctrl(&hcan1, 0x2, -0.0536f, -0.1f, 5.0f, 1.0f, -0.8f);
            break;

        case GIMBAL_MODE_FRONT2BACK:
            /* 濞??? 0 鐎???濠㈠爢鍡╂健閹艰揪绠掗摂?, 闁烩晜娼欓崺? pos > 1.1 闁告劕绉冲锔剧磼? BACK */
            if (data_motor.Pit_motor_measure[0].err == 0) DM_motor_enable(&hcan1, 0x1);
            if (data_motor.Pit_motor_measure[1].err == 0) DM_motor_enable(&hcan1, 0x2);
            DM_motor_MIT_ctrl(&hcan1, 0x1, 0, 0, 0, 0, 0);
            DM_motor_MIT_ctrl(&hcan1, 0x2, 1.11906f, 0.1f, 5.0f, 1.0f, 0.8f);
            break;

        default:
            gimbal_mode = GIMBAL_MODE_ZERO;
            break;
    }

 		osDelay(5);
 	}
}
