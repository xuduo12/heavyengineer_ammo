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

/* 浜戝彴淇话妯″紡, 鍏ㄥ眬鍙(渚夸簬璋冭瘯鍣ㄨ瀵?/鍏跺畠妯″潡璇诲彇), 榛樿 ZERO */
gimbal_mode_e gimbal_mode = GIMBAL_MODE_ZERO;

void Gimbal_Task(void const * argument)
{
    /* ---------------- 浜戝彴妯″紡鐘舵?佹満 ----------------
     * ZERO       : 绂佺敤涓や釜鐢垫満(榛樿)
     * FRONT      : 1 鍙疯搴? (pos1 = 0)
     * BACK       : 2 鍙疯搴? (pos2)
     * FRONT2BACK : 浠? FRONT 寰? BACK 鍒囨崲鐨勮繃娓℃??
     * BACK2FRONT : 浠? BACK 寰? FRONT 鍒囨崲鐨勮繃娓℃??
     *
     * 鍒囨崲瑙勫垯(status_gimbal 鐢遍仴鎺у櫒鎷ㄦ潌缁欏嚭):
     *   0 -> 1 : 杩涘叆 BACK2FRONT, 褰? pos <  0.0 鍚庡垏鍒? FRONT
     *   1 -> 2 : 杩涘叆 FRONT2BACK, 褰? pos >  1.1 鍚庡垏鍒? BACK
     *   鍏跺畠    : 鎸? status_gimbal 鐩存帴钀藉埌 ZERO / FRONT / BACK
     */
    static uint8_t last_status = 0;

    while (1)
    {
    uint8_t  status = VT13_data_rc.status_gimbal;
    float    pos    = data_motor.Pit_motor_measure[1].pos;

    /* 1. status_gimbal 鍙戠敓鍙樺寲鏃跺喅瀹氳繘鍏ュ摢涓ā寮? */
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
            /* 鍏跺畠璺冲彉(鍚洖 0): 鐩存帴瀵归綈鍒扮洰鏍囩姸鎬? */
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

    /* 2. 杩囨浮鎬佸湪鍒拌揪鐩爣瑙掑害鍚庤浆涓虹ǔ鎬? */
    if (gimbal_mode == GIMBAL_MODE_BACK2FRONT && pos < 0.0f)
    {
        gimbal_mode = GIMBAL_MODE_FRONT;
    }
    else if (gimbal_mode == GIMBAL_MODE_FRONT2BACK && pos > 1.1f)
    {
        gimbal_mode = GIMBAL_MODE_BACK;
    }

    /* 3. 鎸夊綋鍓嶆ā寮忚緭鍑? */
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
            DM_motor_MIT_ctrl(&hcan1, 0x2, -0.0536f, -0.1f, 50.0f, 1.0f, -0.8f);
            break;

        case GIMBAL_MODE_BACK:
            if (data_motor.Pit_motor_measure[0].err == 0) DM_motor_enable(&hcan1, 0x1);
            if (data_motor.Pit_motor_measure[1].err == 0) DM_motor_enable(&hcan1, 0x2);
            DM_motor_MIT_ctrl(&hcan1, 0x1, 0, 0, 0, 0, 0);
            DM_motor_MIT_ctrl(&hcan1, 0x2, 1.11906f, 0.1f, 50.0f, 1.0f, 0.8f);
            break;

        case GIMBAL_MODE_BACK2FRONT:
            /* 浠庡ぇ瑙掑害寰? 0 璧?, 鐩村埌 pos < 0 鍐嶄氦缁? FRONT */
            if (data_motor.Pit_motor_measure[0].err == 0) DM_motor_enable(&hcan1, 0x1);
            if (data_motor.Pit_motor_measure[1].err == 0) DM_motor_enable(&hcan1, 0x2);
            DM_motor_MIT_ctrl(&hcan1, 0x1, 0, 0, 0, 0, 0);
            DM_motor_MIT_ctrl(&hcan1, 0x2, -0.0536f, -0.1f, 5.0f, 1.0f, -0.8f);
            break;

        case GIMBAL_MODE_FRONT2BACK:
            /* 浠? 0 寰?澶ц搴﹁蛋, 鐩村埌 pos > 1.1 鍐嶄氦缁? BACK */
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
