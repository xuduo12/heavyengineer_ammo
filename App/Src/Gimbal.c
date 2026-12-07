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
     * FRONT      : 1 号角度
     * BACK       : 2 号角度
     * FRONT2BACK : FRONT -> BACK 的过渡态, pos > 1.1 后落到 BACK
     * BACK2FRONT : BACK -> FRONT 的过渡态, pos < 0.0 后落到 FRONT
     *
     * 每个状态自己判断何时离开:
     *   status 变化决定进哪个过渡态/稳态, pos 决定过渡态何时结束
     */
    static uint8_t last_status = 0;
    static gimbal_mode_e prev_mode = GIMBAL_MODE_ZERO;
    /* BACK 状态的 IMU/电机基准, 进入 BACK 时记录 */
    static float pitch_imu0 = 0.0f;
    static float pitch_pos0 = 0.0f;
    /* FRONT2BACK 过渡态的基准: 进入时的 IMU 角度与 0x1 电机位置 */
    static float f2b_imu0 = 0.0f;
    static float f2b_pos0 = 0.0f;
    static float f2b_target = 0.0f;
    DM_motor_enable(&hcan1, 0x1);
    DM_motor_enable(&hcan1, 0x2);
    while (1)
    {
    uint8_t status = VT13_data_rc.status_gimbal;
    float   pos    = data_motor.Pit_motor_measure[1].pos;

    /* 进入 BACK 时记录基准:
     *   pitch_imu0 : 当前 IMU pitch 角度(欧拉角, 度) —— 仅作参考/调试
     *   pitch_pos0 : 当前 0x1 电机位置(弧度)
     * 摇杆积分 angle_pitch 是相对 imu0 的偏移量(度), 换算成弧度后叠加到 pos0 */
    if (gimbal_mode == GIMBAL_MODE_BACK && prev_mode != GIMBAL_MODE_BACK)
    {
        pitch_imu0 = data_ins.pitch;                        /* IMU 角度(度) */
        pitch_pos0 = data_motor.Pit_motor_measure[0].pos;   /* 0x1 电机位置(弧度) */
        VT13_data_rc.angle_pitch = 0.0f;                    /* 偏移从 0 开始 */
    }

    /* 进入 FRONT2BACK 时记录基准, 过渡过程中把 IMU pitch 维持在进入时的值 */
    if (gimbal_mode == GIMBAL_MODE_FRONT2BACK && prev_mode != GIMBAL_MODE_FRONT2BACK)
    {
        f2b_imu0   = data_ins.pitch;                        /* 进入时 IMU 角度(度) */
        f2b_pos0   = data_motor.Pit_motor_measure[0].pos;   /* 进入时 0x1 电机位置(弧度) */
        f2b_target = f2b_pos0;
    }

    prev_mode = gimbal_mode;

    switch (gimbal_mode)
    {
        case GIMBAL_MODE_ZERO:
            DM_motor_enable(&hcan1, 0x1);
            DM_motor_enable(&hcan1, 0x2);
            DM_motor_MIT_ctrl(&hcan1, 0x1, 0, 0, 0, 0, 0);
            DM_motor_MIT_ctrl(&hcan1, 0x2, 0, 0, 0, 0, 0);
            /* 变 1 往回走进 BACK2FRONT, 变 2 直接对齐 BACK */
            if (status != last_status)
            {
                if (status == 1)
                {
                    gimbal_mode = GIMBAL_MODE_BACK2FRONT;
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
            DM_motor_MIT_ctrl(&hcan1, 0x1, 0, 0, 20.0f, 1.0f, -0.5f);
            DM_motor_MIT_ctrl(&hcan1, 0x2, -0.00858f, 0, 200.0f, 5.0f, -1.8f);
            /* 变 2 往后走进 FRONT2BACK, 变 0 停 */
            if (status != last_status)
            {
                if (status == 2)
                {
                    gimbal_mode = GIMBAL_MODE_FRONT2BACK;
                }
                else if (status == 0)
                {
                    gimbal_mode = GIMBAL_MODE_ZERO;
                }
            }
            break;

        case GIMBAL_MODE_BACK:
            if (data_motor.Pit_motor_measure[0].err == 0) DM_motor_enable(&hcan1, 0x1);
            if (data_motor.Pit_motor_measure[1].err == 0) DM_motor_enable(&hcan1, 0x2);
            {
                /* 摇杆积分出的是"相对进入 BACK 时的 IMU 角度偏移量", 单位: 度
                 * 电机位置是弧度: 偏移弧度 = 偏移度 * PI / 180
                 * 电机目标位置 = 进入时的电机位置 pos0 + 偏移弧度
                 *
                 * 这里只读 angle_pitch。VT13_read_data 是另一个 5ms 任务,
                 * 若在此写回会与其积分互相覆盖导致摇杆不动。 */
                float lo_deg = (0.27752f - pitch_pos0) * (180.0f / 3.14159265f);
                float hi_deg = (1.31285f - pitch_pos0) * (180.0f / 3.14159265f);
                float offset_deg = VT13_data_rc.angle_pitch;

                /* 只在越界时钳位(直接修正积分变量, 让它停在限位上) */
                if (offset_deg > hi_deg)
                {
                    offset_deg = hi_deg;
                    VT13_data_rc.angle_pitch = hi_deg;
                }
                else if (offset_deg < lo_deg)
                {
                    offset_deg = lo_deg;
                    VT13_data_rc.angle_pitch = lo_deg;
                }

                float target = pitch_pos0 + offset_deg * (3.14159265f / 180.0f);
                DM_motor_MIT_ctrl(&hcan1, 0x1, target, 0, 20.0f, 2.0f, 0);
                (void)pitch_imu0;
            }
            DM_motor_MIT_ctrl(&hcan1, 0x2, 1.11906f, 0, 500.0f, 5.0f, 3.5f);
            /* 变 1 往回走进 BACK2FRONT, 变 0 停 */
            if (VT13_data_rc.status_ammo == 1)
            {
                gimbal_mode = GIMBAL_MODE_DIAOSHE;
            }
            if (status != last_status)
            {
                if (status == 1)
                {
                    gimbal_mode = GIMBAL_MODE_BACK2FRONT;
                }
                else if (status == 0)
                {
                    gimbal_mode = GIMBAL_MODE_ZERO;
                }
            }
            break;

        case GIMBAL_MODE_BACK2FRONT:
            /* 往回走到 pos < 0 后落到 FRONT */
            if (data_motor.Pit_motor_measure[0].err == 0) DM_motor_enable(&hcan1, 0x1);
            if (data_motor.Pit_motor_measure[1].err == 0) DM_motor_enable(&hcan1, 0x2);
            DM_motor_MIT_ctrl(&hcan1, 0x1, 0.1f, 0, 5.0f, 1.0f, 0);
            DM_motor_MIT_ctrl(&hcan1, 0x2, -0.00858f, -0.1f, 7.0f, 4.0f, -0.7f);
            if (pos < 0.1f)
            {
                gimbal_mode = GIMBAL_MODE_FRONT;
            }
            else if (status != last_status)
            {
                /* 过渡中改拨: 变 2 直接对齐 BACK, 变 0 停 */
                if (status == 2)
                {
                    gimbal_mode = GIMBAL_MODE_FRONT2BACK;
                }
                else if (status == 0)
                {
                    gimbal_mode = GIMBAL_MODE_ZERO;
                }
            }
            break;

        case GIMBAL_MODE_FRONT2BACK:
            /* 往后走到 pos > 1.1 后落到 BACK */
            if (data_motor.Pit_motor_measure[0].err == 0) DM_motor_enable(&hcan1, 0x1);
            if (data_motor.Pit_motor_measure[1].err == 0) DM_motor_enable(&hcan1, 0x2);
            {
                /* 保持 IMU pitch 不变:
                 *   imu_err_deg = 当前 IMU 角度 - 进入时的 IMU 角度
                 *   IMU 是度, 电机是弧度: 补偿量 = imu_err_deg * PI / 180
                 *   电机目标 = 进入时的位置 + 补偿量
                 * 符号: IMU pitch 变小(抬头)时需要电机补正, 用负号抵消。
                 * 若实机方向相反, 改这里的 D2R 前的正负即可。 */
                float imu_err_deg = data_ins.pitch - f2b_imu0;
                f2b_target = f2b_pos0 - imu_err_deg * (3.14159265f / 180.0f);

                /* 限位与 BACK 一致: 0.27752 ~ 1.31285 (弧度) */
                if (f2b_target > 1.31285f)
                {
                    f2b_target = 1.31285f;
                }
                else if (f2b_target < 0.27752f)
                {
                    f2b_target = 0.27752f;
                }

                DM_motor_MIT_ctrl(&hcan1, 0x1, f2b_target, 0, 20.0f, 2.0f, 0);
            }
            DM_motor_MIT_ctrl(&hcan1, 0x2, 1.11906f, 0.1f, 7.0f, 4.0f, 0.8f);
            if (pos > 1.1f)
            {
                gimbal_mode = GIMBAL_MODE_BACK;
            }
            else if (status != last_status)
            {
                /* 过渡中改拨: 变 0 停, 变 1 直接对齐 FRONT */
                if (status == 0)
                {
                    gimbal_mode = GIMBAL_MODE_ZERO;
                }
                else if (status == 1)
                {
                    gimbal_mode = GIMBAL_MODE_BACK2FRONT;
                }
            }
            break;

        case GIMBAL_MODE_DIAOSHE:
            /* 吊射: pitch0 到 0.34, pitch1 到 BACK 角度 */
            if (data_motor.Pit_motor_measure[0].err == 0) DM_motor_enable(&hcan1, 0x1);
            if (data_motor.Pit_motor_measure[1].err == 0) DM_motor_enable(&hcan1, 0x2);
            DM_motor_MIT_ctrl(&hcan1, 0x1, 0.3378f, 0, 120.0f, 2.0f, -1.5f);
            DM_motor_MIT_ctrl(&hcan1, 0x2, 1.11906f, 0, 500.0f, 5.0f, 3.5f);
            /* status_ammo 退出 1 时回到 ZERO, 等云台状态机重新分配 */
            if (VT13_data_rc.status_ammo == 0)
            {
                gimbal_mode = GIMBAL_MODE_BACK;
            }
            break;

        default:
            gimbal_mode = GIMBAL_MODE_ZERO;
            break;
    }

    if (status != last_status)
    {
        last_status = status;
    }

    osDelay(5);
    }
}
