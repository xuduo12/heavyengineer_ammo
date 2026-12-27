#include "CAN_receive.h"
#include "motor.h"
#include "dm_imu.h"
#include "Ammo.h"
#include "Link.h"
extern data_motor_t data_motor;
extern volatile uint32_t gimbal_fb_cnt[3];   /* Gimbal.c 的达妙反馈计数（上电等待反馈用） */
extern volatile int32_t  trigger_pos_counts; /* Ammo.c 的拨盘多圈累计位置（编码器格），在本文件 ISR 里累加 */
extern data_g2c_gimbal_t data_g2c_gimbal;
extern data_g2c_chassis_t data_g2c_chassis;
extern data_c2g_gimbal_t data_c2g_gimbal;
extern data_c2g_chassis_t data_c2g_chassis;
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
        return;

    /* 板间通信(0x500~0x533): 交给 RobotC2C 分片重组?
     * 中断里只复制入队, 不解码?不执行动作? */
    Link_RxIsr(hcan == &hcan1 ? 1U : 2U, (uint16_t)rx_header.StdId, rx_data, (size_t)rx_header.DLC, HAL_GetTick());
    if(hcan == &hcan1)
    {//回去的id按照实际修改
        switch (rx_header.StdId)
        {
            case 0x201: DJ_motor_fbdata(&data_motor.Ammo_motor_measure[0], rx_data); break;	
            case 0x202: DJ_motor_fbdata(&data_motor.Ammo_motor_measure[1], rx_data); break;	
            case 0x203: DJ_motor_fbdata(&data_motor.Ammo_motor_measure[2], rx_data); break;	
            case 0x204: DJ_motor_fbdata(&data_motor.Ammo_motor_measure[3], rx_data); break;	
            case 0x205: DJ_motor_fbdata(&data_motor.Ammo_motor_measure[4], rx_data); break;
            case 0x206: DJ_motor_fbdata(&data_motor.Ammo_motor_measure[5], rx_data); break;
            default: break;
        }
    }
    else if(hcan == &hcan2)
    {
        switch (rx_header.StdId)
        {
            /* 拨盘电机: 反馈 0x207, 控制帧走 CAN2 的 0x1FF 第 3 槽 */
            case 0x207:
            {
                DJ_motor_fbdata(&data_motor.Trigger_motor_measure, rx_data);
                /* 在 1kHz CAN 中断里做差分解卷绕累计位置：单拍增量远小于半圈 4096，避免任务周期抖动造成位置丢圈 */
                static uint16_t trig_last_ecd = 0;
                static uint8_t  trig_ecd_init = 0;
                uint16_t ecd_now = data_motor.Trigger_motor_measure.ecd;
                if (!trig_ecd_init) { trig_last_ecd = ecd_now; trig_ecd_init = 1; }
                int32_t d_ecd = (int32_t)ecd_now - (int32_t)trig_last_ecd;
                if (d_ecd > 4096)        d_ecd -= 8192;
                else if (d_ecd < -4096)  d_ecd += 8192;
                trigger_pos_counts += d_ecd;
                trig_last_ecd = ecd_now;
            }
            break;
            case 0x11: DM_motor_fbdata(&data_motor.Pit_motor_measure[0], rx_data); gimbal_fb_cnt[0]++; break;
            case 0x12: DM_motor_fbdata(&data_motor.Pit_motor_measure[1], rx_data); gimbal_fb_cnt[1]++; break;
            case 0x13: DM_motor_fbdata(&data_motor.Pit_motor_measure[2], rx_data); gimbal_fb_cnt[2]++; break;
            default: break;
        }
    }
}

/**
  * @brief can过滤器初始化
  * @return none 
  */
void can_filter_init(void)
{

    CAN_FilterTypeDef can_filter_st;
    can_filter_st.FilterActivation = ENABLE;
    can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_st.FilterIdHigh = 0x0000;
    can_filter_st.FilterIdLow = 0x0000;
    can_filter_st.FilterMaskIdHigh = 0x0000;
    can_filter_st.FilterMaskIdLow = 0x0000;
    can_filter_st.FilterBank = 0;
    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;
    HAL_CAN_ConfigFilter(&hcan1, &can_filter_st);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);


    can_filter_st.SlaveStartFilterBank = 14;
    can_filter_st.FilterBank = 14;
    HAL_CAN_ConfigFilter(&hcan2, &can_filter_st);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
}
