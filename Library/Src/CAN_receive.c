#include "CAN_receive.h"
#include "motor.h"
#include "Link.h"
extern data_motor_t data_motor;
extern volatile uint32_t gimbal_fb_cnt[3];   /* Gimbal.c 的达妙反馈计数（上电等待反馈用） */
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
/* 摩擦轮 CAN 反馈在线判据：每收到一帧 0x201~0x206 刷新时刻并计数（Gimbal.c 用） */
volatile uint32_t ammo_fric_fb_last_ms = 0;
volatile uint32_t ammo_fric_fb_cnt     = 0;
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK)
        return;

    /* 板间通信(0x500~0x533)：交给 Link 处理，中断里只把数据放进队列，不做复杂处理 */
    Link_RxIsr(hcan == &hcan1 ? 1U : 2U, (uint16_t)rx_header.StdId, rx_data, (size_t)rx_header.DLC, HAL_GetTick());
    if(hcan == &hcan1)
    {//回去的id按照实际修改
        if (rx_header.StdId >= 0x201u && rx_header.StdId <= 0x206u)
        {
            ammo_fric_fb_last_ms = HAL_GetTick();
            ammo_fric_fb_cnt++;
        }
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
            case 0x207: DJ_motor_fbdata(&data_motor.Trigger_motor_measure, rx_data); break;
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
