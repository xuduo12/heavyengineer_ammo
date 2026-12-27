#ifndef MOTOR_H
#define MOTOR_H
#include "main.h"
#include "PID.h"

/* 电机 CAN 反馈 ID */
#define CAN_chassis_M1_ID       0x201
#define CAN_chassis_M2_ID       0x202
#define CAN_chassis_M3_ID       0x203
#define CAN_chassis_M4_ID       0x204
#define CAN_YAW_MOTOR_ID        0x205
#define CAN_PIT_MOTOR_ID        0x206
#define CAN_TRIGGER_MOTOR_ID    0x207

/* 达妙电机 MIT 协议的量程 */
#define DM_P_MIN -12.5f
#define DM_P_MAX 12.5f
#define DM_V_MIN -30.0f
#define DM_V_MAX 30.0f
#define DM_KP_MIN 0.0f
#define DM_KP_MAX 500.0f
#define DM_KD_MIN 0.0f
#define DM_KD_MAX 5.0f
#define DM_T_MIN -10.0f
#define DM_T_MAX 10.0f

/**
  * @brief DJ 电机反馈数据（3508/2006/6020 通用）
  */
typedef struct
{
    uint16_t ecd;            /* 编码器角度 */
    int16_t  speed_rpm;      /* 当前转速（原始值） */
    int16_t  given_current;  /* 实际电流 */
    int16_t  last_current;
    uint8_t  temperate;      /* 温度 */
    int16_t  last_ecd;
    int16_t  last_speed;

    /* 转速滤波（CAN 中断里 1kHz 更新） */
    float   speed_ma;      /* 滑动平均输出 */
    float   speed_lp;      /* 一阶低通输出，控制用这个 */
    float   ma_buf[8];     /* 滑动平均环形缓冲区 */
    float   ma_sum;        /* 滑动平均累加和 */
    uint8_t ma_idx;        /* 环形缓冲区写位置 */
    uint8_t ma_cnt;        /* 已填充数量 */
    uint8_t ma_win;        /* 上次用的窗口长度，用于检测在线修改 */
    uint8_t lp_init;       /* 低通是否已初始化 */
    uint8_t flt_init;      /* 滑动平均是否已初始化 */

    /* 掉速峰值（1kHz 中断里维护，任务读后清零） */
    float   speed_dip_peak;
} motor_measure_DJ_t;

/**
  * @brief 达妙电机反馈数据
  */
typedef struct
{
    int   id;
    int   err;      /* 错误码，0 正常 */
    float pos;      /* 角度 */
    float vel;      /* 速度 */
    float tor;      /* 扭矩 */
    float T_mos;    /* 驱动 MOS 温度 */
    float T_Rotor;  /* 线圈温度 */
    int   p_int;
    int   v_int;
    int   t_int;
} motor_measure_DM_t;

/**
  * @brief 全部电机反馈
  */
typedef struct
{
    motor_measure_DJ_t Ammo_motor_measure[6];   /* 0x201~0x206：发射机构 6 个摩擦轮 */
    motor_measure_DJ_t Trigger_motor_measure;   /* 0x207：拨盘电机 */
    motor_measure_DM_t Yaw_motor_measure;
    motor_measure_DM_t Pit_motor_measure[3];    /* 0x1/0x2/0x3：云台三个达妙电机 */
} data_motor_t;

int float_to_uint(float x , float x_min , float x_max , int bits);
float uint_to_float(int x_int , float x_min , float x_max , int bits);
uint8_t canx_send_data(CAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data, uint32_t len);
void DJ_motor_fbdata(motor_measure_DJ_t *motor , uint8_t *rx_data);
void DJ_124_ctrl(CAN_HandleTypeDef* hcan , uint16_t motor_id , int16_t motor1 , int16_t motor2 , int16_t motor3 , int16_t motor4);
void DM_motor_fbdata(motor_measure_DM_t *motor , uint8_t *rx_data);
void DM_motor_enable(CAN_HandleTypeDef* hcan , uint16_t motor_id);
void DM_motor_disable(CAN_HandleTypeDef* hcan , uint16_t motor_id);
void DM_motor_zeroset(CAN_HandleTypeDef* hcan , uint16_t motor_id);
void DM_motor_MIT_ctrl(CAN_HandleTypeDef* hcan, uint16_t motor_id, float pos, float vel, float kp, float kd, float torq);

#endif
