#include "motor.h"
#include <math.h>   /* expf / fabsf */

data_motor_t data_motor = {0};   /* 所有电机的反馈数据，CAN 接收中断里更新 */

/* 浮点和无符号整数互转（达妙 MIT 协议用） */
int float_to_uint(float x , float x_min , float x_max , int bits)
{
	float span = x_max - x_min;
	float offset = x_min;
	return (int)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

float uint_to_float(int x_int , float x_min , float x_max , int bits)
{
	float span = x_max - x_min;
	float offset = x_min;
	return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

/**
  * @brief 通过 CAN 发一帧数据（依次尝试 3 个邮箱）
  */
uint8_t canx_send_data(CAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data, uint32_t len)
{
	CAN_TxHeaderTypeDef tx_header;

	tx_header.StdId = id;
	tx_header.ExtId = 0;
	tx_header.IDE   = 0;
	tx_header.RTR   = 0;
	tx_header.DLC   = len;
	if (HAL_CAN_AddTxMessage(hcan, &tx_header, data, (uint32_t*)CAN_TX_MAILBOX0) != HAL_OK)
	{
		if (HAL_CAN_AddTxMessage(hcan, &tx_header, data, (uint32_t*)CAN_TX_MAILBOX1) != HAL_OK)
		{
			HAL_CAN_AddTxMessage(hcan, &tx_header, data, (uint32_t*)CAN_TX_MAILBOX2);
		}
	}
	return 0;
}

/* ---------------- 转速滤波参数 ---------------- */
#define MOTOR_FLT_FS_HZ     1000.0f     /* CAN 反馈 1kHz */
#define MOTOR_FLT_MA_WIN    6           /* 滑动平均窗口(<=8) */
#define MOTOR_FLT_LP_FC_HZ  10.0f       /* 一阶低通截止频率 */

/* 这几个变量在 Ammo.c 里定义，调试时可以在线改 */
extern volatile uint8_t motor_flt_ma_en;
extern volatile uint8_t motor_flt_ma_win;
extern volatile uint8_t motor_flt_lp_en;
extern volatile float   motor_flt_lp_fc;

/**
  * @brief DJ 电机转速滤波：滑动平均 -> 一阶低通
  *        在 CAN 接收中断里每帧调用（1kHz），同时记录掉速峰值
  */
static void DJ_motor_speed_filter(motor_measure_DJ_t *motor , float raw)
{
    uint8_t win = motor_flt_ma_win;
    if (win == 0) win = 1;
    if (win > MOTOR_FLT_MA_WIN) win = MOTOR_FLT_MA_WIN;

    /* 1) 滑动平均 */
    if (motor_flt_ma_en)
    {
        if (!motor->flt_init || motor->ma_win != win)
        {
            /* 第一次进入或窗口长度被在线改过：重新填满缓冲区 */
            for (uint8_t i = 0; i < MOTOR_FLT_MA_WIN; i++) motor->ma_buf[i] = raw;
            motor->ma_sum  = raw * (float)win;
            motor->ma_idx  = 0;
            motor->ma_cnt  = win;
            motor->ma_win  = win;
            motor->flt_init = 1;
            motor->speed_ma = raw;
        }
        else
        {
            if (motor->ma_cnt >= win) motor->ma_sum -= motor->ma_buf[motor->ma_idx];
            motor->ma_buf[motor->ma_idx] = raw;
            motor->ma_sum += raw;
            motor->ma_idx = (motor->ma_idx + 1) % MOTOR_FLT_MA_WIN;
            if (motor->ma_cnt < win) motor->ma_cnt++;
            motor->speed_ma = motor->ma_sum / (float)motor->ma_cnt;
        }
    }
    else
    {
        motor->flt_init = 0;
        motor->speed_ma = raw;
    }

    /* 2) 一阶低通 */
    if (motor_flt_lp_en)
    {
        float fc = motor_flt_lp_fc;
        if (!motor->lp_init)
        {
            motor->speed_lp = motor->speed_ma;   /* 首帧直接跟随，避免从 0 慢慢爬 */
            motor->lp_init  = 1;
        }
        else
        {
            float alpha;
            if (fc <= 0.0f || fc > MOTOR_FLT_FS_HZ * 0.5f)
                alpha = 1.0f;                     /* 截止频率无效时直接跟随 */
            else
                alpha = 1.0f - expf(-2.0f * 3.14159265f * fc / MOTOR_FLT_FS_HZ);
            motor->speed_lp += alpha * (motor->speed_ma - motor->speed_lp);
        }
    }
    else
    {
        motor->lp_init  = 0;
        motor->speed_lp = motor->speed_ma;
    }

    /* 3) 掉速峰值：只在滤波值比原始值高时记录（真实掉速瞬间），任务读走后清零 */
    float dip = fabsf(motor->speed_lp) - fabsf(raw);
    if (dip > motor->speed_dip_peak) motor->speed_dip_peak = dip;
}

/**
  * @brief DJ 电机反馈解包（ID 0x201~0x207）
  */
void DJ_motor_fbdata(motor_measure_DJ_t *motor , uint8_t *rx_data)
{
    motor->last_ecd = motor->ecd;
    motor->last_speed = motor->speed_rpm;
    motor->ecd = (uint16_t)((rx_data)[0] << 8 | (rx_data)[1]);
    motor->speed_rpm = (int16_t)((rx_data)[2] << 8 | (rx_data)[3]);   /* 转速是有符号补码 */
    motor->given_current = (int16_t)((rx_data)[4] << 8 | (rx_data)[5]);
    motor->temperate = (rx_data)[6];

    DJ_motor_speed_filter(motor, (float)motor->speed_rpm);
}

/**
  * @brief 3508/2006 电流控制：一帧同时发 4 个电机的电流值
  */
void DJ_124_ctrl(CAN_HandleTypeDef* hcan , uint16_t motor_id , int16_t motor1 , int16_t motor2 , int16_t motor3 , int16_t motor4)
{
    static uint8_t tx_data[8];

    tx_data[0] = motor1 >> 8;
    tx_data[1] = motor1;
    tx_data[2] = motor2 >> 8;
    tx_data[3] = motor2;
    tx_data[4] = motor3 >> 8;
    tx_data[5] = motor3;
    tx_data[6] = motor4 >> 8;
    tx_data[7] = motor4;

    canx_send_data(hcan, motor_id, tx_data, 0x08);
}

/**
  * @brief 达妙电机反馈解包
  */
void DM_motor_fbdata(motor_measure_DM_t *motor, uint8_t *rx_data)
{
  motor->id = (rx_data[0]) & 0x0F;                       // data[0] 高四位是 ID
  motor->err = (rx_data[0]) >> 4;                        // data[0] 低四位是错误状态
  motor->p_int = (rx_data[1] << 8) | rx_data[2];         // 位置
  motor->v_int = (rx_data[3] << 4) | (rx_data[4] >> 4);  // 速度
  motor->t_int = ((rx_data[4] & 0xF) << 8) | rx_data[5]; // 扭矩
  motor->pos = uint_to_float(motor->p_int, DM_P_MIN, DM_P_MAX, 16);
  motor->vel = uint_to_float(motor->v_int, DM_V_MIN, DM_V_MAX, 12);
  motor->tor = uint_to_float(motor->t_int, DM_T_MIN, DM_T_MAX, 12);
  motor->T_mos = (float)(rx_data[6]);                    // MOS 温度
  motor->T_Rotor = (float)(rx_data[7]);                  // 线圈温度
}

/**
  * @brief 达妙电机 MIT 模式控制：位置、速度、kp、kd、力矩一次发出
  */
void DM_motor_MIT_ctrl(CAN_HandleTypeDef* hcan, uint16_t motor_id, float pos, float vel, float kp, float kd, float torq)
{
   uint8_t data[8] = {0};
   uint16_t pos_tmp , vel_tmp , kp_tmp , kd_tmp , tor_tmp;
   uint16_t id = motor_id;

   pos_tmp = float_to_uint(pos,  DM_P_MIN,  DM_P_MAX,  16);
   vel_tmp = float_to_uint(vel,  DM_V_MIN,  DM_V_MAX,  12);
   kp_tmp  = float_to_uint(kp,   DM_KP_MIN, DM_KP_MAX, 12);
   kd_tmp  = float_to_uint(kd,   DM_KD_MIN, DM_KD_MAX, 12);
   tor_tmp = float_to_uint(torq, DM_T_MIN,  DM_T_MAX,  12);

   data[0] = (pos_tmp >> 8);
   data[1] = pos_tmp;
   data[2] = (vel_tmp >> 4);
   data[3] = ((vel_tmp & 0xF) << 4) | (kp_tmp >> 8);
   data[4] = kp_tmp;
   data[5] = (kd_tmp >> 4);
   data[6] = ((kd_tmp & 0xF) << 4) | (tor_tmp >> 8);
   data[7] = tor_tmp;

   canx_send_data(hcan, id, data, 8);
}

void DM_motor_enable(CAN_HandleTypeDef* hcan , uint16_t motor_id)
{
  uint8_t data[8];
  for (int i = 0; i < 7; i++) data[i] = 0xFF;
  data[7] = 0xFC;
  canx_send_data(hcan, motor_id, data, 8);
}

void DM_motor_disable(CAN_HandleTypeDef* hcan , uint16_t motor_id)
{
  uint8_t data[8];
  for (int i = 0; i < 7; i++) data[i] = 0xFF;
  data[7] = 0xFD;
  canx_send_data(hcan, motor_id, data, 8);
}

void DM_motor_zeroset(CAN_HandleTypeDef* hcan , uint16_t motor_id)
{
  uint8_t data[8];
  for (int i = 0; i < 7; i++) data[i] = 0xFF;
  data[7] = 0xFE;
  canx_send_data(hcan, motor_id, data, 8);
}
