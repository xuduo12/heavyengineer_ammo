#include "motor.h"
#include "Chassis.h"
#include "Ammo.h"
#include <math.h>   /* expf / fabsf */
data_motor_t data_motor = {0};
pid_type_def PID_DJ_motor_2006_pos[4] = {0};

/*float转换至uint*/
int float_to_uint(float x , float x_min , float x_max , int bits)
{
	/* Converts a float to an unsigned int, given range and number of bits */
	float span = x_max - x_min;
	float offset = x_min;
	return (int) ((x-offset)*((float)((1<<bits)-1))/span);
}
/*float转换至uint*/


/*uint转换至float*/
float uint_to_float(int x_int , float x_min , float x_max , int bits)
{
	/* converts unsigned int to float, given range and number of bits */
	float span = x_max - x_min;
	float offset = x_min;
	return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}
/*uint转换至float*/



/**
  * @brief          can鍙戞暟鎹?
  * @param hcan     can浣嶏紙&hcan1/&hcan2锛?
  * @param id       can id
  * @param data     鍙戦?佹暟鎹?
  * @param len      数据长度
  * @return         none 
  */
uint8_t canx_send_data(CAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data, uint32_t len)
{	
	CAN_TxHeaderTypeDef	tx_header;
	
	tx_header.StdId = id;
	tx_header.ExtId = 0;
	tx_header.IDE   = 0;
	tx_header.RTR   = 0;
	tx_header.DLC   = len;
	if(HAL_CAN_AddTxMessage(hcan, &tx_header, data, (uint32_t*)CAN_TX_MAILBOX0) != HAL_OK) 
    {
		if(HAL_CAN_AddTxMessage(hcan, &tx_header, data, (uint32_t*)CAN_TX_MAILBOX1) != HAL_OK) 
        {
			HAL_CAN_AddTxMessage(hcan, &tx_header, data, (uint32_t*)CAN_TX_MAILBOX2);
        }
    }
    return 0;
}

/* ---------------- 杞?熸护娉㈠弬鏁? ---------------- */
#define MOTOR_FLT_FS_HZ     1000.0f     /* CAN 鍙嶉鐜? 1kHz */
#define MOTOR_FLT_MA_WIN    6           /* 滑动平均窗口(<=8) */
#define MOTOR_FLT_LP_FC_HZ  10.0f       /* 涓?闃朵綆閫氭埅姝㈤鐜? */

/* 涓? Ammo.c 閲屽悓鍚嶅彲璋冨彉閲忎簰鏂?: 杩欓噷鐩存帴寮曠敤閭ｈ竟鐨勫畾涔?, 涓嶅湪鏈枃浠堕噸澶嶅畾涔? */
extern volatile uint8_t motor_flt_ma_en;
extern volatile uint8_t motor_flt_ma_win;
extern volatile uint8_t motor_flt_lp_en;
extern volatile float   motor_flt_lp_fc;

/**
  * @brief          DJ鐢垫満杞?熸护娉? (婊戝姩骞冲潎 -> 涓?闃朵綆閫?)
  *                 蹇呴』鍦? CAN 鎺ユ敹涓柇閲屾瘡甯ц皟鐢?, 渚濊禆 1kHz 鐨勮皟鐢ㄥ懆鏈?
  * @param motor    单个电机报文
  * @param raw      鏈抚鍘熷杞?? (鏈夌鍙?, rpm)
  * @return         none
  * @note           同时维护 speed_ma / speed_lp / speed_dip_peak
  */
static void DJ_motor_speed_filter(motor_measure_DJ_t *motor , float raw)
{
    uint8_t win = motor_flt_ma_win;
    if (win == 0) win = 1;
    if (win > MOTOR_FLT_MA_WIN) win = MOTOR_FLT_MA_WIN;

    /* ---- 1) 滑动平均 ---- */
    if (motor_flt_ma_en)
    {
        if (!motor->flt_init || motor->ma_win != win)
        {
            /* 首次进入, 或窗口长度被在线改动 -> 重新预填 */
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

    /* ---- 2) 涓?闃朵綆閫? ---- */
    if (motor_flt_lp_en)
    {
        float fc = motor_flt_lp_fc;
        if (!motor->lp_init)
        {
            motor->speed_lp = motor->speed_ma;   /* 棣栧抚鐩存帴璺熼殢, 閬垮厤浠? 0 鐖崌 */
            motor->lp_init  = 1;
        }
        else
        {
            float alpha;
            if (fc <= 0.0f || fc > MOTOR_FLT_FS_HZ * 0.5f)
                alpha = 1.0f;                     /* 鍏抽棴浣庨??, 鐩存帴璺熼殢 */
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

    /* ---- 3) 鎺夐?熷嘲鍊间繚鎸?: 婊ゆ尝鍚庝笌鍘熷鍊间箣宸殑骞呭害 ----
     * 鍙湪"婊ゆ尝鍚庤浆閫熼珮浜庡師濮嬭浆閫?"鏃惰姝ｆ帀骞?, 鍗崇湡瀹炵殑鎺夐?熺灛闂?;
     * 鐢? 2ms 浠诲姟璇昏蛋鍚庢竻闆躲?? */
    float dip = fabsf(motor->speed_lp) - fabsf(raw);
    if (dip > motor->speed_dip_peak) motor->speed_dip_peak = dip;
}

/**
  * @brief          DJ电机数据解包
  * @param motor    单位电机地址
  * @param rx_data  接收数据
  * @return         none 
  */
void DJ_motor_fbdata(motor_measure_DJ_t *motor , uint8_t *rx_data)
{
    motor->last_ecd = motor->ecd;
    motor->last_speed = motor->speed_rpm;
    motor->ecd = (uint16_t)((rx_data)[0] << 8 | (rx_data)[1]);
    motor->speed_rpm = (int16_t)((rx_data)[2] << 8 | (rx_data)[3]);   /* 杞?熸槸鏈夌鍙疯ˉ鐮? */
    motor->given_current = (int16_t)((rx_data)[4] << 8 | (rx_data)[5]);
    motor->temperate = (rx_data)[6];

    /* 姣忓抚鍋氫竴娆℃护娉? + 鎺夐?熷嘲鍊肩淮鎶? (1kHz) */
    DJ_motor_speed_filter(motor, (float)motor->speed_rpm);
}


/**
  * @brief          3508/2006鐢垫祦寮?鐜?
  * @param hcan     &hcan1 / &hcan2
  * @param motor_id 鍙戦?乮d
  * @param motor1   电机1电流
  * @param motor2   电机2电流
  * @param motor3   电机3电流
  * @param motor4   电机4电流
  * @return         none 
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
  * @brief 3508/2006閫熷害鐜?
  * @param hcan &hcan1 / &hcan2
  * @param motor_id 鍙戦?両D
  * @param pid_vel pid鍙傛暟缁撴瀯浣?
  * @param motor_measure 电机反馈数据
  * @param vel1 鐢垫満1杞??
  * @param vel2 鐢垫満2杞??
  * @param vel3 鐢垫満3杞??
  * @param vel4 鐢垫満4杞??
  * @return none 
  */
void DJ_124_ctrl_vel(CAN_HandleTypeDef* hcan , uint16_t motor_id , pid_type_def pid_vel[4] , motor_measure_DJ_t motor_measure[4] , int16_t vel1 , int16_t vel2 , int16_t vel3 , int16_t vel4)
{
  int16_t motor_ctrl_vel[4] = {0};
  motor_ctrl_vel[0] = vel1;
  motor_ctrl_vel[1] = vel2;
  motor_ctrl_vel[2] = vel3;
  motor_ctrl_vel[3] = vel4;
  static int16_t motor_I[4] = {0};

  static uint8_t i = 0;
  for(i = 0 ; i < 4 ; i += 1)
  {
    motor_I[i] = PID_calc(&pid_vel[i] , motor_measure[i].speed_rpm , motor_ctrl_vel[i]);
  }

  DJ_124_ctrl(hcan , motor_id , motor_I[0] , motor_I[1] , motor_I[2] , motor_I[3]);
}


 /**
  * @brief 3508/2006浣嶇疆鐜?
  * @param hcan &hcan1 / &hcan2
  * @param motor_id 鍙戦?両D
  * @param pid_vel pid鍙傛暟缁撴瀯浣?
  * @param motor_measure 电机反馈数据
  * @param pos1 电机1位置
  * @param pos2 电机2位置
  * @param pos3 电机3位置
  * @param pos4 电机4位置
  * @return none 
  */
//void DJ_124_ctrl_pos(CAN_HandleTypeDef* hcan , uint16_t motor_id , pid_type_def pid_pos[4] , motor_measure_DJ_t motor_measure[4] , int16_t pos1 , int16_t pos2 , int16_t pos3 , int16_t pos4)
//{
//  int16_t motor_ctrl_pos[4] = {0};
//  motor_ctrl_pos[0] = pos1;
//  motor_ctrl_pos[1] = pos2;
//  motor_ctrl_pos[2] = pos3;
//  motor_ctrl_pos[3] = pos4;
//  static int16_t motor_I[4] = {0};

//  static uint8_t i = 0;
//  for(i = 0 ; i < 4 ; i += 1)
//  {
//    motor_I[i] = PID_Calc_out(&pid_pos[i] , motor_measure[i].ecd , motor_ctrl_pos[i]);
//  }
//  PID_init(&PID_DJ_motor_2006_pos[0] , PID_DJ_MOTOR1_2006_POS_Kp , PID_DJ_MOTOR1_2006_POS_Ki , PID_DJ_MOTOR1_2006_POS_Kd , PID_DJ_MOTOR1_2006_POS_imax , PID_DJ_MOTOR1_2006_POS_maxout);
//  PID_init(&PID_DJ_motor_2006_pos[1] , PID_DJ_MOTOR2_2006_POS_Kp , PID_DJ_MOTOR2_2006_POS_Ki , PID_DJ_MOTOR2_2006_POS_Kd , PID_DJ_MOTOR2_2006_POS_imax , PID_DJ_MOTOR2_2006_POS_maxout);
//  PID_init(&PID_DJ_motor_2006_pos[2] , PID_DJ_MOTOR3_2006_POS_Kp , PID_DJ_MOTOR3_2006_POS_Ki , PID_DJ_MOTOR3_2006_POS_Kd , PID_DJ_MOTOR3_2006_POS_imax , PID_DJ_MOTOR3_2006_POS_maxout);
//  PID_init(&PID_DJ_motor_2006_pos[3] , PID_DJ_MOTOR4_2006_POS_Kp , PID_DJ_MOTOR4_2006_POS_Ki , PID_DJ_MOTOR4_2006_POS_Kd , PID_DJ_MOTOR4_2006_POS_imax , PID_DJ_MOTOR4_2006_POS_maxout);
//  DJ_124_ctrl_vel(hcan , motor_id , PID_DJ_motor_2006_pos , motor_measure , motor_I[0] , motor_I[1] , motor_I[2] , motor_I[3]);
//}


/**
  * @brief          DM电机数据解包
  * @param motor    单位电机地址
  * @param rx_data  接收数据
  * @return         none 
  */
//void DM_motor_fbdata(motor_measure_DM_t *motor , uint8_t *rx_data)
//{
//	motor->id = (rx_data[0])&0x0F;
//	motor->err = (rx_data[0])>>4;
//	motor->p_int=(rx_data[1]<<8)|rx_data[2];
//	motor->v_int=(rx_data[3]<<4)|(rx_data[4]>>4);
//	motor->t_int=((rx_data[4]&0xF)<<8)|rx_data[5];
//	motor->pos = uint_to_float(motor->p_int , DM_P_MIN , DM_P_MAX, 16) * 57.6f; // (-12.5,12.5)->(-720,720)
//	motor->vel = uint_to_float(motor->v_int , DM_V_MIN , DM_V_MAX, 12); // (-45.0,45.0)
//	motor->tor = uint_to_float(motor->t_int , DM_T_MIN , DM_T_MAX, 12);  // (-18.0,18.0)
//	motor->T_mos = (float)(rx_data[6]);
//	motor->T_Rotor = (float)(rx_data[7]);

//  while(motor->pos > 180)
//  {
//    motor->pos -= 360;
//  }
//   while(motor->pos <= -180)
//  {
//    motor->pos += 360;
//  }
//}

/**
 * @brief          DM电机数据解包
 * @param motor    单位电机地址
 * @param rx_data  接收数据
 * @return         none
 */
void DM_motor_fbdata(motor_measure_DM_t *motor, uint8_t *rx_data)
{
  motor->id = (rx_data[0]) & 0x0F;                       // 鐢垫満鎺у埗id锛歞ata[0]楂樺洓浣?
  motor->err = (rx_data[0]) >> 4;                        // 閿欒鐘舵?乨ata[0]鐨勫悗鍥涗綅
  motor->p_int = (rx_data[1] << 8) | rx_data[2];         // 位置值data[1][2]
  motor->v_int = (rx_data[3] << 4) | (rx_data[4] >> 4);  // 閫熷害鍊糳ata[3]鍜宒ata[4]楂樺洓浣?
  motor->t_int = ((rx_data[4] & 0xF) << 8) | rx_data[5]; // 电机扭矩data[4]后四位和data[5]
  // 绾挎?ф槧灏勶紝灏嗘诞鐐瑰瀷鏁版嵁杞崲鎴愭湁绗﹀彿鐨勫畾鐐规暟鎹?
  motor->pos = uint_to_float(motor->p_int, DM_P_MIN, DM_P_MAX, 16); // (-12.5,12.5)->(-720,720)
  motor->vel = uint_to_float(motor->v_int, DM_V_MIN, DM_V_MAX, 12);        // (-45.0,45.0)
  motor->tor = uint_to_float(motor->t_int, DM_T_MIN, DM_T_MAX, 12);        // (-18.0,18.0)
  motor->T_mos = (float)(rx_data[6]);                                      // 椹卞姩涓妋os鐨勫钩鍧囨俯搴?
  motor->T_Rotor = (float)(rx_data[7]);                                    // 鐢垫満绾垮湀鐨勫钩鍧囨俯搴?
}
/**
  * @brief MIT模式控制
  * @param hcan 鎵?鍦╟an鎺ュ彛
  * @param motor_id 电机id
  * @param pos 电机角度
  * @param vel 电机速度
  * @param kp 电机p
  * @param kd 电机d
  * @param torq 电机扭矩
  * @return none 
  */
 void DM_motor_MIT_ctrl(CAN_HandleTypeDef* hcan, uint16_t motor_id, float pos, float vel,float kp, float kd, float torq)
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
   data[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
   data[4] = kp_tmp;
   data[5] = (kd_tmp >> 4);
   data[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
   data[7] = tor_tmp;
   
   canx_send_data(hcan, id, data, 8);
 }

void DM_motor_enable(CAN_HandleTypeDef* hcan , uint16_t motor_id)
{
  uint8_t data[8];
  data[0] = 0xFF;
	data[1] = 0xFF;
	data[2] = 0xFF;
	data[3] = 0xFF;
	data[4] = 0xFF;
	data[5] = 0xFF;
	data[6] = 0xFF;
	data[7] = 0xFC;
	canx_send_data(hcan , motor_id , data, 8);
}


void DM_motor_disable(CAN_HandleTypeDef* hcan , uint16_t motor_id)
{
  uint8_t data[8];
  data[0] = 0xFF;
	data[1] = 0xFF;
	data[2] = 0xFF;
	data[3] = 0xFF;
	data[4] = 0xFF;
	data[5] = 0xFF;
	data[6] = 0xFF;
	data[7] = 0xFD;
	canx_send_data(hcan , motor_id , data, 8);
}


void DM_motor_zeroset(CAN_HandleTypeDef* hcan , uint16_t motor_id)
{
  uint8_t data[8];
  data[0] = 0xFF;
	data[1] = 0xFF;
	data[2] = 0xFF;
	data[3] = 0xFF;
	data[4] = 0xFF;
	data[5] = 0xFF;
	data[6] = 0xFF;
	data[7] = 0xFE;
	canx_send_data(hcan , motor_id , data, 8);
}
