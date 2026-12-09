/**
  * @file    motor.c
  * @brief   电机驱动实现：大疆成组控制 + 达妙 MIT 模式 + 中断内转速滤波
  *
  * 中断上下文说明（非常重要）：
  *   DJ_motor_fbdata() 与它调用的 DJ_motor_speed_filter() 运行在 CAN 接收
  *   中断里（1kHz），因此这里：
  *     - 不许调用可能阻塞的函数；
  *     - 不许做除零、动态内存之类的危险操作（已经全部规避）；
  *     - 只用简单的累计/环形缓冲，避免一次性遍历大数组。
  *
  * 滤波链条：原始 rpm -> 滑动平均(speed_ma) -> 一阶低通(speed_lp)
  *          任务侧直接用 speed_lp，同时维护 speed_dip_peak 供打弹检测。
  */
#include "motor.h"

#include <math.h> /* expf / fabsf */

#include "Ammo.h"

/* 全车电机反馈全局单例 */
data_motor_t data_motor = {0};

/* 2006 位置环 PID 对象（位置环当前未启用，保留） */
pid_type_def PID_DJ_motor_2006_pos[4] = {0};

/* ==========================================================================
 * 定点数压缩 / 解压
 * ========================================================================== */

/**
  * @brief 浮点 -> 无符号整数（按范围线性映射）
  * @note  (x - x_min) / span * (2^bits - 1)；不做钳位，见头文件说明。
  */
int float_to_uint(float x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return (int)((x - offset) * ((float)((1 << bits) - 1)) / span);
}

/** @brief 无符号整数 -> 浮点（float_to_uint 的逆运算）。 */
float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

/* ==========================================================================
 * CAN 发送
 * ========================================================================== */

uint8_t canx_send_data(CAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data, uint32_t len)
{
    CAN_TxHeaderTypeDef tx_header;

    tx_header.StdId = id;
    tx_header.ExtId = 0;
    tx_header.IDE = 0;
    tx_header.RTR = 0;
    tx_header.DLC = len;

    /* 依次尝试三个发件箱：电机控制帧宁可丢一帧也不能阻塞控制周期 */
    if (HAL_CAN_AddTxMessage(hcan, &tx_header, data, (uint32_t *)CAN_TX_MAILBOX0) != HAL_OK)
    {
        if (HAL_CAN_AddTxMessage(hcan, &tx_header, data, (uint32_t *)CAN_TX_MAILBOX1) != HAL_OK)
        {
            HAL_CAN_AddTxMessage(hcan, &tx_header, data, (uint32_t *)CAN_TX_MAILBOX2);
        }
    }
    return 0;
}

/* ==========================================================================
 * 转速滤波（在 CAN 接收中断里调用）
 * ========================================================================== */

#define MOTOR_FLT_FS_HZ    1000.0f /* CAN 反馈率：1kHz */
#define MOTOR_FLT_MA_WIN   6       /* 滑动平均窗口上限（受 ma_buf[8] 限制） */
#define MOTOR_FLT_LP_FC_HZ 10.0f   /* 一阶低通默认截止频率 */

/* 这三个可调量定义在 Ammo.c（便于调试器里在线改），这里只引用，不重复定义 */
extern volatile uint8_t motor_flt_ma_en;
extern volatile uint8_t motor_flt_ma_win;
extern volatile uint8_t motor_flt_lp_en;
extern volatile float motor_flt_lp_fc;

/**
  * @brief 单路转速滤波：滑动平均 -> 一阶低通 -> 更新掉速峰值
  * @param motor 单路电机反馈
  * @param raw   本帧原始转速（rpm，有符号）
  * @note  必须每帧调用一次（1kHz），滤波系数与采样率是绑定的。
  *        窗口长度被在线改动时会自动重新预填充，避免历史数据污染。
  */
static void DJ_motor_speed_filter(motor_measure_DJ_t *motor, float raw)
{
    uint8_t win = motor_flt_ma_win;
    if (win == 0)
        win = 1;
    if (win > MOTOR_FLT_MA_WIN)
        win = MOTOR_FLT_MA_WIN;

    /* ---- 1) 滑动平均 ---- */
    if (motor_flt_ma_en)
    {
        if (!motor->flt_init || motor->ma_win != win)
        {
            /* 首次进入，或窗口长度被在线改动 -> 全部预填成当前值 */
            for (uint8_t i = 0; i < MOTOR_FLT_MA_WIN; i++)
                motor->ma_buf[i] = raw;
            motor->ma_sum = raw * (float)win;
            motor->ma_idx = 0;
            motor->ma_cnt = win;
            motor->ma_win = win;
            motor->flt_init = 1;
            motor->speed_ma = raw;
        }
        else
        {
            if (motor->ma_cnt >= win)
                motor->ma_sum -= motor->ma_buf[motor->ma_idx];
            motor->ma_buf[motor->ma_idx] = raw;
            motor->ma_sum += raw;
            motor->ma_idx = (motor->ma_idx + 1) % MOTOR_FLT_MA_WIN;
            if (motor->ma_cnt < win)
                motor->ma_cnt++;
            motor->speed_ma = motor->ma_sum / (float)motor->ma_cnt;
        }
    }
    else
    {
        motor->flt_init = 0;
        motor->speed_ma = raw;
    }

    /* ---- 2) 一阶低通 ---- */
    if (motor_flt_lp_en)
    {
        float fc = motor_flt_lp_fc;
        if (!motor->lp_init)
        {
            motor->speed_lp = motor->speed_ma; /* 首帧直接跟随，避免从 0 爬升 */
            motor->lp_init = 1;
        }
        else
        {
            float alpha;
            if (fc <= 0.0f || fc > MOTOR_FLT_FS_HZ * 0.5f)
                alpha = 1.0f; /* 非法截止频率 -> 关闭低通，直接跟随 */
            else
                alpha = 1.0f - expf(-2.0f * 3.14159265f * fc / MOTOR_FLT_FS_HZ);
            motor->speed_lp += alpha * (motor->speed_ma - motor->speed_lp);
        }
    }
    else
    {
        motor->lp_init = 0;
        motor->speed_lp = motor->speed_ma;
    }

    /* ---- 3) 掉速峰值保持 ----
     * 只在"滤波后转速高于原始转速"时记正掉幅，也就是真实的瞬时掉速。
     * 由 2ms 任务 Ammo_Task 读走后清零。 */
    float dip = fabsf(motor->speed_lp) - fabsf(raw);
    if (dip > motor->speed_dip_peak)
        motor->speed_dip_peak = dip;
}

/* ==========================================================================
 * 大疆电机反馈解析
 * ========================================================================== */

/**
  * @brief 解析一帧大疆电机反馈
  * @param motor   目标电机
  * @param rx_data 8 字节原始数据（大端）
  * @note  data[0..1]=编码器  data[2..3]=转速  data[4..5]=实际电流  data[6]=温度
  */
void DJ_motor_fbdata(motor_measure_DJ_t *motor, uint8_t *rx_data)
{
    motor->last_ecd = motor->ecd;
    motor->last_speed = motor->speed_rpm;
    motor->ecd = (uint16_t)((rx_data)[0] << 8 | (rx_data)[1]);
    motor->speed_rpm = (int16_t)((rx_data)[2] << 8 | (rx_data)[3]); /* 转速为有符号补码 */
    motor->given_current = (int16_t)((rx_data)[4] << 8 | (rx_data)[5]);
    motor->temperate = (rx_data)[6];

    /* 每帧做一次滤波与掉速峰值维护（1kHz） */
    DJ_motor_speed_filter(motor, (float)motor->speed_rpm);
}

/* ==========================================================================
 * 大疆电机控制
 * ========================================================================== */

/**
  * @brief 一帧控制 4 个大疆电机（电流模式）
  * @note  帧格式：8 字节 = 4 × int16 大端，槽位顺序与电机 ID 递增顺序一致。
  */
void DJ_124_ctrl(CAN_HandleTypeDef *hcan, uint16_t motor_id, int16_t motor1, int16_t motor2,
                 int16_t motor3, int16_t motor4)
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
  * @brief 速度环：对 4 路电机分别跑 PID 后成帧发出
  * @param pid_vel       4 个 PID 对象
  * @param motor_measure 4 路反馈（用 speed_rpm 作为反馈量）
  * @param vel1~4        4 路目标转速（rpm）
  */
void DJ_124_ctrl_vel(CAN_HandleTypeDef *hcan, uint16_t motor_id, pid_type_def pid_vel[4],
                     motor_measure_DJ_t motor_measure[4], int16_t vel1, int16_t vel2, int16_t vel3,
                     int16_t vel4)
{
    int16_t motor_ctrl_vel[4] = {0};
    motor_ctrl_vel[0] = vel1;
    motor_ctrl_vel[1] = vel2;
    motor_ctrl_vel[2] = vel3;
    motor_ctrl_vel[3] = vel4;
    static int16_t motor_I[4] = {0};

    for (uint8_t i = 0; i < 4; i++)
    {
        motor_I[i] = PID_calc(&pid_vel[i], motor_measure[i].speed_rpm, motor_ctrl_vel[i]);
    }

    DJ_124_ctrl(hcan, motor_id, motor_I[0], motor_I[1], motor_I[2], motor_I[3]);
}

/* 位置环实现（当前未启用：位置环需要编码器多圈展开，本车暂不需要）
 * 若将来启用，请注意 PID_Calc_out 与本工程 PID_init 的参数顺序不同，
 * 需要先按 PID.h 的实际签名重新核对，不能直接把这段注释解开。 */
// void DJ_124_ctrl_pos(...) { ... }

/* ==========================================================================
 * 达妙电机反馈解析
 * ========================================================================== */

/**
  * @brief 解析一帧达妙电机反馈
  * @param motor   目标电机
  * @param rx_data 8 字节压缩数据
  * @note  位域布局：
  *          data[0]   : 高 4 位 = 错误码，低 4 位 = 电机 ID
  *          data[1..2]: 16 位位置
  *          data[3]+data[4]高4位 : 12 位速度
  *          data[4]低4位+data[5] : 12 位力矩
  *          data[6]   : MOS 温度
  *          data[7]   : 线圈温度
  */
void DM_motor_fbdata(motor_measure_DM_t *motor, uint8_t *rx_data)
{
    motor->id = (rx_data[0]) & 0x0F;
    motor->err = (rx_data[0]) >> 4;
    motor->p_int = (rx_data[1] << 8) | rx_data[2];
    motor->v_int = (rx_data[3] << 4) | (rx_data[4] >> 4);
    motor->t_int = ((rx_data[4] & 0xF) << 8) | rx_data[5];

    /* 线性映射：把无符号定点数还原成物理量 */
    motor->pos = uint_to_float(motor->p_int, DM_P_MIN, DM_P_MAX, 16);
    motor->vel = uint_to_float(motor->v_int, DM_V_MIN, DM_V_MAX, 12);
    motor->tor = uint_to_float(motor->t_int, DM_T_MIN, DM_T_MAX, 12);
    motor->T_mos = (float)(rx_data[6]);
    motor->T_Rotor = (float)(rx_data[7]);
}

/* ==========================================================================
 * 达妙电机 MIT 控制
 * ========================================================================== */

/**
  * @brief MIT 模式控制：一次下发 位置/速度/Kp/Kd/力矩 五个量
  * @note  打包布局（共 8 字节）：
  *          data[0..1]       : 位置 16 位
  *          data[2..3]       : 速度 12 位 + Kp 高 4 位
  *          data[4]          : Kp 低 8 位
  *          data[5..6]       : Kd 12 位 + 力矩高 4 位
  *          data[7]          : 力矩低 8 位
  */
void DM_motor_MIT_ctrl(CAN_HandleTypeDef *hcan, uint16_t motor_id, float pos, float vel, float kp,
                       float kd, float torq)
{
    uint8_t data[8] = {0};
    uint16_t pos_tmp, vel_tmp, kp_tmp, kd_tmp, tor_tmp;
    uint16_t id = motor_id;

    pos_tmp = (uint16_t)float_to_uint(pos, DM_P_MIN, DM_P_MAX, 16);
    vel_tmp = (uint16_t)float_to_uint(vel, DM_V_MIN, DM_V_MAX, 12);
    kp_tmp = (uint16_t)float_to_uint(kp, DM_KP_MIN, DM_KP_MAX, 12);
    kd_tmp = (uint16_t)float_to_uint(kd, DM_KD_MIN, DM_KD_MAX, 12);
    tor_tmp = (uint16_t)float_to_uint(torq, DM_T_MIN, DM_T_MAX, 12);

    data[0] = (pos_tmp >> 8);
    data[1] = pos_tmp;
    data[2] = (vel_tmp >> 4);
    data[3] = (uint8_t)(((vel_tmp & 0xF) << 4) | (kp_tmp >> 8));
    data[4] = kp_tmp;
    data[5] = (kd_tmp >> 4);
    data[6] = (uint8_t)(((kd_tmp & 0xF) << 4) | (tor_tmp >> 8));
    data[7] = tor_tmp;

    canx_send_data(hcan, id, data, 8);
}

/* ==========================================================================
 * 达妙电机管理指令（固定 8 字节魔数）
 * ========================================================================== */

/** @brief 使能：0xFF × 7 + 0xFC。 */
void DM_motor_enable(CAN_HandleTypeDef *hcan, uint16_t motor_id)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
    canx_send_data(hcan, motor_id, data, 8);
}

/** @brief 失能：0xFF × 7 + 0xFD。电机将失去力矩，可自由拖动。 */
void DM_motor_disable(CAN_HandleTypeDef *hcan, uint16_t motor_id)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
    canx_send_data(hcan, motor_id, data, 8);
}

/** @brief 设零点：0xFF × 7 + 0xFE。把当前位置设为零。 */
void DM_motor_zeroset(CAN_HandleTypeDef *hcan, uint16_t motor_id)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};
    canx_send_data(hcan, motor_id, data, 8);
}
