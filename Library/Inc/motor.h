/**
  * @file    motor.h
  * @brief   电机驱动接口：大疆（DJ）成组控制帧 + 达妙（DM）MIT 模式
  *
  * 两类电机在同一套 CAN 上并存，通过 ID 区分：
  *   DJ 系列（M3508/M2006/GM6020）：反馈 0x201~0x20B，控制帧 0x200/0x1FF（每帧 4 个电机）
  *   DM 系列（DM4310/DM4340/DM8009/DM3507）：反馈 ID = 控制 ID，8 字节压缩格式
  *
  * 本文件只声明接口与数据结构；具体解析在 motor.c，反馈帧的 ID 分发在
  * App/Src/CAN_motor.c（由 Link 层的中断分发器回调）。
  */
#ifndef MOTOR_H
#define MOTOR_H

#include "PID.h"
#include "main.h"

/* ==========================================================================
 * 大疆电机的 CAN 控制帧 ID
 * --------------------------------------------------------------------------
 * 一帧 8 字节可带 4 个电机的电流，高字节在前（大端）。
 * 注意：0x1FF 与 0x200 的习惯用法在不同项目里可能不同，改线后务必核对。
 * ========================================================================== */
#define CHASSIS_ALL_ID 0x200
#define CAN_chassis_M1_ID 0x201
#define CAN_chassis_M2_ID 0x202
#define CAN_chassis_M3_ID 0x203
#define CAN_chassis_M4_ID 0x204

#define GIMBAL_ALL_ID 0x1FF
#define CAN_YAW_MOTOR_ID 0x205 /* 历史沿用：GM6020 的 ID 区间 */
#define CAN_PIT_MOTOR_ID 0x206

#define AMMO_ALL_ID 0x200
#define CAN_TRIGGER_MOTOR_ID 0x207 /* 拨盘电机反馈 ID（控制帧走 CAN2 的 0x1FF 第 3 槽） */

/* ==========================================================================
 * 达妙（DM）电机量程：用于压缩/解压 16 位与 12 位定点数
 * ========================================================================== */
#define DM_P_MIN (-12.5f) /* 位置，rad */
#define DM_P_MAX 12.5f
#define DM_V_MIN (-30.0f) /* 速度，rad/s */
#define DM_V_MAX 30.0f
#define DM_KP_MIN 0.0f /* MIT 模式 Kp */
#define DM_KP_MAX 500.0f
#define DM_KD_MIN 0.0f /* MIT 模式 Kd */
#define DM_KD_MAX 5.0f
#define DM_T_MIN (-10.0f) /* 力矩，N·m */
#define DM_T_MAX 10.0f

/* ==========================================================================
 * 2006 电机位置环 PID 参数（当前未启用，保留供后续使用）
 * ========================================================================== */
#define PID_DJ_MOTOR1_2006_POS_Kp 10
#define PID_DJ_MOTOR1_2006_POS_Ki 0.625
#define PID_DJ_MOTOR1_2006_POS_Kd 1
#define PID_DJ_MOTOR1_2006_POS_imax 1000
#define PID_DJ_MOTOR1_2006_POS_maxout 8500

#define PID_DJ_MOTOR2_2006_POS_Kp 10
#define PID_DJ_MOTOR2_2006_POS_Ki 0.625
#define PID_DJ_MOTOR2_2006_POS_Kd 1
#define PID_DJ_MOTOR2_2006_POS_imax 1000
#define PID_DJ_MOTOR2_2006_POS_maxout 8500

#define PID_DJ_MOTOR3_2006_POS_Kp 10
#define PID_DJ_MOTOR3_2006_POS_Ki 0.625
#define PID_DJ_MOTOR3_2006_POS_Kd 1
#define PID_DJ_MOTOR3_2006_POS_imax 1000
#define PID_DJ_MOTOR3_2006_POS_maxout 8500

#define PID_DJ_MOTOR4_2006_POS_Kp 10
#define PID_DJ_MOTOR4_2006_POS_Ki 0.625
#define PID_DJ_MOTOR4_2006_POS_Kd 1
#define PID_DJ_MOTOR4_2006_POS_imax 1000
#define PID_DJ_MOTOR4_2006_POS_maxout 8500

/* ==========================================================================
 * 大疆电机反馈结构体（适用 M3508 / M2006 / GM6020）
 * ========================================================================== */
typedef struct
{
    uint16_t ecd;          /**< 转子编码器角度，0~8191（每圈） */
    int16_t speed_rpm;     /**< 当前转速，rpm（有符号） */
    int16_t given_current; /**< 电机回传的实际电流 */
    int16_t last_current;  /**< 上一帧电流 */
    uint8_t temperate;     /**< 转子温度，℃ */
    int16_t last_ecd;      /**< 上一帧编码器角度 */
    int16_t last_speed;    /**< 上一帧转速 */

    /* ---- 转速滤波：在 CAN 接收中断里按 1kHz 更新，见 motor.c ---- */
    float speed_ma;   /**< 滑动平均输出 */
    float speed_lp;   /**< 一阶低通输出（控制与统计用这个） */
    float ma_buf[8];  /**< 滑动平均环形缓冲 */
    float ma_sum;     /**< 滑动平均累加和 */
    uint8_t ma_idx;   /**< 环形缓冲写指针 */
    uint8_t ma_cnt;   /**< 已填充个数 */
    uint8_t ma_win;   /**< 上次使用的窗口长度（用于检测在线改动） */
    uint8_t lp_init;  /**< 低通是否已初始化 */
    uint8_t flt_init; /**< 滑动平均是否已初始化 */

    /* ---- 掉速峰值：1kHz 中断里维护，任务读取后清零（用于打弹检测） ---- */
    float speed_dip_peak;
} motor_measure_DJ_t;

/* ==========================================================================
 * 达妙电机反馈结构体（适用 DM4310 / DM4340 / DM8009 / DM3507）
 * ========================================================================== */
typedef struct
{
    int id;        /**< 电机 ID */
    int err;       /**< 错误码：0 正常，非 0 表示过温/过压/通讯丢失等 */
    float pos;     /**< 位置，rad */
    float vel;     /**< 速度，rad/s */
    float tor;     /**< 力矩，N·m */
    float T_mos;   /**< 驱动 MOS 平均温度，℃ */
    float T_Rotor; /**< 电机线圈平均温度，℃ */
    int p_int;     /**< 原始位置整型值（也用于判断"是否收到过反馈"） */
    int v_int;     /**< 原始速度整型值 */
    int t_int;     /**< 原始力矩整型值 */
} motor_measure_DM_t;

/* ==========================================================================
 * 全车电机反馈汇总
 * --------------------------------------------------------------------------
 * 重要：Pit_motor_measure[2] 实际存的是 **Yaw 电机（0x13）** 的反馈。
 *       这是历史命名遗留（Yaw_motor_measure 从未被使用），
 *       使用前请务必确认对应关系，详见 App/Src/Gimbal.c 头部说明。
 * ========================================================================== */
typedef struct
{
    motor_measure_DJ_t Ammo_motor_measure[6]; /**< 六路摩擦轮（0x201~0x206） */
    motor_measure_DJ_t Trigger_motor_measure; /**< 拨盘电机：反馈 0x207，挂在 CAN2 */
    motor_measure_DM_t Yaw_motor_measure;     /**< 历史遗留，未使用 */
    motor_measure_DM_t Pit_motor_measure[3];  /**< [0]=0x11 俯仰主 [1]=0x12 俯仰从 [2]=0x13 Yaw */
} data_motor_t;

/** 全车电机反馈全局单例（motor.c 定义，CAN_motor.c 在中断里填充）。 */
extern data_motor_t data_motor;

/* ==========================================================================
 * 定点数压缩 / 解压（DM 电机 CAN 协议）
 * ========================================================================== */

/**
  * @brief 把浮点量按取值范围线性映射成无符号整数
  * @param x     输入值
  * @param x_min 下界
  * @param x_max 上界
  * @param bits  目标位宽（如 16、12）
  * @retval 量化后的整数
  * @note  不做越界钳位：调用方必须保证 x 落在 [x_min, x_max] 内，
  *        否则会溢出成无意义的位模式。
  */
int float_to_uint(float x, float x_min, float x_max, int bits);

/**
  * @brief 把无符号整数还原成浮点量
  * @param x_int 输入整数
  * @param x_min 下界
  * @param x_max 上界
  * @param bits  源位宽
  * @retval 还原后的浮点值
  */
float uint_to_float(int x_int, float x_min, float x_max, int bits);

/* ==========================================================================
 * 发送与控制
 * ========================================================================== */

/**
  * @brief 电机通用 CAN 发送（三个发件箱依次尝试）
  * @param hcan CAN 句柄
  * @param id   标准帧 ID
  * @param data 数据指针
  * @param len  长度（字节）
  * @retval 恒为 0（保留历史返回值）
  * @note  与 LinkCan_Send 的区别：本函数不查白名单、不做关中断保护，
  *        专用于电机控制帧；板间通信请使用 LinkCan_Send。
  */
uint8_t canx_send_data(CAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data, uint32_t len);

/** @brief 解析一帧大疆电机反馈（8 字节大端），同时更新转速滤波与掉速峰值。 */
void DJ_motor_fbdata(motor_measure_DJ_t *motor, uint8_t *rx_data);

/**
  * @brief 一帧控制 4 个大疆电机（电流，-16384~16384）
  * @param hcan      CAN 句柄
  * @param motor_id  控制帧 ID（0x200 / 0x1FF）
  * @param motor1~4  四个电机的电流值，按帧内槽位顺序
  */
void DJ_124_ctrl(CAN_HandleTypeDef *hcan, uint16_t motor_id, int16_t motor1, int16_t motor2,
                 int16_t motor3, int16_t motor4);

/** @brief 一帧控制 4 个大疆电机（速度环：传入 PID 数组与目标转速）。 */
void DJ_124_ctrl_vel(CAN_HandleTypeDef *hcan, uint16_t motor_id, pid_type_def pid_vel[4],
                     motor_measure_DJ_t motor_measure[4], int16_t vel1, int16_t vel2, int16_t vel3,
                     int16_t vel4);

/** @brief 一帧控制 4 个大疆电机（位置环，当前实现已注释掉，见 motor.c）。 */
void DJ_124_ctrl_pos(CAN_HandleTypeDef *hcan, uint16_t motor_id, pid_type_def pid_vel[4],
                     motor_measure_DJ_t motor_measure[4], int16_t pos1, int16_t pos2, int16_t pos3,
                     int16_t pos4);

/** @brief 解析一帧达妙电机反馈（8 字节压缩格式）。 */
void DM_motor_fbdata(motor_measure_DM_t *motor, uint8_t *rx_data);

/** @brief 使能达妙电机（发送 0xFF...0xFC）。 */
void DM_motor_enable(CAN_HandleTypeDef *hcan, uint16_t motor_id);

/** @brief 失能达妙电机（发送 0xFF...0xFD），电机将自由拖动。 */
void DM_motor_disable(CAN_HandleTypeDef *hcan, uint16_t motor_id);

/** @brief 把达妙电机当前位置设为零点（发送 0xFF...0xFE）。 */
void DM_motor_zeroset(CAN_HandleTypeDef *hcan, uint16_t motor_id);

/**
  * @brief 达妙电机 MIT 模式控制
  * @param hcan     CAN 句柄
  * @param motor_id 电机 ID
  * @param pos      目标位置，rad
  * @param vel      目标速度，rad/s
  * @param kp       位置增益
  * @param kd       速度增益
  * @param torq     前馈力矩，N·m
  * @note  三个量都在函数内部做量化，传入值必须落在 DM_*_MIN/MAX 之间。
  */
void DM_motor_MIT_ctrl(CAN_HandleTypeDef *hcan, uint16_t motor_id, float pos, float vel, float kp,
                       float kd, float torq);

#endif
