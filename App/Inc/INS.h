#ifndef INS_H
#define INS_H

#include "main.h"

#include "BMI088.h"
#include "VQF_filter.h"
#include "alg_filter.h"
#include "arm_math.h"
#include "dm_imu.h"
#include "stdbool.h"

/* ==========================================================================
 * 姿态数据结构
 * ========================================================================== */

/**
  * @brief 姿态解算结果
  * @note  欧拉角单位是"度"，角速度单位是"rad/s"，不要混用。
  *        跨 ±180 会跳变的角度（yaw）请优先用 yaw_total。
  */
typedef struct
{
    float pitch;            /**< 俯仰角，度，±90 */
    float roll;             /**< 横滚角，度，±180 */
    float yaw;              /**< 偏航角，度，±180（在 ±180 处跳变） */
    float yawfilter;        /**< yaw 滑动平均滤波值，度 */
    float q[4];             /**< 姿态四元数 [w, x, y, z] */
    float yaw_total;        /**< 累计偏航角，度，可跨 ±180 连续累加（推荐使用） */
    float yaw_total_filter; /**< 累计偏航角滤波值 */
    float gyro_roll;        /**< X 轴角速度，rad/s */
    float gyro_pitch;       /**< Y 轴角速度，rad/s */
    float gyro_yaw;         /**< Z 轴角速度，rad/s */
    float accel[3];         /**< 三轴加速度，m/s² */
    float cur_temp;         /**< BMI088 芯片温度，℃ */
} data_ins_t;

/** 姿态数据全局单例（由 INS.c 维护，其他模块只读）。 */
extern data_ins_t data_ins;

/** 累计偏航角快捷变量，等价于 data_ins.yaw_total。 */
extern float yawplace;

/* ==========================================================================
 * 对外接口
 * ========================================================================== */

/**
  * @brief 板载 IMU 初始化（BMI088 + VQF）
  * @note  正常由 INS_Task 内部调用；若别处需要先单独启动 IMU 也可手动调用。
  */
void INS_Board_Init(void);

/**
  * @brief 把本周期解算结果写入全局 data_ins
  * @param gyro  原始角速度（rad/s，三轴）
  * @param accel 滤波后的加速度（m/s²，三轴）
  * @note  只在 INS_Task 里调用，避免多处写入造成数据撕裂。
  */
void INS_UpdateDataIns(const float gyro[3], const float accel[3]);

/**
  * @brief 姿态解算任务（5ms / 200Hz，用 vTaskDelayUntil 保证等间隔）
  * @note  VQF 的积分依赖采样间隔，必须保持 5ms；
  *        同时 vqf_init 的第二个参数也必须写 0.005f。
  */
void INS_Task(void const *argument);

#endif
