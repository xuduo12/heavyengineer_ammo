/**
  * @file    INS.c
  * @brief   姿态解算任务：BMI088 采样 -> 加速度低通 -> VQF 融合 -> 发布欧拉角/四元数
  *
  * 数据流：
  *   BMI088_read(SPI1)                     原始角速度/加速度
  *     -> MovingAvgFilter_Process (5 点)   加速度滑动平均
  *     -> vqf_update / vqf_output          VQF 融合（AHRS）
  *     -> INS_UpdateDataIns                写进全局 data_ins
  *
  * 周期：5ms（200Hz），用 vTaskDelayUntil 保证严格等间隔 ——
  *       VQF 的积分对采样间隔敏感，用 osDelay 累积漂移会降低精度。
  */
#include "INS.h"

#include "cmsis_os.h"

#include <math.h>

/* ==========================================================================
 * 全局与内部状态
 * ========================================================================== */

/** 姿态数据全局单例，其他模块（Gimbal/Ammo/板间反馈）都从这里读。 */
data_ins_t data_ins = {0};

/** 累计偏航角的对外快捷变量（历史沿用，等价于 data_ins.yaw_total）。 */
float yawplace = 0;

/** 加速度三轴滑动平均滤波器（滤波窗口见 INS_Task） */
static MovingAvgFilter_t *accel_mav_filter[3] = {NULL, NULL, NULL};
/** yaw 滑动平均滤波器（当前未在主流程中使用，保留给需要平滑的场合） */
static MovingAvgFilter_t *yaw_mav_filter = NULL;

/** 滤波后的加速度，m/s²。 */
float filtered_accel[3];

/** BMI088 芯片温度，℃（按周期刷新后写入 data_ins.cur_temp）。 */
static float ins_board_temp = 0;

/* ==========================================================================
 * 初始化
 * ========================================================================== */

/**
  * @brief 板载 IMU 初始化：启动 BMI088 与 VQF 滤波器
  * @note  vqf_init 的第二个参数是采样周期（秒）。这里 0.005s 对应任务 5ms，
  *        两处必须保持一致，否则姿态会随时间产生系统性偏差。
  */
void INS_Board_Init(void)
{
    BMI088_Init();
    vqf_init(&vqf_filter, 0.005f);
}

/* ==========================================================================
 * 任务
 * ========================================================================== */

void INS_Task(void const *argument)
{
    (void)argument;

    float gyro[3] = {0, 0, 0};
    float accel[3] = {0, 0, 0};
    float temp = 0;

    INS_Board_Init();

    /* 严格 5ms 周期 */
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(5);

    /* ---- 为三轴分别登记一个 5 点滑动平均滤波器 ---- */
    FilterInitConfig_t mav_cfg = {0};
    mav_cfg.filter_size = 5;
    for (int i = 0; i < 3; i++)
    {
        accel_mav_filter[i] = MovingAvgFilter_Register(&mav_cfg);
        if (accel_mav_filter[i] == NULL)
            Error_Handler();   /* 滤波器池耗尽属于配置错误：直接停机保护 */
    }
    yaw_mav_filter = MovingAvgFilter_Register(&mav_cfg);
    if (yaw_mav_filter == NULL)
        Error_Handler();

    while (1)
    {
        /* ---- 1. 采样原始数据 ---- */
        BMI088_read(gyro, accel, &temp);
        ins_board_temp = temp;

        /* ---- 2. 加速度滤波（抑制高频振动对姿态的干扰） ---- */
        MovingAvgFilter_Process(accel_mav_filter[0], accel[0], &filtered_accel[0]);
        MovingAvgFilter_Process(accel_mav_filter[1], accel[1], &filtered_accel[1]);
        MovingAvgFilter_Process(accel_mav_filter[2], accel[2], &filtered_accel[2]);

        /* ---- 3. VQF 融合并取出结果 ---- */
        vqf_update(&vqf_filter, gyro[0], gyro[1], gyro[2], filtered_accel[0], filtered_accel[1],
                   filtered_accel[2]);
        vqf_output(&vqf_filter);

        /* ---- 4. 发布到全局 ---- */
        INS_UpdateDataIns(gyro, filtered_accel);
        yawplace = data_ins.yaw_total;

        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

/* ==========================================================================
 * 数据发布
 * ========================================================================== */

/**
  * @brief 把本周期解算结果写入全局 data_ins
  * @param gyro  原始角速度（rad/s，三轴）
  * @param accel 滤波后的加速度（m/s²，三轴）
  * @note  yaw_total 是"可跨 ±180 连续累加"的偏航角，云台 Yaw 环和板间反馈
  *        都用它，因为它不会在 ±180 处跳变。
  */
void INS_UpdateDataIns(const float gyro[3], const float accel[3])
{
    data_ins.gyro_roll = gyro[0];
    data_ins.gyro_pitch = gyro[1];
    data_ins.gyro_yaw = gyro[2];

    data_ins.accel[0] = accel[0];
    data_ins.accel[1] = accel[1];
    data_ins.accel[2] = accel[2];

    data_ins.pitch = vqf_filter.pitch;
    data_ins.roll = vqf_filter.roll;
    data_ins.yaw = vqf_filter.yaw;

    data_ins.q[0] = vqf_filter.q[0];
    data_ins.q[1] = vqf_filter.q[1];
    data_ins.q[2] = vqf_filter.q[2];
    data_ins.q[3] = vqf_filter.q[3];

    data_ins.yaw_total = vqf_filter.YawTotalAngle;
    data_ins.cur_temp = ins_board_temp;
}
