#ifndef LINK_BRIDGE_H
#define LINK_BRIDGE_H

#include "main.h"
#include <stdbool.h>

/* ================= 新通信协议接入老框架的衔接层 =================
 *
 * 背景: 老框架原来的板间通信是 c2c.c 的单帧 8 字节（0x100/0x101/0x110/0x111），
 *       底盘板换成了新的 32 字节分片协议（0x510/0x511 + 心跳 0x500~0x502）。
 *       本文件把新协议的 GimbalLink/RobotC2C 接进老框架，尽量少改动老代码。
 *
 * 分工:
 *   1. LinkBridge_Init()    —— 在 main.c 的 USER CODE 2 里调用一次，
 *                              与 can_filter_init() 配合（先 filter 后 init）
 *   2. LinkBridge_Service() —— 在 Data_Task 里每周期调用，
 *                              负责 RobotC2C 的收发维护与心跳
 *   3. LinkBridge_Update()  —— 由 Gimbal_Task 每 10ms 调用，
 *                              刷新操控输入并回传本板实测状态
 *
 * 与老框架旧接口的对应关系:
 *   老: data_c2g_gimbal.c2c_info_gimbal_status   -> 新: gimbal_link_input.motion_allowed
 *   老: data_c2g_gimbal.c2c_info_ammo_status     -> 新: gimbal_link_input.ammo_mode
 *   老: data_g2c_gimbal.g2c_info_shim_status     <- LinkBridge 从实测状态回填
 *   老: data_g2c_gimbal.g2c_info_imu_yaw         <- IMU 累计偏航角
 *
 * 这样老框架的 Pitch/Ammo 不需要改，只要把读 VT13_data_rc.status_* 的地方
 * 换成读这里导出的 ctrl 结构即可。
 * ============================================================ */

/* 从新协议解出来、供老框架任务使用的控制量 */
typedef struct
{
    bool     online;               /* 操控数据是否在线且未过期 */
    bool     motion_allowed;       /* 底盘是否允许运动 */
    bool     firing_allowed;       /* 是否允许发射(等价于 ammo_mode != 0) */
    bool     rearm_required;       /* 恢复后是否必须先回0挡 */
    uint8_t  ammo_mode;            /* 0=停 1=发射 2=起轮空转 */
    int16_t  yaw_stick;            /* 摇杆横向，协议范围 ±1000 */
    int16_t  pitch_stick;          /* 摇杆纵向，协议范围 ±1000 */
    int16_t  raw_wheel;            /* 拨轮原始值 */
    int32_t  mouse_dx, mouse_dy;   /* 本周期鼠标增量(已做过累计值差分) */
    uint16_t keys_pressed;         /* 本周期新按下的键 */
    uint8_t  chassis_mode, view, mouse_buttons;
    uint32_t last_rx_ms;
    uint32_t invalid_messages, tx_rejected;
} link_ctrl_t;

extern link_ctrl_t link_ctrl;

/** @brief 初始化板间通信；需在 can_filter_init() 之后调用。 */
bool LinkBridge_Init(void);
/** @brief 通信服务：RobotC2C 收发维护与心跳，放 Data_Task。 */
void LinkBridge_Service(uint32_t now);
/** @brief 刷新操控输入并回传反馈，放 Gimbal_Task，周期 10ms。 */
void LinkBridge_Update(uint32_t now);

#endif
