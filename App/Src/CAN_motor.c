/**
  * @file    CAN_motor.c
  * @brief   电机 CAN 反馈帧的分发与解析
  *
  * ---------------------------------------------------------------------------
  * 本板的电机挂法与反馈 ID
  * ---------------------------------------------------------------------------
  *   CAN1（云台侧）：
  *     0x11 -> Pit_motor_measure[0]  俯仰主驱动（DM 电机）
  *     0x12 -> Pit_motor_measure[1]  俯仰从驱动（DM 电机）
  *     0x13 -> Pit_motor_measure[2]  Yaw 驱动（DM 电机，代码里沿用了 Pit 数组）
  *     （0x201~0x206 摩擦轮反馈在 CAN1，但目前由 Ammo 通过其他途径处理，
  *       如需启用把下面被注释掉的分支打开即可）
  *
  *   CAN2（底盘侧 / 板间通信共用）：
  *     0x207 -> Trigger_motor_measure   拨盘电机
  *     !!! 注意：CAN2 同时也是板间通信总线，新增电机 ID 时务必避开
  *         0x500~0x5FF（板间专用段），否则会被 Link 层当成通信帧吞掉。
  *
  * ---------------------------------------------------------------------------
  * 修改指南
  * ---------------------------------------------------------------------------
  *   - 换电机 / 改 ID：只改下面的 switch，不需要动 Link 层和中断函数。
  *   - 新增一路反馈：加一条 case，并在 motor.h 的 data_motor_t 里加对应成员。
  *   - 任何 ID 都不要在两个分支里重复出现（否则后一个永远不触发）。
  */
#include "CAN_motor.h"

#include "LinkIsr.h"
#include "dm_imu.h"
#include "motor.h"

/** 全车电机反馈值结构体（定义见 motor.h，由 motor.c 实体化）。 */
extern data_motor_t data_motor;

/* ==========================================================================
 * 哪一路 CAN 接了哪些设备
 * --------------------------------------------------------------------------
 * 电机反馈 ID 在两颗 CAN 上是会重号的（例如 0x11 在 CAN1 是 DM 俯仰电机，
 * 在别的接法下 0x11 可能挂在 CAN2）。所以这里必须同时按"总线 + ID"分发，
 * 否则同号设备会互相覆盖。
 *
 * 当前接线：
 *   CAN1 : 0x11/0x12/0x13 -> 云台俯仰主/从 + Yaw（DM 电机）
 *   CAN2 : 0x207          -> 拨盘电机；其余 ID 留给板间通信(0x500~0x5FF)
 * ========================================================================== */

/** CAN1 上的电机反馈（云台三轴，DM 电机） */
static bool on_can1(uint16_t id, const uint8_t *data)
{
    switch (id)
    {
        /* ---- 云台三轴 ----
         * 注意：Yaw 的数据存在 Pit_motor_measure[2] 里，这是历史遗留的命名，
         *       见 Gimbal.c 的说明，不要误以为它是"第二组俯仰"。 */
        case 0x11: DM_motor_fbdata(&data_motor.Pit_motor_measure[0], (uint8_t *)data); return true;
        case 0x12: DM_motor_fbdata(&data_motor.Pit_motor_measure[1], (uint8_t *)data); return true;
        case 0x13: DM_motor_fbdata(&data_motor.Pit_motor_measure[2], (uint8_t *)data); return true;

        /* ---- 六路摩擦轮反馈 0x201~0x206：当前未启用 ----
         * 启用前请确认 Ammo_Task 的速度环确实需要这组数据，并保证同一 ID
         * 只在这一处解析（不要同时在别处再写一份）。 */
        // case 0x201: DJ_motor_fbdata(&data_motor.Ammo_motor_measure[0], (uint8_t *)data); return true;
        // case 0x202: DJ_motor_fbdata(&data_motor.Ammo_motor_measure[1], (uint8_t *)data); return true;
        // case 0x203: DJ_motor_fbdata(&data_motor.Ammo_motor_measure[2], (uint8_t *)data); return true;
        // case 0x204: DJ_motor_fbdata(&data_motor.Ammo_motor_measure[3], (uint8_t *)data); return true;
        // case 0x205: DJ_motor_fbdata(&data_motor.Ammo_motor_measure[4], (uint8_t *)data); return true;
        // case 0x206: DJ_motor_fbdata(&data_motor.Ammo_motor_measure[5], (uint8_t *)data); return true;

        /* ---- 底盘侧设备若与云台共总线，在这里追加 ----
         * 例如：case 0x30: c2g_chassis_fbdata(..., data); return true; */
        default: return false;
    }
}

/** CAN2 上的电机反馈（拨盘电机） */
static bool on_can2(uint16_t id, const uint8_t *data)
{
    switch (id)
    {
        /* 拨盘电机：反馈 0x207，控制帧走 CAN2 的 0x1FF 第 3 槽（见 Ammo.c） */
        case 0x207: DJ_motor_fbdata(&data_motor.Trigger_motor_measure, (uint8_t *)data); return true;

        /* ---- 底盘侧反馈帧放这里 ----
         * 板间通信段 0x500~0x5FF 由 Link 层先消费，永远不会走到这里，
         * 所以不必在 case 里再排除它们。 */
        default: return false;
    }
}

bool CanMotor_OnFrame(uint8_t bus, uint16_t id, const uint8_t *data, size_t size)
{
    /* 大疆/DM 电机反馈帧都是 8 字节，长度不对直接放弃（防御性检查） */
    if (!data || size != 8U)
        return false;

    if (bus == ROBOT_CAN1_BUS)
        return on_can1(id, data);
    if (bus == ROBOT_CAN2_BUS)
        return on_can2(id, data);
    return false;
}

void CanMotor_Init(void)
{
    Link_Isr_Init(CanMotor_OnFrame);
}
