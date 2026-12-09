#ifndef ROBOT_DEVICES_H
#define ROBOT_DEVICES_H
#define ROBOT_CAN1_BUS 1U
#define ROBOT_CAN2_BUS 2U
#define ROBOT_MOTOR_TIMEOUT_MS 100U
/* 电机接收地址直接在CAN_receive.h填写；没有反馈注册表。
 * 命令ID沿用motor.h原框架宏，具体型号与接线由云台负责人确认。
 * CAN2上的电机地址和组命令须避开底盘设备及C2C的0x500~0x533区间。
 */
#endif
