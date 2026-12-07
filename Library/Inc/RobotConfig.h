#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H
#ifndef ROBOT_ENABLE_CAN1
#define ROBOT_ENABLE_CAN1 1
#endif
#ifndef ROBOT_ENABLE_CAN2
#define ROBOT_ENABLE_CAN2 1
#endif
/* 电机输出总保护。设为0时bsp_can会拦下所有电机CAN帧（含DM使能/控制、
 * 摩擦轮与拨盘电流），此时Pitch与Ammo任务仍运行、仍更新可观测变量，
 * 但不会驱动任何电机。上台前请先用0确认反馈与通信，再改为1。 */
#define ROBOT_MOTOR_OUTPUT_ENABLED 0
/* 通信验证时可开回显，默认不自动回复测试消息。 */
#ifndef ROBOT_C2C_TEST_ECHO_ENABLED
#define ROBOT_C2C_TEST_ECHO_ENABLED 0
#endif
#define ROBOT_DATA_PERIOD_MS 1U
#define ROBOT_CONTROL_PERIOD_MS 10U
#define ROBOT_STATUS_PERIOD_MS 100U
#define ROBOT_TASK_STACK_WORDS 512U
#endif
