#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H
#ifndef ROBOT_ENABLE_CAN1
#define ROBOT_ENABLE_CAN1 1
#endif
#ifndef ROBOT_ENABLE_CAN2
#define ROBOT_ENABLE_CAN2 1
#endif
/* 电机输出全局开关（状态位，不拦帧）：
 *   - 实际效果：Link.c 置 link_state.output_enabled；LinkGimbal.c 在 ==0 时
 *     把反馈帧 fault 置 LINK_FAULT_LINK。Gimbal/Ammo 的控制与 CAN 发送
 *     不受此宏影响（Gimbal.c/Ammo.c/canx_send_data 未引用该宏，App 层也
 *     未消费 Link_Input_* 的 motion_allowed）。
 *   - 若需要"关掉即完全不出力矩"的硬保护，需在 canx_send_data 或任务入口
 *     自行加守卫（会改变编译产物，改后需重新验证并烧录）。
 * 上台前请先用 0 确认反馈与通信（此时用遥控器档位/断电控制电机）。 */
#define ROBOT_MOTOR_OUTPUT_ENABLED 0
/* 通信验证时可开回显，默认不自动回复测试消息。 */
#ifndef ROBOT_C2C_TEST_ECHO_ENABLED
#define ROBOT_C2C_TEST_ECHO_ENABLED 0
#endif
#endif
