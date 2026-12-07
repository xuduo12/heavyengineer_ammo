#ifndef ROBOT_C2C_CONFIG_H
#define ROBOT_C2C_CONFIG_H
/* 未确定接线前默认关闭，不发送测试帧，不接管现有控制。 */
#ifndef ROBOT_C2C_ENABLED
#define ROBOT_C2C_ENABLED 1
#endif
#define C2C_NODE_CHASSIS 1U
#define C2C_NODE_GIMBAL 2U
#define C2C_NODE_ARM 3U
#ifndef ROBOT_C2C_LOCAL_NODE
#define ROBOT_C2C_LOCAL_NODE C2C_NODE_GIMBAL
#endif
#if ROBOT_C2C_LOCAL_NODE < 1 || ROBOT_C2C_LOCAL_NODE > 3
#error "Invalid ROBOT_C2C_LOCAL_NODE"
#endif
/* 本板用于板间通信的接口：1=CAN1，2=CAN2。
 * 心跳、命令和反馈统一使用它；对端可以选择不同的本地CAN编号。
 * 改宏后重新编译烧录，并将板间线接到对应CAN收发器接口。
 */
#ifndef ROBOT_C2C_BUS
#define ROBOT_C2C_BUS 2U
#endif
#if ROBOT_C2C_BUS != 1U && ROBOT_C2C_BUS != 2U
#error "ROBOT_C2C_BUS must be 1 or 2"
#endif
#define ROBOT_C2C_GIMBAL_BUS ROBOT_C2C_BUS
#define ROBOT_C2C_ARM_BUS ROBOT_C2C_BUS
#define ROBOT_C2C_HEARTBEAT_MS 100U
#define ROBOT_C2C_PEER_TIMEOUT_MS 500U
#define ROBOT_C2C_COMMAND_TIMEOUT_MS 150U
#define ROBOT_C2C_ID_CHASSIS_HEARTBEAT 0x500U
#define ROBOT_C2C_ID_GIMBAL_HEARTBEAT 0x501U
#define ROBOT_C2C_ID_ARM_HEARTBEAT 0x502U
#define ROBOT_C2C_ID_GIMBAL_COMMAND 0x510U
#define ROBOT_C2C_ID_GIMBAL_STATUS 0x511U
#define ROBOT_C2C_ID_ARM_COMMAND 0x520U
#define ROBOT_C2C_ID_ARM_STATUS 0x521U
#define ROBOT_C2C_ID_TEST_TO_PEER 0x530U
#define ROBOT_C2C_ID_TEST_TO_CHASSIS 0x531U

/* 名称, 本地总线, ID, 来源, 目的(0=广播), 是否单帧, 超时ms。
 * 测试通道只用于联调，不产生电机动作。每个物理总线上ID必须唯一。
 */
#define ROBOT_C2C_ID_TEST_TO_GIMBAL 0x532U
#define ROBOT_C2C_ID_TEST_FROM_GIMBAL 0x533U
#define ROBOT_C2C_ID_ARM_PERMISSION 0x522U
#define ROBOT_C2C_CHANNEL_TABLE(X)                                                                 \
    X(CHASSIS_HEARTBEAT, ROBOT_C2C_BUS, ROBOT_C2C_ID_CHASSIS_HEARTBEAT, C2C_NODE_CHASSIS, 0U, 1,   \
      ROBOT_C2C_PEER_TIMEOUT_MS)                                                                   \
    X(GIMBAL_HEARTBEAT, ROBOT_C2C_GIMBAL_BUS, ROBOT_C2C_ID_GIMBAL_HEARTBEAT, C2C_NODE_GIMBAL, 0U,  \
      1, ROBOT_C2C_PEER_TIMEOUT_MS)                                                                \
    X(ARM_HEARTBEAT, ROBOT_C2C_ARM_BUS, ROBOT_C2C_ID_ARM_HEARTBEAT, C2C_NODE_ARM, 0U, 1,           \
      ROBOT_C2C_PEER_TIMEOUT_MS)                                                                   \
    X(GIMBAL_COMMAND, ROBOT_C2C_GIMBAL_BUS, ROBOT_C2C_ID_GIMBAL_COMMAND, C2C_NODE_CHASSIS,         \
      C2C_NODE_GIMBAL, 0, ROBOT_C2C_COMMAND_TIMEOUT_MS)                                            \
    X(GIMBAL_STATUS, ROBOT_C2C_GIMBAL_BUS, ROBOT_C2C_ID_GIMBAL_STATUS, C2C_NODE_GIMBAL,            \
      C2C_NODE_CHASSIS, 0, ROBOT_C2C_COMMAND_TIMEOUT_MS)                                           \
    X(ARM_COMMAND, ROBOT_C2C_ARM_BUS, ROBOT_C2C_ID_ARM_COMMAND, C2C_NODE_CHASSIS, C2C_NODE_ARM, 0, \
      ROBOT_C2C_COMMAND_TIMEOUT_MS)                                                                \
    X(ARM_STATUS, ROBOT_C2C_ARM_BUS, ROBOT_C2C_ID_ARM_STATUS, C2C_NODE_ARM, C2C_NODE_CHASSIS, 0,   \
      ROBOT_C2C_COMMAND_TIMEOUT_MS)                                                                \
    X(ARM_PERMISSION, ROBOT_C2C_ARM_BUS, ROBOT_C2C_ID_ARM_PERMISSION, C2C_NODE_CHASSIS,            \
      C2C_NODE_ARM, 1, ROBOT_C2C_COMMAND_TIMEOUT_MS)                                               \
    X(TEST_TO_PEER, ROBOT_C2C_ARM_BUS, ROBOT_C2C_ID_TEST_TO_PEER, C2C_NODE_CHASSIS, C2C_NODE_ARM,  \
      0, ROBOT_C2C_COMMAND_TIMEOUT_MS)                                                             \
    X(TEST_TO_CHASSIS, ROBOT_C2C_ARM_BUS, ROBOT_C2C_ID_TEST_TO_CHASSIS, C2C_NODE_ARM,              \
      C2C_NODE_CHASSIS, 0, ROBOT_C2C_COMMAND_TIMEOUT_MS)                                           \
    X(TEST_TO_GIMBAL, ROBOT_C2C_GIMBAL_BUS, ROBOT_C2C_ID_TEST_TO_GIMBAL, C2C_NODE_CHASSIS,         \
      C2C_NODE_GIMBAL, 0, ROBOT_C2C_COMMAND_TIMEOUT_MS)                                            \
    X(TEST_FROM_GIMBAL, ROBOT_C2C_GIMBAL_BUS, ROBOT_C2C_ID_TEST_FROM_GIMBAL, C2C_NODE_GIMBAL,      \
      C2C_NODE_CHASSIS, 0, ROBOT_C2C_COMMAND_TIMEOUT_MS)
#endif
