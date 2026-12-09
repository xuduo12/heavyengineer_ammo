/**
  * @file    LinkConfig.h
  * @brief   双板通信的全部可配置项（唯一配置入口）
  *
  * 这个文件是"双板通信"模块唯一需要按实车硬件改动的地方。改动后请重新
  * 编译烧录，并确认板间 CAN 线接在 ROBOT_LINK_BUS 指定的收发器上。
  *
  * 分层阅读顺序：
  *   LinkConfig.h        本文件      —— 总线/节点/ID/超时等一切常量
  *   LinkTypes.h                     —— 公共数据结构（序号 + 包络 + 统计）
  *   LinkTransport.h/.c              —— 通用分片传输（8 字节单帧 / 多片组包 / CRC16）
  *   LinkChannel.h/.c                —— 具名通道表（topic -> 总线/ID/方向）
  *   LinkProtocol.h/.c               —— 应用层 32 字节报文（命令帧 / 反馈帧）
  *   LinkGimbal.h/.c                 —— 云台侧业务：安全联锁、鼠标差分、反馈组装
  *   Link.h/.c                       —— 对外门面（初始化/收发/状态机）
  *   LinkCan.h/.c / LinkIsr.h/.c     —— 最底层的 CAN 驱动与中断入口
  */
#ifndef LINK_CONFIG_H
#define LINK_CONFIG_H

/* ==========================================================================
 * 1. 总开关与总线选择
 * ========================================================================== */

/** 通信模块总开关：0 时整层编掉，不占 Flash，也不产生任何板间收发。 */
#ifndef ROBOT_LINK_ENABLED
#define ROBOT_LINK_ENABLED 1
#endif

/* 板上两颗 CAN 的编号约定（与 CubeMX/can.c 一致）：
 *   1 = CAN1（MX_CAN1_Init / hcan1）
 *   2 = CAN2（MX_CAN2_Init / hcan2）
 * 云台侧电机挂在 CAN1，拨盘反馈挂在 CAN2，因此高编号的 CAN2 留给板间通信。 */
#define ROBOT_CAN1_BUS 1U
#define ROBOT_CAN2_BUS 2U

/**
  * @brief 本板用于板间通信的 CAN 接口
  * @note  必须接到实际的板间 CAN 收发器上；对端可以选择另一个编号。
  *        改这里之后板间线也要跟着换到对应接口。
  */
#ifndef ROBOT_LINK_BUS
#define ROBOT_LINK_BUS ROBOT_CAN2_BUS
#endif
#if (ROBOT_LINK_BUS != ROBOT_CAN1_BUS) && (ROBOT_LINK_BUS != ROBOT_CAN2_BUS)
#error "ROBOT_LINK_BUS must be 1 (CAN1) or 2 (CAN2)"
#endif

/* 两颗 CAN 是否启用。关闭后 Link_Init 不会为该总线登记任何通道，
 * 上报也直接判定为故障，避免在没接线时误发帧。 */
#ifndef ROBOT_ENABLE_CAN1
#define ROBOT_ENABLE_CAN1 1
#endif
#ifndef ROBOT_ENABLE_CAN2
#define ROBOT_ENABLE_CAN2 1
#endif

/* ==========================================================================
 * 2. 节点身份
 * ========================================================================== */

/** 节点编号：1=底盘板，2=云台板（本仓库），3=机械臂板。 */
#define LINK_NODE_CHASSIS 1U
#define LINK_NODE_GIMBAL  2U
#define LINK_NODE_ARM     3U

/**
  * @brief 本板节点号
  * @note  同一份代码烧到不同板子上时只改这一行，通道方向会自动重排
  *        （发/收由 source/destination 与本节点号比较得出，见 LinkChannel.c）。
  */
#ifndef LINK_LOCAL_NODE
#define LINK_LOCAL_NODE LINK_NODE_GIMBAL
#endif
#if (LINK_LOCAL_NODE < 1) || (LINK_LOCAL_NODE > 3)
#error "LINK_LOCAL_NODE must be 1..3"
#endif

/* ==========================================================================
 * 3. CAN 标准帧 ID 分配
 * --------------------------------------------------------------------------
 *  0x011~0x013  云台俯仰/横滚电机（DM，CAN1）
 *  0x1FF/0x200  大疆电机成组控制帧
 *  0x201~0x207  大疆电机反馈
 *  0x500~0x5FF  板间通信（本模块独占这一段）
 * ========================================================================== */
#define LINK_ID_CHASSIS_HEARTBEAT 0x500U
#define LINK_ID_GIMBAL_HEARTBEAT  0x501U
#define LINK_ID_ARM_HEARTBEAT     0x502U
#define LINK_ID_GIMBAL_COMMAND    0x510U  /* 底盘 -> 云台：操控命令（32 字节分片） */
#define LINK_ID_GIMBAL_STATUS     0x511U  /* 云台 -> 底盘：实测反馈（32 字节分片） */
#define LINK_ID_ARM_COMMAND       0x520U
#define LINK_ID_ARM_STATUS        0x521U
#define LINK_ID_ARM_PERMISSION    0x522U
#define LINK_ID_TEST_TO_PEER      0x530U
#define LINK_ID_TEST_TO_CHASSIS   0x531U
#define LINK_ID_TEST_TO_GIMBAL    0x532U
#define LINK_ID_TEST_FROM_GIMBAL  0x533U

/** 板间通信占用的 ID 区间，供 LinkCan 判断"这一帧是否归我"。 */
#define LINK_ID_FIRST 0x500U
#define LINK_ID_LAST  0x5FFU

/* ==========================================================================
 * 4. 时间常量
 * ========================================================================== */

/** 心跳周期：两端互相知道对方活着，不承载控制量。 */
#define LINK_HEARTBEAT_MS 100U
/** 心跳接收超时：超过这么久没收到对端心跳即判定对端离线。 */
#define LINK_PEER_TIMEOUT_MS 500U
/** 命令/反馈通道的接收超时（通道级，用于 c2c_snapshot_t.online）。 */
#define LINK_CHANNEL_TIMEOUT_MS 150U
/** 应用层操控数据有效期：操控数据比这更旧就禁止新动作（比通道超时更严格）。 */
#define LINK_CONTROL_TIMEOUT_MS 150U
/** 反馈有效期：本板反馈超过这么久没更新，就把反馈标记为故障后照发。 */
#define LINK_FEEDBACK_TIMEOUT_MS 100U
/** 一个分片组的最大生存时间：组包/发片超过它就丢弃重来。 */
#define LINK_GROUP_TIMEOUT_MS 30U
/** 通道封顶：超过这个数量的通道不登记（编译期检查）。 */
#define LINK_MAX_CHANNELS 16U
/** 单个报文的最大净载荷。 */
#define LINK_MAX_PAYLOAD 64U
/** 接收队列深度（ISR -> 任务）。8 字节一项，32 项占 320 字节。 */
#define LINK_RX_QUEUE 32U

/* ==========================================================================
 * 5. 断链/恢复安全策略
 * ========================================================================== */

/**
  * @brief 恢复后要求"回 0 挡"的提示保持时长
  * @note  对端离线、运动许可撤销、或对端重启（input_epoch 变化）都会重新
  *        把 rearm_required 置 1；操作手把摇杆/按键/发射挡都放回 0 之后，
  *        该标志再保持这么久才自动清除。仅是提示与诊断用途，
  *        真正的输出放行条件见 Link.h 中 Link_Output_* 的有效判据。
  */
#define LINK_REARM_HOLD_MS 200U

#endif
