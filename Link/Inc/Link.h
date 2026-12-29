/**
  * @file    Link.h
  * @brief   双板通信对外门面 —— App 层只需要认识这一个头文件
  *
  * ===========================================================================
  * 一张图看懂调用关系
  * ===========================================================================
  *
  *   main()                       Data_Task(5ms)                  Gimbal_Task(5ms)
  *     │                              │                                │
  *     │ link_can_filter_init()       │ Link_Service(now)              │ Link_Update(now)
  *     │ Link_Init()                  │   └ 心跳 + 传输层收发          │   ├ 收 0x510 操控
  *     ▼                              │                                │   ├ 算联锁/差分
  *   CAN 硬件 ◄──────────────────────┤                                │   └ 发 0x511 反馈
  *     │ 中断                          ▼                                ▼
  *     └─► Link_OnCanFrameIsr ─► 只入队                          App 读 Link_Input_*()
  *
  * ===========================================================================
  * 安全分层（每一层都可以独立把输出关掉）
  * ===========================================================================
  *   1. 应用层：Link_Input_* 只在"在线 + 有许可 + 无重臂锁存"时返回有效值
  *   2. 链路层：Link_Link_State() 汇总在线/许可/重臂，供 UI 与诊断
  *   3. 状态层：ROBOT_MOTOR_OUTPUT_ENABLED（当前仅影响 output_enabled 与故障位，
  *      不拦截 CAN 帧；硬保护需在 canx_send_data 自行加守卫）
  *
  * 任何一层判定失效，最终结果都是"不动作"，而不是"动作但没数据"。
  * ===========================================================================
  */
#ifndef LINK_H
#define LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "LinkConfig.h"
#include "LinkChannel.h"
#include "LinkGimbal.h"
#include "LinkIsr.h"
#include "LinkTypes.h"
#include "can.h"

/* ==========================================================================
 * 链路状态（诊断 / 状态灯 / 上位机）
 * ========================================================================== */

/**
  * @brief 链路健康状况的快照
  * @note  peers 字段来自心跳（对端板子活着吗），
  *        command_online 来自操控通道（对端有控制权吗），两者是不同的事：
  *        很可能心跳在、命令不在 —— 那说明对端处于待机且没下发许可。
  */
typedef struct
{
    bool     initialized;       /**< Link_Init 是否成功 */
    bool     chassis_peer;      /**< 收到过底盘心跳且未超时 */
    bool     arm_peer;          /**< 收到过机械臂心跳且未超时 */
    bool     command_online;    /**< 操控数据在线且未过期 */
    bool     motion_allowed;    /**< 当前允许运动 */
    bool     firing_allowed;    /**< 当前允许发射 */
    bool     rearm_required;    /**< 链路恢复后要求回 0 挡 */
    bool     output_enabled;    /**< 编译期 ROBOT_MOTOR_OUTPUT_ENABLED 是否为 1 */
    uint8_t  ammo_mode;         /**< 当前生效的发射挡位 */
    uint32_t rx_age_ms;         /**< 最近一条操控帧的年龄 */
    uint32_t chassis_hb_age_ms; /**< 底盘心跳年龄 */
    uint32_t invalid_messages;  /**< 累计解码失败次数 */
    uint32_t tx_rejected;       /**< 累计反馈发送被拒次数 */
} link_state_t;

/* ==========================================================================
 * 生命周期
 * ========================================================================== */

/**
  * @brief 初始化板间通信
  * @retval true  通道表登记成功
  * @retval false 通道表有冲突或总线被关闭（此时所有板间收发都会被拒，但固件照常运行）
  * @note  调用顺序必须是：HAL_Init -> MX_CANx_Init -> link_can_filter_init -> Link_Init。
  *        原因：先让 CAN 进入 LISTENING 并打开 FIFO0 中断，初始化窗口内才不会丢帧。
  */
bool Link_Init(void);

/* ==========================================================================
 * 周期调用
 * ========================================================================== */

/**
  * @brief 通信服务：驱动心跳与分片收发
  * @param now HAL_GetTick()
  * @note  必须由**唯一一个**任务按固定周期调用（本工程在 Data_Task，5ms）。
  *        只做通信维护，不产生任何电机动作。
  */
void Link_Service(uint32_t now);

/**
  * @brief 通信业务：收操控命令 + 发实测反馈
  * @param now HAL_GetTick()
  * @note  由控制任务调用（本工程在 Gimbal_Task，5ms），频率与 Link_Service 相同或更高。
  *        会刷新 link_input，并发布 0x511 反馈帧。
  */
void Link_Update(uint32_t now);

/* ==========================================================================
 * 中断入口说明
 * --------------------------------------------------------------------------
 * 本模块**不对外暴露中断入口函数**。CAN 中断链路是：
 *
 *   CAN1_RX0_IRQHandler()  (Core/Src/stm32f4xx_it.c)
 *     └ HAL_CAN_IRQHandler(&hcan1)   (HAL)
 *         └ HAL_CAN_RxFifo0MsgPendingCallback(&hcan1)   <- Link/Src/LinkIsr.c 定义
 *
 * 也就是说 HAL 的弱回调被 Link 层直接接管了，Core 那边不需要任何改动，
 * 也不存在第二个中断入口。分发逻辑见 LinkIsr.c。
 * ========================================================================== */

/* ==========================================================================
 * 读取控制量
 * ========================================================================== */

/**
  * @brief 取一份"已叠加时效检查"的完整输入快照
  * @retval true 操控数据在线
  * @note  这是 App 层的**唯一推荐读取方式**。跨任务安全，且即使控制任务停更，
  *        也会按时把 online/动作字段收回，不会留下过期许可。
  */
bool Link_Input_Read(link_input_t *out);

/** @brief 是否在线（语义同 Link_Input_Read 的返回值）。 */
bool Link_Input_Online(void);
/** @brief 是否允许运动（在线 + 对端许可 + 合法挡位）。 */
bool Link_Input_MotionAllowed(void);
/** @brief 是否允许发射（等价于生效 ammo_mode != 0）。 */
bool Link_Input_FiringAllowed(void);
/** @brief 当前生效的发射挡位：0=停 1=发射 2=起轮。 */
uint8_t Link_Input_AmmoMode(void);

/* ==========================================================================
 * 上报实测
 * ========================================================================== */

/**
  * @brief 提交本板实测快照（下个周期由 Link_Update 打包外发）
  * @param feedback 实测数据
  * @param sample_ms 采样时刻 HAL_GetTick()
  * @note  由控制任务每周期调用一次。不调用或调用过晚，反馈会带 fault 位发出。
  */
void Link_SetFeedback(const link_feedback_snapshot_t *feedback, uint32_t sample_ms);

/* ==========================================================================
 * 诊断
 * ========================================================================== */

/**
  * @brief 取链路状态快照
  * @param now HAL_GetTick()
  * @param out 输出；为 NULL 时仅返回健康与否
  * @retval true 通信层可用且至少对端心跳在线
  */
bool Link_Link_State(uint32_t now, link_state_t *out);

/**
  * @brief 取某个通道的收发计数（调试器里看丢包/CRC 错误用）
  * @param channel 通道名，见 LinkChannel.h 的 link_channel_t
  * @param out     输出
  */
bool Link_Stats(link_channel_t channel, c2c_stats_t *out);

#endif
