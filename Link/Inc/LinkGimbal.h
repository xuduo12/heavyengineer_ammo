/**
  * @file    LinkGimbal.h
  * @brief   云台侧板间通信业务：把"操控帧"翻译成可用的控制量，把实测打包成反馈帧
  *
  * 与上下层的关系：
  *
  *   LinkChannel (topic GIMBAL_COMMAND)  ──┐
  *                                         ├─> LinkGimbal_Update() ─> link_input（本文件）
  *   LinkChannel (topic GIMBAL_STATUS)   <─┘        ^
  *                                                  │
  *                                    Link_SetFeedback(实测快照)  <── Gimbal_Task / Ammo_Task
  *
  * 为什么需要这一层：操控帧里给的是"累计量"（鼠标累计位移、输入序号），
  * 板间直接转发的原始值不能直接拿去控制。这一层负责：
  *   1. 差分：累计量 -> 本周期增量（并在对端重启时安全地跳过一跳）；
  *   2. 时效：叠加发送端积压时间 source_age_ms，识别"对端反复重发旧数据"；
  *   3. 联锁：把 online / motion_allowed / ammo_mode 归约成几个安全布尔量；
  *   4. 反馈：把本板实测统一打包，非法值绝不外发。
  */
#ifndef LINK_GIMBAL_H
#define LINK_GIMBAL_H

#include <stdbool.h>
#include <stdint.h>

#include "LinkProtocol.h"

/* ==========================================================================
 * 反馈快照（由控制任务填写，每周期一次）
 * ========================================================================== */

/**
  * @brief 本板实测状态快照
  * @note  各字段是否可信由 LINK_FB_*_READY 位表示；没有收到电机反馈的轴
  *        不要置位，更不要填 0 冒充实测值。
  */
typedef struct
{
    uint8_t flags;               /**< LINK_FB_* 就绪位 */
    uint8_t view;                /**< 观察模式回显 */
    uint8_t fault;               /**< 0 正常 / 1 链路或输出保护 / 2 数据非法 */
    float   yaw_deg;             /**< yaw 累计角，度 */
    float   yaw_speed_rad_s;     /**< yaw 角速度，rad/s */
    float   pitch1_deg;          /**< 上俯仰位置，度 */
    float   pitch2_deg;          /**< 下俯仰位置，度 */
    float   yaw_stick_rate_deg_s;/**< yaw 摇杆速率，deg/s */
    float   yaw_mouse_rate_deg_s;/**< yaw 鼠标速率，deg/s */
} link_feedback_snapshot_t;

/* ==========================================================================
 * 操控输入（供 App 层任务读取）
 * ========================================================================== */

/**
  * @brief 从对端解出来、已做过时效与联锁处理的控制量
  * @note  所有"允许动作"相关的字段都是"与"过安全条件之后的**有效值**，
  *        不是对端发来的原始值。原始值放在 command 里仅供观察/调试。
  */
typedef struct
{
    link_command_t command;       /**< 原始解码结果（仅供观察，勿直接用于控制） */

    bool     online;              /**< 操控数据在线且未过期 */
    bool     motion_allowed;      /**< 底盘/云台允许运动 */
    bool     firing_allowed;      /**< 允许发射（等价于 ammo_mode != 0） */
    bool     rearm_required;      /**< 链路恢复后是否要求先回 0 挡（诊断用） */
    uint8_t  ammo_mode;           /**< 0=停 1=发射 2=起轮；已叠加联锁 */

    int16_t  yaw_stick;           /**< 横向摇杆 -1000..1000（已按期清零） */
    int16_t  pitch_stick;         /**< 纵向摇杆 -1000..1000（台阶调试模式下为 0） */
    int16_t  raw_wheel;           /**< 拨轮原始值 */

    int32_t  mouse_dx;            /**< 本周期鼠标横向增量 */
    int32_t  mouse_dy;            /**< 本周期鼠标纵向增量（台阶调试模式下为 0） */
    uint16_t keys_pressed;        /**< 本周期**新按下**的键（边沿） */

    uint8_t  chassis_mode;        /**< 底盘挡位回显 */
    uint8_t  view;                /**< 观察模式回显 */
    uint8_t  mouse_buttons;       /**< 鼠标按键位图 */

    /* ---- 诊断计数 ---- */
    uint32_t last_rx_ms;          /**< 最近一次收到合法操控帧的本板时刻 */
    uint32_t invalid_messages;    /**< 收到但解码失败的帧数 */
    uint32_t tx_rejected;         /**< 反馈发送被拒次数 */
} link_input_t;

/* ==========================================================================
 * 状态与接口
 * ========================================================================== */

/** 当前操控输入，由 LinkGimbal_Update 每周期刷新。读取请用 LinkGimbal_GetInput。 */
extern link_input_t link_input;

/** 对端（底盘板）心跳是否在线，供上层区分"对端挂了"还是"命令通道挂了"。 */
extern bool link_peer_online;

/**
  * @brief 提交本板实测快照，供下一次 LinkGimbal_Update 打包外发
  * @param feedback 实测数据；为 NULL 时表示"本周期没有有效实测"
  * @param sample_ms 采样时刻 HAL_GetTick()
  * @note  可在任何任务调用（内部关中断保护）。不提交或提交过期数据时，
  *        发出的反馈会被标记 fault，而不是沿用旧值冒充真相。
  */
void Link_SetFeedback(const link_feedback_snapshot_t *feedback, uint32_t sample_ms);

/**
  * @brief 通信业务主循环：收命令 + 发反馈
  * @param now HAL_GetTick()
  * @note  由 Link_Update 在控制周期里调用（本工程 5ms）。顺序固定为
  *        "先 Update（收本轮命令、发上一轮反馈），再 SetFeedback"，
  *        因此本周期采集的实测会在下一个周期发出。
  */
void LinkGimbal_Update(uint32_t now);

/**
  * @brief 跨任务读取完整输入快照
  * @param out 输出；为 NULL 直接返回 false
  * @retval true 操控数据在线
  * @note  返回的是**叠加了读取时刻时效检查**的结果，比直接读全局变量安全：
  *        即使控制任务停了很久，这里的 online 也会按时变 false 并清零所有
  *        动作类字段。所以 App 层应当始终走这个接口，不要直接读结构体做判断。
  */
bool LinkGimbal_GetInput(link_input_t *out);

#endif
