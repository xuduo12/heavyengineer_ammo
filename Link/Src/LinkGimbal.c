/**
  * @file    LinkGimbal.c
  * @brief   云台侧板间通信业务实现
  *
  * 一次 LinkGimbal_Update 的完整流程（按代码里的步骤编号对应）：
  *
  *   [1] 取对端操控通道的快照，判断"是否有新消息"（序号或到达时刻变化）
  *   [2] 解码 32 字节操控帧（严格校验，失败即整帧作废并计数）
  *   [3] 计算在线判定：链路年龄 + 发送端积压时间，双重时效
  *   [4] 计算运动许可：必须在线 + 对端明确允许 + 挡位合法
  *   [5] 维护"回 0 挡"提示锁存：掉线/撤许可/对端重启都会重新置位
  *   [6] 只有当本轮与上轮在同一个对端会话、且都允许运动时，才做差分
  *       —— 否则对端重启导致累计量归零，差分会算出一个巨大的假增量
  *   [7] 台阶调试模式下屏蔽 pitch 与鼠标纵向
  *   [8] 原子地把结果发布到 link_input
  *   [9] 打包本板实测反馈并发布；非法/过期则标记 fault 后再发
  *
  * 以上每一步都不产生电机动作，只产出"可以做什么"的结论。
  */
#include "LinkGimbal.h"

#include "LinkChannel.h"
#include "LinkTime.h"
#include "main.h"
#include "cmsis_os.h"

#include <string.h>

/* ==========================================================================
 * 全局状态
 * ========================================================================== */

link_input_t link_input;

/** 最近一次由控制任务提交的实测快照（受关中断保护） */
static link_feedback_snapshot_t actual;
static uint32_t actual_ms;
static bool     actual_seen;

/* ==========================================================================
 * 内部工具
 * ========================================================================== */

/**
  * @brief 求两个 uint32 累计量的差，结果落在 int32 范围内
  * @note  直接写 (int32_t)(a - b) 会依赖"无符号减法后转有符号"的实现定义行为；
  *        这里显式拆开正负两种情况，跨回绕时也能得到正确的增量。
  */
static int32_t delta32(uint32_t a, uint32_t b)
{
    uint32_t d = a - b;
    return d <= INT32_MAX ? (int32_t)d : -1 - (int32_t)(UINT32_MAX - d);
}

/** @brief 关闭全部动作类字段（掉线时统一调用，保证不会有残留的旧命令）。 */
static void clear_actions(link_input_t *in)
{
    in->motion_allowed = false;
    in->firing_allowed = false;
    in->ammo_mode = 0;
    in->yaw_stick = 0;
    in->pitch_stick = 0;
    in->mouse_dx = 0;
    in->mouse_dy = 0;
    in->keys_pressed = 0;
}

/* ==========================================================================
 * 1. 反馈提交
 * ========================================================================== */

void Link_SetFeedback(const link_feedback_snapshot_t *feedback, uint32_t sample_ms)
{
    if (!feedback)
        return;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    actual = *feedback;
    actual_ms = sample_ms;
    actual_seen = true;
    __set_PRIMASK(mask);
}

/* ==========================================================================
 * 2. 输入读取（供 App 层任务使用）
 * ========================================================================== */

bool LinkGimbal_GetInput(link_input_t *out)
{
    if (!out)
        return false;

    /* 原子复制一份，后续计算都在副本上做 */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = link_input;
    __set_PRIMASK(mask);

    /* ---- 读取时刻的二次时效检查 ----
     * Ammo 是独立任务：即使控制任务停更，也不能让它一直沿用旧的发射许可。
     * 这里把"发送端积压 + 本板链路年龄"再加一遍，超过总超时就整体置为无效。 */
    out->online = out->online &&
                  (uint64_t)out->command.source_age_ms +
                          LinkTime_AgeMs(HAL_GetTick(), out->last_rx_ms) <
                      LINK_CONTROL_TIMEOUT_MS;
    if (!out->online)
        clear_actions(out);

    return out->online;
}

/* ==========================================================================
 * 3. 反馈组包
 * ========================================================================== */

/**
  * @brief 把实测快照整理成线上反馈帧并发布
  * @param view 本周期命令里回显的观察模式
  * @param now  HAL_GetTick()
  * @note  三种情况会把 fault 置位后照样发送（而不是干脆不发）：
  *          - 从未提交过反馈 / 反馈已过期 -> fault=1，flags 清空
  *          - 编码后再解码校验不过（例如出现 NaN） -> fault=2 重编一遍
  *        这样对端总能收到一帧"我知道自己状态不对"的明确信息，
  *        而不是因为收不到帧去等待超时。
  */
static void publish_feedback(uint8_t view, uint32_t now)
{
    /* ---- 取反馈快照 ----
     * 注意：snap 是"本板实测快照"(link_feedback_snapshot_t)，
     *       不是"从对端解出的控制量"(link_input_t)，两者字段不同、用途不同。 */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    link_feedback_snapshot_t snap = actual;
    const uint32_t sample = actual_ms;
    const bool have = actual_seen;
    __set_PRIMASK(mask);

    /* ---- 过期或从未提交：标记故障，不冒充有效实测 ---- */
    if (!have || LinkTime_AgeMs(now, sample) > LINK_FEEDBACK_TIMEOUT_MS)
    {
        memset(&snap, 0, sizeof(snap));
        snap.fault = 1;
    }
    snap.view = view;

    /* ---- 快照 -> 线上格式（逐个字段搬运，两侧字段名故意不同以免混淆） ---- */
    link_feedback_t frame = {
        .flags = snap.flags,
        .view = snap.view,
        .fault = snap.fault,
        .yaw_deg = snap.yaw_deg,
        .yaw_speed_rad_s = snap.yaw_speed_rad_s,
        .pitch1_deg = snap.pitch1_deg,
        .pitch2_deg = snap.pitch2_deg,
        .yaw_stick_rate_deg_s = snap.yaw_stick_rate_deg_s,
        .yaw_mouse_rate_deg_s = snap.yaw_mouse_rate_deg_s,
    };

    /* ---- 编码，再用对端的解码规则自检一遍 ---- */
    uint8_t packet[LINK_PROTO_SIZE];
    link_feedback_t checked;
    Link_EncodeFeedback(packet, &frame);
    if (!Link_DecodeFeedback(packet, sizeof(packet), &checked))
    {
        /* 本板数据本身就不合法（例如某个浮点变成了 NaN）：改发纯故障帧 */
        memset(&frame, 0, sizeof(frame));
        frame.fault = 2;
        frame.view = view;
        Link_EncodeFeedback(packet, &frame);
    }

    if (!LinkChannel_Publish(LINK_TOPIC_GIMBAL_STATUS, packet, sizeof(packet)))
        link_input.tx_rejected++;
}

/* ==========================================================================
 * 4. 主循环
 * ========================================================================== */

void LinkGimbal_Update(uint32_t now)
{
    /* ---- 跨周期状态（只在本函数里访问，static 即可） ---- */
    static bool     tracking;      /**< 上一轮是否处于"在线跟踪"状态 */
    static bool     was_allowed;   /**< 上一轮是否允许运动 */
    static bool     seen;          /**< 是否已经见过至少一条消息 */
    static bool     rearm;         /**< "回 0 挡"提示锁存 */
    static bool     rearm_holding; /**< 是否已开始"回 0 挡"计时 */
    static uint32_t rearm_release_ms; /**< 满足回 0 挡后开始计时的时刻 */
    static uint16_t previous_keys; /**< 上一轮的键盘位图，用于求边沿 */
    static uint16_t sequence;      /**< 上一条消息的序号 */
    static uint32_t epoch;         /**< 上一个对端会话号 */
    static uint32_t x, y;          /**< 上一轮鼠标累计量 */
    static uint32_t received;      /**< 上一条消息的到达时刻 */

    /* ================= [1] 取快照并判断是否为一条新消息 ================= */
    c2c_snapshot_t msg = {0};
    link_command_t cmd = {0};
    bool fresh = LinkChannel_GetSnapshot(LINK_TOPIC_GIMBAL_COMMAND, &msg, now);

    /* "新消息"的判据：序号变化或到达时刻变化。用来避免同一条分片组
     * 在每个 5ms 周期里被重复差分计数。 */
    bool new_message = msg.received &&
                       (!seen || sequence != msg.sequence || received != msg.received_ms);
    if (new_message)
    {
        seen = true;
        sequence = msg.sequence;
        received = msg.received_ms;
    }

    /* ================= [2] 解码操控帧 ================= */
    bool decoded = fresh && Link_DecodeInstruction(msg.data, msg.size, &cmd);

    /* ================= [3] 在线判定：链路年龄 + 发送端积压时间 ================= */
    /* 两个年龄都要算上：只有这样才能识别"对端把很久以前的遥控数据反复重发"
     * 这种链路看起来很快、数据其实早就过期的情形。 */
    bool online = decoded && (cmd.flags & LINK_CMD_INPUT_VALID) != 0U &&
                  (uint64_t)cmd.source_age_ms + msg.age_ms < LINK_CONTROL_TIMEOUT_MS;

    /* ================= [4] 运动许可 ================= */
    /* 三条件同时满足才允许：在线、对端明确放开、挡位在运动挡(1/2) */
    bool allowed = online && (cmd.flags & LINK_CMD_MOTION_ALLOWED) != 0U &&
                   (cmd.chassis_mode == 1U || cmd.chassis_mode == 2U);

    /* ================= [5] "回 0 挡"提示锁存 ================= */
    bool same_session = tracking && epoch == cmd.input_epoch;
    /* 掉线、撤许可、会话号变化（对端重启）任一发生都要重新提示 */
    if (!allowed || !was_allowed || !same_session)
    {
        rearm = true;
        rearm_holding = false;
        rearm_release_ms = 0;
    }
    /* 操作手已经把发射挡、鼠标键都放开：开始计时，持续一段时间后解除提示。
     * 注意用独立的 holding 标志而不是判断 "rearm_release_ms == 0"：
     * HAL_GetTick() 在上电后 200ms 内可能恰好等于 0，那种写法会误判。 */
    if (rearm && allowed && cmd.ammo_mode == 0U && cmd.mouse_buttons == 0U)
    {
        if (!rearm_holding)
        {
            rearm_holding = true;
            rearm_release_ms = now;
        }
        else if ((uint32_t)(now - rearm_release_ms) >= LINK_REARM_HOLD_MS)
        {
            rearm = false;
        }
    }
    else if (!rearm_holding || !allowed)
    {
        /* 又推了发射挡/鼠标键，或已经不允许运动：计时作废 */
        rearm_holding = false;
        rearm_release_ms = 0;
    }

    /* ================= [6] 差分：累计量 -> 本周期增量 ================= */
    /* 说明：invalid_messages / tx_rejected 是累计计数，这里先置 0，
     *       等发布前在临界区里基于最新的 link_input 重新累加（见步骤 [8]）。 */
    link_input_t next = {
        .command = cmd,
        .online = online,
        .motion_allowed = allowed,
        .last_rx_ms = msg.received_ms,
    };

    if (new_message && !decoded)
        next.invalid_messages++;   /* 收到新消息但解不出来：计一次非法 */

    /* 只有在"同一会话 + 连续两轮都允许"时才敢做差分：
     * 对端重启后累计量会归零，此时差分得到的是巨大的负数/正数假增量。 */
    if (allowed && was_allowed && same_session)
    {
        next.mouse_dx = delta32(cmd.mouse_x_total, x);
        next.mouse_dy = delta32(cmd.mouse_y_total, y);
        next.keys_pressed = (uint16_t)(cmd.keys & (uint16_t)~previous_keys);
    }

    /* ================= [7] 台阶调试：屏蔽 pitch 与鼠标纵向 ================= */
    if (cmd.flags & LINK_CMD_STAIR_DEBUG)
    {
        next.pitch_stick = 0;
        next.mouse_dy = 0;
    }

    /* ================= [8] 汇总有效控制量 ================= */
    next.rearm_required = rearm;
    next.ammo_mode = (allowed && !rearm && !(cmd.flags & LINK_CMD_STAIR_DEBUG)) ? cmd.ammo_mode : 0;
    next.firing_allowed = next.ammo_mode != 0U;

    /* 未在线时把动作类字段全部清零，避免上层误用残值 */
    if (!online)
        clear_actions(&next);

    next.yaw_stick = cmd.yaw_stick;          /* 摇杆位置本身是"瞬时量"，掉线也不必清 */
    next.raw_wheel = cmd.raw_wheel;
    next.chassis_mode = cmd.chassis_mode;
    next.view = cmd.view;
    next.mouse_buttons = cmd.mouse_buttons;

    /* ---- 记录本轮状态，供下一轮差分与边沿判断 ---- */
    tracking = online;
    was_allowed = allowed;
    epoch = cmd.input_epoch;
    x = cmd.mouse_x_total;
    y = cmd.mouse_y_total;
    previous_keys = cmd.keys;

    /* ---- 原子发布输入快照 ----
     * 注意：tx_rejected 是累计计数，上面的副本 next 可能已经过期；
     *       所以在临界区里基于"最新的" link_input 重新累加，避免丢计数。 */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    next.tx_rejected += link_input.tx_rejected;
    next.invalid_messages += link_input.invalid_messages;
    link_input = next;
    __set_PRIMASK(mask);

    /* ================= [9] 发布本板实测反馈 ================= */
    publish_feedback(cmd.view, now);
}
