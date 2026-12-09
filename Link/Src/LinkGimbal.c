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

#include "INS.h"
#include "LinkChannel.h"
#include "LinkTime.h"
#include "RobotConfig.h"
#include "cmsis_os.h"
#include "main.h"
#include "motor.h"

#include <string.h>

/* ==========================================================================
 * 全局状态
 * ========================================================================== */

link_input_t link_input;

/** 最近一次由任务手动提交的实测快照（可选，受关中断保护） */
static link_feedback_snapshot_t manual_fb;
static uint32_t manual_ms;
static bool     manual_seen;

/* ==========================================================================
 * 1. 反馈组包（在本层自动采集，调用方无需参与）
 * --------------------------------------------------------------------------
 * 本层直接读 motor.h 的 data_motor 与 INS.h 的 data_ins 来组装反馈帧，
 * 和重构前的 link_bridge.c / build_feedback() 行为保持一致。
 * 这样 Gimbal_Task / Ammo_Task 一行都不用改。
 * ========================================================================== */

/** 全车电机反馈（motor.c 定义，CAN_receive.c 在中断里填充） */
extern data_motor_t data_motor;
/** 姿态解算结果（INS.c 维护） */
extern data_ins_t data_ins;

/** 电机弧度 -> 度 */
#define LINK_RAD2DEG (180.0f / 3.14159265358979f)

/** @brief IMU 是否已产出有效姿态：未初始化时四元数全 0。 */
static bool imu_ready(void)
{
    float qn = data_ins.q[0] * data_ins.q[0] + data_ins.q[1] * data_ins.q[1] +
               data_ins.q[2] * data_ins.q[2] + data_ins.q[3] * data_ins.q[3];
    return qn > 0.5f;
}

/**
  * @brief 采集本板实测状态，填进反馈帧
  * @note  只上报"确实收到过反馈"的轴：没收到电机反馈时保持对应 READY 位为 0，
  *        而不是填 0 冒充实测值。yaw 优先用 IMU 累计角，IMU 未收敛时退回编码器。
  */
static void sample_feedback(link_feedback_t *fb, bool online)
{
    /* 先整体清零，保证不会把上一轮的残留值发出去 */
    memset(fb, 0, sizeof(*fb));

    /* ---- 俯仰两路：0x11(上) / 0x12(下) ----
     * 判断"是否收到过"用 id 或 p_int 非零：DM 电机反馈里这两个字段任何
     * 一个非零都说明真的解过一帧。 */
    if (data_motor.Pit_motor_measure[0].id != 0 || data_motor.Pit_motor_measure[0].p_int != 0)
    {
        fb->flags |= (uint8_t)LINK_FB_PITCH1_READY;
        fb->pitch1_deg = data_motor.Pit_motor_measure[0].pos * LINK_RAD2DEG;
    }
    if (data_motor.Pit_motor_measure[1].id != 0 || data_motor.Pit_motor_measure[1].p_int != 0)
    {
        fb->flags |= (uint8_t)LINK_FB_PITCH2_READY;
        fb->pitch2_deg = data_motor.Pit_motor_measure[1].pos * LINK_RAD2DEG;
    }

    /* ---- yaw：优先 IMU 累计角，其次电机编码器 ---- */
    if (imu_ready())
    {
        fb->flags |= (uint8_t)LINK_FB_YAW_READY;
        fb->flags |= (uint8_t)LINK_FB_IMU_VALID;
        fb->yaw_deg = data_ins.yaw_total;
        fb->yaw_speed_rad_s = data_ins.gyro_yaw;
    }
    else
    {
        /* IMU 未收敛：用编码器角度兜底（0x13 存在 Pit_motor_measure[2]，
         * 这是历史命名，详见 Library/Inc/motor.h） */
        fb->yaw_deg = data_motor.Pit_motor_measure[2].pos * LINK_RAD2DEG;
    }

    /* ---- 链路不通或输出被全局保护关闭，都算故障 ---- */
    if (!online || !ROBOT_MOTOR_OUTPUT_ENABLED)
        fb->fault = LINK_FAULT_LINK;
}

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
 * 2. 手动反馈提交（可选）
 * --------------------------------------------------------------------------
 * 默认情况下本层会自己从 data_motor / data_ins 采集反馈，调用方不需要做任何事。
 * 如果某个任务想覆盖采集结果（例如由 Ammo 提供"补偿中"标志），
 * 可以调用 Link_SetFeedback() 手动提交一份。
 * ========================================================================== */

void Link_SetFeedback(const link_feedback_snapshot_t *feedback, uint32_t sample_ms)
{
    if (!feedback)
        return;

    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    manual_fb = *feedback;
    manual_ms = sample_ms;
    manual_seen = true;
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
  * @brief 采集（或采用手动提交的）实测，打包成反馈帧并发布
  * @param view 本周期命令里回显的观察模式
  * @param now  HAL_GetTick()
  * @note  数据来源优先级：
  *          1. 任务手动调用过 Link_SetFeedback() 且未过期 -> 用它的；
  *          2. 否则本层自己从 data_motor / data_ins 采集（默认路径）。
  *        这样 Gimbal_Task / Ammo_Task 不调用任何 Link 接口也能正常反馈。
  *
  *        两种异常会把 fault 置位后照样发送（而不是干脆不发）：
  *          - 链路不通 / 输出被全局关闭 -> LINK_FAULT_LINK
  *          - 编码后自检不过（例如出现 NaN） -> LINK_FAULT_DATA
  *        对端总能收到一帧"我知道自己状态不对"的明确信息，
  *        而不是因为收不到帧去傻等超时。
  */
static void publish_feedback(uint8_t view, uint32_t now)
{
    link_feedback_t frame = {0};

    /* ---- 1. 手动提交的快照优先（如果提供且未过期） ---- */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    link_feedback_snapshot_t manual = manual_fb;
    const uint32_t manual_at = manual_ms;
    const bool have_manual = manual_seen;
    __set_PRIMASK(mask);

    if (have_manual && LinkTime_AgeMs(now, manual_at) <= LINK_FEEDBACK_TIMEOUT_MS)
    {
        frame.flags = manual.flags;
        frame.view = manual.view;
        frame.fault = manual.fault;
        frame.yaw_deg = manual.yaw_deg;
        frame.yaw_speed_rad_s = manual.yaw_speed_rad_s;
        frame.pitch1_deg = manual.pitch1_deg;
        frame.pitch2_deg = manual.pitch2_deg;
        frame.yaw_stick_rate_deg_s = manual.yaw_stick_rate_deg_s;
        frame.yaw_mouse_rate_deg_s = manual.yaw_mouse_rate_deg_s;
    }
    else
    {
        /* ---- 2. 默认路径：自己采集 ---- */
        sample_feedback(&frame, link_input.online);
    }

    frame.view = view;

    /* ---- 编码，再用对端的解码规则自检一遍 ---- */
    uint8_t packet[LINK_PROTO_SIZE];
    link_feedback_t checked;
    Link_EncodeFeedback(packet, &frame);
    if (!Link_DecodeFeedback(packet, sizeof(packet), &checked))
    {
        /* 本板数据本身就不合法（例如某个浮点变成了 NaN）：改发纯故障帧 */
        memset(&frame, 0, sizeof(frame));
        frame.fault = LINK_FAULT_DATA;
        frame.view = view;
        Link_EncodeFeedback(packet, &frame);
    }

    if (!LinkChannel_Publish(LINK_CH_GIMBAL_STATUS, packet, sizeof(packet)))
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
    bool fresh = LinkChannel_GetSnapshot(LINK_CH_GIMBAL_COMMAND, &msg, now);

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
