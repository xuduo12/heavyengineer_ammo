/**
  * @file    LinkChannel.c
  * @brief   通道表实现：一张 const 数组描述所有通道，收发方向自动判定
  *
  * 本文件是"配置"与"机制"之间唯一的桥梁：
  *   上层只叫名字（link_channel_t），下层只认 (bus, id, tx)，
  *   名字与物理通道的对应关系在这里、且只在这里确定。
  */
#include "LinkChannel.h"

#include "LinkCan.h"
#include "LinkTime.h"
#include "LinkTransport.h"
#include "main.h"
#include "RobotConfig.h"

#include <string.h>

/* 通道层状态（诊断可见） */
link_channel_status_t link_channel_status;

#if ROBOT_LINK_ENABLED

/* ==========================================================================
 * 1. 通道表
 * --------------------------------------------------------------------------
 * 字段顺序：{ 总线, CAN ID, 来源节点, 目的节点(0=广播), 是否单帧, 超时ms }
 *
 * 顺序必须与 LinkChannel.h 里的 link_channel_t 枚举完全一致。
 * ========================================================================== */
typedef struct
{
    uint8_t bus;         /**< 本地 CAN 编号：1 或 2 */
    uint16_t id;         /**< 11 位标准帧 ID */
    uint8_t source;      /**< 发布该消息的节点 */
    uint8_t destination; /**< 目标节点，0 = 广播 */
    bool short_frame;    /**< true = 8 字节单帧（心跳），false = 分片（命令/反馈） */
    uint32_t timeout_ms; /**< 接收超时 */
} link_def_t;

static const link_def_t link_table[LINK_CH_COUNT] = {
    [LINK_CH_CHASSIS_HEARTBEAT] = {ROBOT_LINK_BUS, LINK_ID_CHASSIS_HEARTBEAT, 1, 0, true,
                                   LINK_PEER_TIMEOUT_MS},
    [LINK_CH_GIMBAL_HEARTBEAT] = {ROBOT_LINK_BUS, LINK_ID_GIMBAL_HEARTBEAT, 2, 0, true,
                                  LINK_PEER_TIMEOUT_MS},
    [LINK_CH_ARM_HEARTBEAT] = {ROBOT_LINK_BUS, LINK_ID_ARM_HEARTBEAT, 3, 0, true,
                               LINK_PEER_TIMEOUT_MS},
    [LINK_CH_GIMBAL_COMMAND] = {ROBOT_LINK_BUS, LINK_ID_GIMBAL_COMMAND, 1, 2, false,
                                LINK_CHANNEL_TIMEOUT_MS},
    [LINK_CH_GIMBAL_STATUS] = {ROBOT_LINK_BUS, LINK_ID_GIMBAL_STATUS, 2, 1, false,
                               LINK_CHANNEL_TIMEOUT_MS},
};

/* 编译期自检：枚举数量必须和上面的表一致 */
_Static_assert(sizeof(link_table) / sizeof(link_table[0]) == (size_t)LINK_CH_COUNT,
               "link_table 的行数与 link_channel_t 不一致");

/* 心跳通道固定排在枚举最前面三个（CHASSIS / GIMBAL / ARM），
 * 因此"节点号 - 1"就是本板的心跳通道下标。 */
_Static_assert((int)LINK_CH_CHASSIS_HEARTBEAT == 0 && (int)LINK_CH_GIMBAL_HEARTBEAT == 1 &&
                   (int)LINK_CH_ARM_HEARTBEAT == 2,
               "心跳通道必须是前三个，否则心跳下标计算失效");

/**
  * @brief 通道 -> 传输层通道下标的映射
  * @note  -1 表示"该通道与本板无关或登记失败"，此时收发接口直接返回 false。
  */
static int link_index[LINK_CH_COUNT];

/**
  * @brief 通道在本板上的方向记录
  * @note  传输层的 route.tx 只表示"这是一条发送通道"，但它不能阻止
  *        C2C_Publish 往接收通道里塞数据（C2C_OnCanFrame 是跳过 tx 通道的，
  *        但发送方向反过来没人管）。所以这里单独记一份本板方向，
  *        让 Publish 只能作用于真正的发送通道。
  */
static bool link_is_tx[LINK_CH_COUNT];

/* 心跳发送节拍 */
static uint32_t heartbeat_ms;
static bool heartbeat_sent;

/* ==========================================================================
 * 2. 底层发送回调
 * ========================================================================== */

/** @brief 传输层回调：把一片数据交给 CAN 驱动，并把 HAL 状态翻译成本层结果。 */
static c2c_send_result_t send_frame(uint8_t bus, uint16_t id, const uint8_t data[8])
{
    uint8_t r = LinkCan_Send(bus, id, data);
    return r == HAL_OK ? C2C_SEND_OK : r == HAL_BUSY ? C2C_SEND_BUSY : C2C_SEND_ERROR;
}

/* ==========================================================================
 * 3. 初始化
 * ========================================================================== */

bool LinkChannel_Init(void)
{
    /* 只尝试一次：失败后不允许运行中重新初始化，避免出现半配置状态 */
    if (link_channel_status.initialized)
        return !link_channel_status.config_error;

    c2c_route_t routes[LINK_MAX_CHANNELS];
    unsigned count = 0;

    for (unsigned i = 0; i < (unsigned)LINK_CH_COUNT; i++)
    {
        const link_def_t *d = &link_table[i];
        link_index[i] = -1;
        link_is_tx[i] = false;

        /* ---- 方向判定：本板是发布方？接收方？还是完全不参与？
         *
         * 三种情况：
         *   1. 本板就是发布方                    -> 发送通道（tx = true）
         *   2. 目的为广播(0)或本板               -> 接收通道（tx = false）
         *   3. 别人之间的通道（两个都不是本板）  -> 完全不登记
         *
         * 注意第 2 条的判定必须排除掉"本板无关"的情形：单看
         * destination 不够，因为广播通道(0)对所有板都成立。 ---- */
        bool tx = (d->source == LINK_LOCAL_NODE);
        bool rx = (d->destination == 0 || d->destination == LINK_LOCAL_NODE);
        if (!tx && !rx)
            continue; /* 别人之间的通道，本板不登记、不监听，省 RAM 和 CPU */

        /* ---- 合法性检查：任一通道有问题就整体失败 ---- */
        if (count >= LINK_MAX_CHANNELS || d->bus < 1 || d->bus > 2 ||
            (d->bus == 1 ? !ROBOT_ENABLE_CAN1 : !ROBOT_ENABLE_CAN2))
            goto fail;

        link_index[i] = (int)count;
        link_is_tx[i] = tx;
        routes[count++] = (c2c_route_t){.bus = d->bus,
                                        .id = d->id,
                                        .tx = tx,
                                        .short_frame = d->short_frame,
                                        .timeout_ms = d->timeout_ms};
    }

    if (!C2C_Init(routes, count, send_frame))
        goto fail;

    link_channel_status.initialized = true;
    return true;

fail:
    /* 进入错误态：本板所有板间收发都被拒绝，但固件照常运行（电机输出由
     * ROBOT_MOTOR_OUTPUT_ENABLED 与上层安全联锁独立把关） */
    link_channel_status.config_error = true;
    link_channel_status.initialized = true;
    return false;
}

/* ==========================================================================
 * 4. 周期服务
 * ========================================================================== */

void LinkChannel_Service(uint32_t now)
{
    if (!link_channel_status.initialized || link_channel_status.config_error)
        return;

    link_channel_status.service_ms = now;

    /* ---- 心跳：按 LINK_HEARTBEAT_MS 节拍发布 ----
     * 应用数据只有 6 字节能上线（前 2 字节被传输层写成消息序号）：
     *   [版本][保留][心跳标识 1][本节点号][时间戳低 2 字节]
     * 接收端目前不解析心跳载荷，只判断"收到过 / 多久没收到"，故不影响功能。 */
    if (!heartbeat_sent || (uint32_t)(now - heartbeat_ms) >= LINK_HEARTBEAT_MS)
    {
        uint8_t data[8] = {0, 0, 1, (uint8_t)LINK_LOCAL_NODE, 0, 0, 0, 0};
        for (unsigned i = 0; i < 4; i++)
            data[4 + i] = (uint8_t)(now >> (8 * i));

        /* 心跳通道固定是"本节点号 - 1"（编译期已断言三个心跳在前） */
        link_channel_t channel = (link_channel_t)((unsigned)LINK_LOCAL_NODE - 1U);
        if (LinkChannel_Publish(channel, data, sizeof(data)))
        {
            heartbeat_ms = now;
            heartbeat_sent = true;
        }
    }

    /* ---- 推进传输层：组包 + 发片 ---- */
    C2C_Service(now);
}

/* ==========================================================================
 * 5. 收发接口
 * ========================================================================== */

/** @brief 通道层是否可用（已初始化、没有配置错误、且该通道在本板已登记）。 */
static bool usable(link_channel_t channel)
{
    return link_channel_status.initialized && !link_channel_status.config_error &&
           (unsigned)channel < (unsigned)LINK_CH_COUNT && link_index[channel] >= 0;
}

bool LinkChannel_OnCanFrame(uint8_t bus, uint16_t id, const uint8_t *data, size_t size,
                            uint32_t now)
{
    return link_channel_status.initialized && !link_channel_status.config_error &&
           C2C_OnCanFrame(bus, id, data, size, now);
}

bool LinkChannel_Publish(link_channel_t channel, const void *data, size_t size)
{
    /* 只允许往"本板确实是发布方"的通道里写：接收通道调 Publish 一律拒绝，
     * 否则本板发出去的数据会和收到的快照共用同一块缓冲，语义错乱。 */
    if (!usable(channel) || !link_is_tx[channel])
        return false;
    return C2C_Publish((unsigned)link_index[channel], data, size);
}

bool LinkChannel_GetSnapshot(link_channel_t channel, c2c_snapshot_t *out, uint32_t now)
{
    if (out)
        memset(out, 0, sizeof(*out));
    /* 只读接收通道；对发送通道调用 GetSnapshot 无意义（那是本板自己发的） */
    if (!usable(channel) || link_is_tx[channel])
        return false;
    return C2C_GetSnapshot((unsigned)link_index[channel], out, now);
}

bool LinkChannel_GetStats(link_channel_t channel, c2c_stats_t *out)
{
    if (out)
        memset(out, 0, sizeof(*out));
    return usable(channel) && C2C_GetStats((unsigned)link_index[channel], out);
}

/**
  * @brief 板间发送白名单：只放行"本板确实是发布方"的通道
  * @note  这个检查与 ROBOT_MOTOR_OUTPUT_ENABLED 无关，任何情况下都生效。
  *        它保证即使上层把电机控制帧的 ID 误传到 LinkCan_Send，也发不出去。
  *        （旧实现曾在 ROBOT_MOTOR_OUTPUT_ENABLED=1 时直接放行——那正好是
  *         电机真会动的场合，白名单反而失效，已修正。）
  */
bool LinkChannel_TxAllowed(uint8_t bus, uint16_t id)
{
    if (!link_channel_status.initialized || link_channel_status.config_error)
        return false;
    for (unsigned i = 0; i < (unsigned)LINK_CH_COUNT; i++)
        if (link_is_tx[i] && link_table[i].bus == bus && link_table[i].id == id)
            return true;
    return false;
}

bool LinkChannel_PeerOnline(uint8_t peer, uint32_t now, uint32_t *age_ms)
{
    if (age_ms)
        *age_ms = UINT32_MAX;
    if (peer < 1U || peer > 3U)
        return false;

    /* 对端节点号 -> 心跳通道（顺序固定为 CHASSIS / GIMBAL / ARM） */
    c2c_snapshot_t msg;
    if (!LinkChannel_GetSnapshot((link_channel_t)(peer - 1U), &msg, now))
        return false;

    if (age_ms)
        *age_ms = msg.age_ms;
    return true;
}

#else /* !ROBOT_LINK_ENABLED —— 整个模块被编译关闭时的空实现 */

bool LinkChannel_Init(void)
{
    return true;
}

void LinkChannel_Service(uint32_t now)
{
    (void)now;
}

bool LinkChannel_OnCanFrame(uint8_t bus, uint16_t id, const uint8_t *data, size_t size, uint32_t now)
{
    (void)bus;
    (void)id;
    (void)data;
    (void)size;
    (void)now;
    return false;
}

bool LinkChannel_Publish(link_channel_t channel, const void *data, size_t size)
{
    (void)channel;
    (void)data;
    (void)size;
    return false;
}

bool LinkChannel_GetSnapshot(link_channel_t channel, c2c_snapshot_t *out, uint32_t now)
{
    if (out)
        memset(out, 0, sizeof(*out));
    (void)channel;
    (void)now;
    return false;
}

bool LinkChannel_GetStats(link_channel_t channel, c2c_stats_t *out)
{
    if (out)
        memset(out, 0, sizeof(*out));
    (void)channel;
    return false;
}

bool LinkChannel_TxAllowed(uint8_t bus, uint16_t id)
{
    (void)bus;
    (void)id;
    return false;
}

bool LinkChannel_PeerOnline(uint8_t peer, uint32_t now, uint32_t *age_ms)
{
    (void)peer;
    (void)now;
    if (age_ms)
        *age_ms = UINT32_MAX;
    return false;
}

#endif
