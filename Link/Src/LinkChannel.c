/**
  * @file    LinkChannel.c
  * @brief   具名通道表实现：把 LinkConfig.h 里的通道定义翻译成传输层路由表
  *
  * 本文件是"配置"与"机制"之间的唯一桥梁：
  *   上层只叫名字（link_topic_t），下层只认 (bus, id, tx)，
  *   名字和物理通道的对应关系在这里、且只在这里确定。
  */
#include "LinkChannel.h"

#include "LinkCan.h"
#include "LinkTime.h"
#include "LinkTransport.h"
#include "main.h"

#include <string.h>

/* 通道层状态（诊断可见） */
link_channel_status_t link_channel_status;

#if ROBOT_LINK_ENABLED

/* ==========================================================================
 * 1. 通道表本体
 * ========================================================================== */

/** 通道表的一项：把 X-macro 展开成结构体初值。 */
typedef struct
{
    uint8_t  bus;         /**< 本地 CAN 编号 */
    uint16_t id;          /**< 标准帧 ID */
    uint8_t  source;      /**< 发布该消息的节点 */
    uint8_t  destination; /**< 目标节点，0 = 广播 */
    bool     short_frame; /**< true = 8 字节单帧 */
    uint32_t timeout;     /**< 通道级超时 ms */
} link_definition_t;

#define LINK_DEF_ENTRY(name, bus, id, src, dst, short_, timeout) {bus, id, src, dst, short_, timeout},
static const link_definition_t definitions[] = {LINK_CHANNEL_TABLE(LINK_DEF_ENTRY)};
#undef LINK_DEF_ENTRY

/* 编译期自检：枚举里的 topic 数量必须与通道表行数一致 */
_Static_assert(sizeof(definitions) / sizeof(definitions[0]) == (unsigned)LINK_TOPIC_COUNT,
               "LINK_CHANNEL_TABLE and link_topic_t are out of sync");

/* 编译期自检：本节点号在 Init 里被减 1 用作心跳 topic 下标，必须落在心跳段内 */
_Static_assert((unsigned)LINK_LOCAL_NODE <= 3U, "LINK_LOCAL_NODE out of range");

/**
  * @brief topic -> 传输层通道下标的映射
  * @note  -1 表示"该 topic 与本板无关或登记失败"，此时 Publish/GetSnapshot 直接返回 false。
  */
static int indices[LINK_TOPIC_COUNT];

/* 心跳发送节拍 */
static uint32_t heartbeat_ms;
static bool     heartbeat_sent;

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

    for (unsigned i = 0; i < (unsigned)LINK_TOPIC_COUNT; i++)
    {
        const link_definition_t *d = &definitions[i];
        indices[i] = -1;

        /* ---- 方向判定：本板是发布方？还是接收方？还是完全不参与？ ---- */
        bool tx = (d->source == LINK_LOCAL_NODE);
        if (!tx && d->destination != 0 && d->destination != LINK_LOCAL_NODE)
            continue;   /* 别人之间的通道，本板不登记、不监听，省 RAM 和 CPU */

        /* ---- 合法性检查：任一通道有问题就整体失败 ---- */
        if (count >= LINK_MAX_CHANNELS || d->bus < 1 || d->bus > 2 ||
            (d->bus == ROBOT_CAN1_BUS ? !ROBOT_ENABLE_CAN1 : !ROBOT_ENABLE_CAN2))
            goto fail;

        indices[i] = (int)count;
        routes[count++] = (c2c_route_t){
            .bus = d->bus, .id = d->id, .tx = tx, .short_frame = d->short_frame, .timeout_ms = d->timeout};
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
     * 应用数据布局（6 字节）：[0]=版本 [1]=保留 [2]=心跳标识 1 [3]=本节点号
     *                        [4..7]=本板毫秒时间戳(小端)
     * 传输层会把前 2 字节改写成消息序号，所以**真正上线**的是：
     *   [seq_lo seq_hi ver 0 1 node ts_lo ts_lo+1]
     * 也就是说 4 字节时间戳只有低 2 字节发得出去（单帧就只有 8 字节）。
     * 当前接收端不解析心跳载荷，只判断"收到过 / 多久没收到"，故不影响功能；
     * 若将来要在心跳里传递有效信息，请先缩短时间戳字段或改用分片通道。
     * 详见 docs/双板通信协议.md 第 4 节。 */
    if (!heartbeat_sent || (uint32_t)(now - heartbeat_ms) >= LINK_HEARTBEAT_MS)
    {
        uint8_t data[8] = {0, 0, 1, (uint8_t)LINK_LOCAL_NODE, 0, 0, 0, 0};
        for (unsigned i = 0; i < 4; i++)
            data[4 + i] = (uint8_t)(now >> (8 * i));

        /* 心跳 topic 固定是"本节点号 - 1"（CHASSIS/GIMBAL/ARM 三个顺序排列） */
        link_topic_t topic = (link_topic_t)((unsigned)LINK_LOCAL_NODE - 1U);
        if (LinkChannel_Publish(topic, data, sizeof(data)))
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

bool LinkChannel_OnCanFrame(uint8_t bus, uint16_t id, const uint8_t *data, size_t size,
                            uint32_t now)
{
    return link_channel_status.initialized && !link_channel_status.config_error &&
           C2C_OnCanFrame(bus, id, data, size, now);
}

bool LinkChannel_Publish(link_topic_t topic, const void *data, size_t size)
{
    return link_channel_status.initialized && !link_channel_status.config_error &&
           (unsigned)topic < (unsigned)LINK_TOPIC_COUNT && indices[topic] >= 0 &&
           C2C_Publish((unsigned)indices[topic], data, size);
}

bool LinkChannel_GetSnapshot(link_topic_t topic, c2c_snapshot_t *out, uint32_t now)
{
    if (out)
        memset(out, 0, sizeof(*out));
    return link_channel_status.initialized && !link_channel_status.config_error &&
           (unsigned)topic < (unsigned)LINK_TOPIC_COUNT && indices[topic] >= 0 &&
           C2C_GetSnapshot((unsigned)indices[topic], out, now);
}

bool LinkChannel_GetStats(link_topic_t topic, c2c_stats_t *out)
{
    if (out)
        memset(out, 0, sizeof(*out));
    return link_channel_status.initialized && !link_channel_status.config_error &&
           (unsigned)topic < (unsigned)LINK_TOPIC_COUNT && indices[topic] >= 0 &&
           C2C_GetStats((unsigned)indices[topic], out);
}

bool LinkChannel_TxAllowed(uint8_t bus, uint16_t id)
{
#if ROBOT_MOTOR_OUTPUT_ENABLED
    /* 电机总输出被允许时不再限制板间层的发送 —— 但仍然只会有通道表里的 ID
     * 走到这里，因为唯一的调用者是传输层。保留这个分支是为了与旧行为一致。 */
    (void)bus;
    (void)id;
    return true;
#else
    if (!link_channel_status.initialized || link_channel_status.config_error)
        return false;
    for (unsigned i = 0; i < (unsigned)LINK_TOPIC_COUNT; i++)
        if (definitions[i].source == LINK_LOCAL_NODE && definitions[i].bus == bus &&
            definitions[i].id == id)
            return true;
    return false;
#endif
}

bool LinkChannel_PeerOnline(uint8_t peer, uint32_t now, uint32_t *out_age_ms)
{
    if (out_age_ms)
        *out_age_ms = UINT32_MAX;

    /* 对端节点号 -> 心跳 topic（顺序与通道表一致） */
    if (peer < 1U || peer > 3U)
        return false;

    c2c_snapshot_t msg;
    if (!LinkChannel_GetSnapshot((link_topic_t)(peer - 1U), &msg, now))
        return false;

    if (out_age_ms)
        *out_age_ms = msg.age_ms;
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

bool LinkChannel_Publish(link_topic_t topic, const void *data, size_t size)
{
    (void)topic;
    (void)data;
    (void)size;
    return false;
}

bool LinkChannel_GetSnapshot(link_topic_t topic, c2c_snapshot_t *out, uint32_t now)
{
    if (out)
        memset(out, 0, sizeof(*out));
    (void)topic;
    (void)now;
    return false;
}

bool LinkChannel_GetStats(link_topic_t topic, c2c_stats_t *out)
{
    if (out)
        memset(out, 0, sizeof(*out));
    (void)topic;
    return false;
}

bool LinkChannel_TxAllowed(uint8_t bus, uint16_t id)
{
    (void)bus;
    (void)id;
    return false;
}

bool LinkChannel_PeerOnline(uint8_t peer, uint32_t now, uint32_t *out_age_ms)
{
    (void)peer;
    (void)now;
    if (out_age_ms)
        *out_age_ms = UINT32_MAX;
    return false;
}

#endif
