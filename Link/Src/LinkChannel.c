/**
  * @file    LinkChannel.c
  * @brief   通道表实现：一张 const 数组描述所有通道，收发方向自动判定
  */
#include "LinkChannel.h"

#include "LinkCan.h"
#include "LinkTime.h"
#include "LinkTransport.h"
#include "RobotConfig.h"
#include "main.h"

#include <string.h>

link_channel_status_t link_channel_status;

#if ROBOT_LINK_ENABLED

/* 字段顺序：{ 总线, CAN ID, 来源节点, 目的节点(0=广播), 是否单帧, 超时ms }
 * 顺序必须与 link_channel_t 枚举一致。 */
typedef struct
{
    uint8_t  bus;
    uint16_t id;
    uint8_t  source;
    uint8_t  destination;
    bool     short_frame;
    uint32_t timeout_ms;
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

_Static_assert(sizeof(link_table) / sizeof(link_table[0]) == (size_t)LINK_CH_COUNT,
               "link_table 行数与 link_channel_t 不一致");
_Static_assert((int)LINK_CH_CHASSIS_HEARTBEAT == 0 && (int)LINK_CH_GIMBAL_HEARTBEAT == 1 &&
                   (int)LINK_CH_ARM_HEARTBEAT == 2,
               "心跳通道必须是前三个");

static int  link_index[LINK_CH_COUNT];   /* 通道 -> 传输层下标，-1 表示未登记 */
static bool link_is_tx[LINK_CH_COUNT];   /* 本板方向：true=发送 */
static uint32_t heartbeat_ms;
static bool     heartbeat_sent;

static c2c_send_result_t send_frame(uint8_t bus, uint16_t id, const uint8_t data[8])
{
    uint8_t r = LinkCan_Send(bus, id, data);
    return r == HAL_OK ? C2C_SEND_OK : r == HAL_BUSY ? C2C_SEND_BUSY : C2C_SEND_ERROR;
}

bool LinkChannel_Init(void)
{
    if (link_channel_status.initialized)
        return !link_channel_status.config_error;

    c2c_route_t routes[LINK_MAX_CHANNELS];
    unsigned count = 0;

    for (unsigned i = 0; i < (unsigned)LINK_CH_COUNT; i++)
    {
        const link_def_t *d = &link_table[i];
        link_index[i] = -1;
        link_is_tx[i] = false;

        /* 方向：本板是发布方 -> 发送；目的是广播/本板 -> 接收；否则不登记 */
        bool tx = (d->source == LINK_LOCAL_NODE);
        bool rx = (d->destination == 0 || d->destination == LINK_LOCAL_NODE);
        if (!tx && !rx)
            continue;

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
    link_channel_status.config_error = true;
    link_channel_status.initialized = true;
    return false;
}

void LinkChannel_Service(uint32_t now)
{
    if (!link_channel_status.initialized || link_channel_status.config_error)
        return;

    link_channel_status.service_ms = now;

    /* 心跳：[版本][保留][1][本节点号][时间戳低 2 字节] */
    if (!heartbeat_sent || (uint32_t)(now - heartbeat_ms) >= LINK_HEARTBEAT_MS)
    {
        uint8_t data[8] = {0, 0, 1, (uint8_t)LINK_LOCAL_NODE, 0, 0, 0, 0};
        for (unsigned i = 0; i < 4; i++)
            data[4 + i] = (uint8_t)(now >> (8 * i));

        link_channel_t channel = (link_channel_t)((unsigned)LINK_LOCAL_NODE - 1U);
        if (LinkChannel_Publish(channel, data, sizeof(data)))
        {
            heartbeat_ms = now;
            heartbeat_sent = true;
        }
    }

    C2C_Service(now);
}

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
    if (!usable(channel) || !link_is_tx[channel])
        return false;
    return C2C_Publish((unsigned)link_index[channel], data, size);
}

bool LinkChannel_GetSnapshot(link_channel_t channel, c2c_snapshot_t *out, uint32_t now)
{
    if (out)
        memset(out, 0, sizeof(*out));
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

    c2c_snapshot_t msg;
    if (!LinkChannel_GetSnapshot((link_channel_t)(peer - 1U), &msg, now))
        return false;
    if (age_ms)
        *age_ms = msg.age_ms;
    return true;
}

#else /* ROBOT_LINK_ENABLED == 0 时的空实现 */

bool LinkChannel_Init(void) { return true; }
void LinkChannel_Service(uint32_t now) { (void)now; }

bool LinkChannel_OnCanFrame(uint8_t bus, uint16_t id, const uint8_t *data, size_t size, uint32_t now)
{
    (void)bus; (void)id; (void)data; (void)size; (void)now;
    return false;
}

bool LinkChannel_Publish(link_channel_t channel, const void *data, size_t size)
{
    (void)channel; (void)data; (void)size;
    return false;
}

bool LinkChannel_GetSnapshot(link_channel_t channel, c2c_snapshot_t *out, uint32_t now)
{
    if (out)
        memset(out, 0, sizeof(*out));
    (void)channel; (void)now;
    return false;
}

bool LinkChannel_GetStats(link_channel_t channel, c2c_stats_t *out)
{
    if (out)
        memset(out, 0, sizeof(*out));
    (void)channel;
    return false;
}

bool LinkChannel_TxAllowed(uint8_t bus, uint16_t id) { (void)bus; (void)id; return false; }

bool LinkChannel_PeerOnline(uint8_t peer, uint32_t now, uint32_t *age_ms)
{
    (void)peer; (void)now;
    if (age_ms)
        *age_ms = UINT32_MAX;
    return false;
}

#endif
