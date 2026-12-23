/**
  * @file    LinkTransport.c
  * @brief   分片传输层实现
  */
#include "LinkTransport.h"

#include "LinkTime.h"
#include "cmsis_os.h"
#include "main.h"

#include <limits.h>
#include <string.h>

#define PACKET_BYTES    (LINK_MAX_PAYLOAD + 2U)  /* 净载荷 + 2 字节 CRC */
#define FRAG_DATA_BYTES 4U                       /* 每片 4 个数据字节 */

#if LINK_TX_FRAMES_PER_SERVICE < 1
#error "LINK_TX_FRAMES_PER_SERVICE must be >= 1"
#endif

/** 一条通道的运行期状态（收发共用，按 route.tx 区分） */
typedef struct
{
    c2c_route_t    route;
    c2c_stats_t    stats;

    /* 接收 */
    c2c_snapshot_t snapshot;
    uint8_t        assembly[PACKET_BYTES];
    uint8_t        assembly_size;
    uint16_t       assembly_sequence;
    uint32_t       assembly_ms;
    uint32_t       bitmap;          /* 已收到分片位图 */
    bool           assembling;

    /* 发送 */
    uint8_t  waiting[LINK_MAX_PAYLOAD];
    uint8_t  pending_size;
    uint8_t  active[PACKET_BYTES];
    uint8_t  active_size;
    uint8_t  fragment;
    uint16_t tx_sequence;
    uint32_t pending_ms;
    uint32_t active_ms;
    bool     pending, started, active_tx;
} channel_t;

typedef struct
{
    uint8_t  channel;
    uint8_t  data[8];
    uint32_t time;
} rx_item_t;

static channel_t channels[LINK_MAX_CHANNELS];
static rx_item_t queue[LINK_RX_QUEUE];
static unsigned  channel_count, head, tail, used, service_first;
static c2c_send_fn sender;

/** 关中断临界区：ISR 与任务共享队列/快照用 */
static uint32_t lock(void)
{
    uint32_t m = __get_PRIMASK();
    __disable_irq();
    return m;
}

static void unlock(uint32_t m)
{
    __set_PRIMASK(m);
}

static uint16_t read16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static void write16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

/** CRC16/CCITT-FALSE（初值 0xFFFF，多项式 0x1021） */
static uint16_t crc16(const uint8_t *p, unsigned size)
{
    uint16_t crc = 0xffff;
    for (unsigned i = 0; i < size; i++)
    {
        crc ^= (uint16_t)p[i] << 8;
        for (unsigned bit = 0; bit < 8; bit++)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
    return crc;
}

bool C2C_Init(const c2c_route_t *routes, size_t count, c2c_send_fn send)
{
    if (!routes || !send || count == 0 || count > LINK_MAX_CHANNELS)
        return false;
    for (size_t i = 0; i < count; i++)
    {
        if (routes[i].bus < 1 || routes[i].bus > 2 || routes[i].id > 0x7ff ||
            routes[i].timeout_ms == 0 || routes[i].timeout_ms > INT32_MAX)
            return false;
        for (size_t j = 0; j < i; j++)  /* 同总线 ID 唯一 */
            if (routes[i].bus == routes[j].bus && routes[i].id == routes[j].id)
                return false;
    }

    uint32_t m = lock();
    memset(channels, 0, sizeof(channels));
    channel_count = (unsigned)count;
    sender = send;
    head = tail = used = service_first = 0;
    for (unsigned i = 0; i < channel_count; i++)
        channels[i].route = routes[i];
    unlock(m);
    return true;
}

bool C2C_Publish(unsigned index, const void *data, size_t size)
{
    if (index >= channel_count || !channels[index].route.tx || !data || size == 0 ||
        size > LINK_MAX_PAYLOAD || (channels[index].route.short_frame && size != 8))
        return false;

    uint32_t m = lock();
    channel_t *c = &channels[index];
    if (c->pending)
        c->stats.tx_replaced++;
    memcpy(c->waiting, data, size);
    c->pending_size = (uint8_t)size;
    c->pending_ms = HAL_GetTick();
    c->pending = true;
    unlock(m);
    return true;
}

bool C2C_OnCanFrame(uint8_t bus, uint16_t id, const uint8_t *data, size_t size, uint32_t now)
{
    for (unsigned i = 0; i < channel_count; i++)
    {
        channel_t *c = &channels[i];
        if (c->route.tx || c->route.bus != bus || c->route.id != id)
            continue;

        uint32_t m = lock();
        if (!data || size != 8)
            c->stats.rx_invalid++;
        else if (used == LINK_RX_QUEUE)
            c->stats.rx_overflow++;
        else
        {
            queue[head] = (rx_item_t){.channel = (uint8_t)i, .time = now};
            memcpy(queue[head].data, data, 8);
            head = (head + 1) % LINK_RX_QUEUE;
            used++;
        }
        unlock(m);
        return true;
    }
    return false;
}

/** 提交一条校验通过的报文；重复/倒序的不刷新在线时刻（防重放）。
 *  静默超过 LINK_RESYNC_MS 认为对端重启过，序号基线作废。 */
static void accept(channel_t *c, const uint8_t *data, uint8_t size, uint16_t seq, uint32_t now)
{
    if (c->snapshot.received)
    {
        uint32_t age = LinkTime_AgeMs(now, c->snapshot.received_ms);
        uint16_t delta = (uint16_t)(seq - c->snapshot.sequence);

        if (age > LINK_RESYNC_MS)
        {
            /* 对端可能重启过：序号基线作废，直接接受 */
        }
        else if (delta == 0)
        {
            c->stats.rx_duplicates++;
            return;
        }
        else if (delta >= 0x8000 && age <= c->route.timeout_ms)
        {
            c->stats.rx_duplicates++;
            return;
        }
    }

    uint32_t m = lock();
    memcpy(c->snapshot.data, data, size);
    c->snapshot.size = size;
    c->snapshot.sequence = seq;
    c->snapshot.received_ms = now;
    c->snapshot.received = true;
    c->stats.rx_messages++;
    unlock(m);
}

/** 处理一帧接收数据：单帧直接提交，分片累积到组包缓冲 */
static void receive_item(const rx_item_t *item)
{
    channel_t *c = &channels[item->channel];
    const uint8_t *d = item->data;
    uint16_t seq = read16(d);

    if (c->route.short_frame)
    {
        accept(c, d, 8, seq, item->time);
        return;
    }

    unsigned size = d[3], part = d[2];
    unsigned parts = (size + 2U + 3U) / 4U;
    if (size == 0 || size > LINK_MAX_PAYLOAD || part >= parts)
    {
        c->stats.rx_invalid++;
        return;
    }

    /* 组包超时：丢半截重来 */
    if (c->assembling && LinkTime_AgeMs(item->time, c->assembly_ms) > LINK_GROUP_TIMEOUT_MS)
    {
        c->assembling = false;
        c->stats.rx_expired++;
    }

    /* 序号不一致：旧帧丢弃，新消息打断旧组 */
    if (c->assembling && seq != c->assembly_sequence)
    {
        uint16_t delta = (uint16_t)(seq - c->assembly_sequence);
        if (delta >= 0x8000)
        {
            c->stats.rx_duplicates++;
            return;
        }
        c->assembling = false;
    }

    if (!c->assembling)
    {
        c->assembling = true;
        c->assembly_sequence = seq;
        c->assembly_size = (uint8_t)size;
        c->assembly_ms = item->time;
        c->bitmap = 0;
    }

    if (c->assembly_size != size)
    {
        c->assembling = false;
        c->stats.rx_invalid++;
        return;
    }

    /* 4 个数据字节放到组包缓冲对应位置；溢出部分必须为 0 */
    for (unsigned j = 0; j < FRAG_DATA_BYTES; j++)
    {
        unsigned at = FRAG_DATA_BYTES * part + j;
        if (at < size + 2)
            c->assembly[at] = d[4 + j];
        else if (d[4 + j] != 0)
        {
            c->assembling = false;
            c->stats.rx_invalid++;
            return;
        }
    }
    c->bitmap |= 1UL << part;

    /* 收齐：校验 CRC 后提交 */
    if (c->bitmap == ((1UL << parts) - 1))
    {
        c->assembling = false;
        if (crc16(c->assembly, size) != read16(c->assembly + size))
        {
            c->stats.rx_crc_errors++;
            return;
        }
        accept(c, c->assembly, (uint8_t)size, seq, item->time);
    }
}

/** 推一个发送通道：必要时开始新组，然后尝试发一片 */
static void transmit(channel_t *c, uint32_t now)
{
    if (c->active_tx && LinkTime_AgeMs(now, c->active_ms) > LINK_GROUP_TIMEOUT_MS)
    {
        c->active_tx = false;
        if (c->started)
            c->tx_sequence++;      /* 序号前进，让对端丢弃半截组包 */
        c->stats.tx_expired++;
    }

    if (!c->active_tx)
    {
        uint32_t m = lock();
        if (c->pending && LinkTime_AgeMs(now, c->pending_ms) > c->route.timeout_ms)
        {
            c->pending = false;
            c->stats.tx_expired++;
        }
        if (c->pending)
        {
            memcpy(c->active, c->waiting, c->pending_size);
            c->active_size = c->pending_size;
            c->pending = false;
            c->active_tx = true;
            c->started = false;
            c->active_ms = now;
            c->fragment = 0;
            if (c->route.short_frame)
                write16(c->active, c->tx_sequence);
            else
                write16(c->active + c->active_size, crc16(c->active, c->active_size));
        }
        unlock(m);
    }
    if (!c->active_tx)
        return;

    uint8_t data[8] = {0};
    if (c->route.short_frame)
        memcpy(data, c->active, 8);
    else
    {
        write16(data, c->tx_sequence);
        data[2] = (uint8_t)c->fragment;
        data[3] = c->active_size;
        for (unsigned j = 0; j < FRAG_DATA_BYTES; j++)
        {
            unsigned at = FRAG_DATA_BYTES * c->fragment + j;
            if (at < c->active_size + 2U)
                data[4 + j] = c->active[at];
        }
    }

    c2c_send_result_t result = sender(c->route.bus, c->route.id, data);
    if (result == C2C_SEND_BUSY)
    {
        c->stats.tx_busy++;
        return;
    }
    if (result != C2C_SEND_OK)
    {
        c->stats.tx_errors++;
        return;
    }

    c->stats.tx_frames++;
    c->started = true;
    c->fragment++;
    if (c->route.short_frame || c->fragment >= (c->active_size + 5U) / 4U)
    {
        c->active_tx = false;
        c->stats.tx_messages++;
        c->tx_sequence++;
    }
}

void C2C_Service(uint32_t now)
{
    if (!sender)
        return;

    /* 排空接收队列 */
    for (unsigned n = 0; n < LINK_RX_QUEUE; n++)
    {
        uint32_t m = lock();
        if (!used)
        {
            unlock(m);
            break;
        }
        rx_item_t item = queue[tail];
        tail = (tail + 1) % LINK_RX_QUEUE;
        used--;
        unlock(m);
        receive_item(&item);
    }

    /* 按总预算推片：每轮最多 LINK_TX_FRAMES_PER_SERVICE 片，通道间轮转 */
    unsigned budget = LINK_TX_FRAMES_PER_SERVICE;
    unsigned started_at = service_first;
    do
    {
        bool progressed = false;
        for (unsigned n = 0; n < channel_count && budget > 0; n++)
        {
            channel_t *c = &channels[(started_at + n) % channel_count];
            if (c->route.tx)
            {
                unsigned before = c->stats.tx_frames;
                transmit(c, now);
                if (c->stats.tx_frames != before)
                {
                    budget--;
                    progressed = true;
                }
            }
            else if (c->assembling && LinkTime_AgeMs(now, c->assembly_ms) > LINK_GROUP_TIMEOUT_MS)
            {
                c->assembling = false;
                c->stats.rx_expired++;
            }
        }
        if (!progressed)
            break;
    } while (budget > 0);

    service_first = (service_first + 1) % channel_count;
}

bool C2C_GetSnapshot(unsigned index, c2c_snapshot_t *out, uint32_t now)
{
    if (index >= channel_count || !out || channels[index].route.tx)
        return false;
    uint32_t m = lock();
    *out = channels[index].snapshot;
    unlock(m);
    out->age_ms = out->received ? LinkTime_AgeMs(now, out->received_ms) : UINT32_MAX;
    out->online = out->received && out->age_ms <= channels[index].route.timeout_ms;
    return out->online;
}

bool C2C_GetStats(unsigned index, c2c_stats_t *out)
{
    if (index >= channel_count || !out)
        return false;
    uint32_t m = lock();
    *out = channels[index].stats;
    unlock(m);
    return true;
}
