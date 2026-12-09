/**
  * @file    LinkTransport.c
  * @brief   通用分片传输层实现
  *
  * 目录：
  *   1. 内部数据结构与全局状态
  *   2. 小工具：关中断锁、小端读写、CRC16
  *   3. 初始化与发布
  *   4. 接收：中断入队 -> 任务组包 -> 校验 -> 提交快照
  *   5. 发送：消息切片 -> 逐周期推片 -> 完成/超时
  *   6. 对外查询
  *
  * 关键不变量（改动此文件前务必确认仍然成立）：
  *   - ISR 侧只写 queue[]，任务侧只读 queue[]，head/tail/used 由关中断保护。
  *   - 组包缓冲区 assembly[] 与发送缓冲区 active[] 只在任务上下文访问，无需加锁。
  *   - 发送中的整组数据不能被新 Publish 覆盖（新数据先落在 waiting[] 等下一组）。
  *   - 只有 CRC 正确、分片齐全的报文才刷新 snapshot，才可能把通道置为在线。
  */
#include "LinkTransport.h"

#include "LinkTime.h"
#include "cmsis_os.h"
#include "main.h"

#include <limits.h>
#include <string.h>

/* 净载荷 + 2 字节 CRC 的总字节数（分片模式下实际要传的长度） */
#define PACKET_BYTES (LINK_MAX_PAYLOAD + 2U)
/* 分片模式下每帧携带的数据字节数：扣除 2 字节序号 + 1 字节分片号 + 1 字节长度 */
#define FRAG_DATA_BYTES 4U

/* 发片预算从 LinkConfig.h 来（LINK_TX_FRAMES_PER_SERVICE），本文件只做下限保护 */
#if LINK_TX_FRAMES_PER_SERVICE < 1
#error "LINK_TX_FRAMES_PER_SERVICE must be >= 1"
#endif

/* ==========================================================================
 * 1. 内部数据结构与全局状态
 * ========================================================================== */

/** 一条通道的全部运行期状态（收发共用同一个结构，按 route.tx 区分用途） */
typedef struct
{
    c2c_route_t    route;                    /**< 物理描述（由 Init 从常量表复制） */
    c2c_stats_t    stats;                    /**< 统计 */

    /* ---- 接收侧 ---- */
    c2c_snapshot_t snapshot;                 /**< 最近一次完整报文 */
    uint8_t        assembly[PACKET_BYTES];   /**< 正在重组的缓冲区（含 CRC 尾部） */
    uint8_t        assembly_size;            /**< 本组声明的净载荷长度 */
    uint16_t       assembly_sequence;        /**< 本组的消息序号 */
    uint32_t       assembly_ms;              /**< 本组首个分片的到达时刻 */
    uint32_t       bitmap;                   /**< 已收到分片位图，bit n = 第 n 片 */
    bool           assembling;               /**< 是否正在组包 */

    /* ---- 发送侧 ---- */
    uint8_t  waiting[LINK_MAX_PAYLOAD];      /**< 等待开始的下一组净载荷 */
    uint8_t  pending_size;                   /**< waiting 中的长度 */
    uint8_t  active[PACKET_BYTES];           /**< 正在发送的整组（含 CRC 尾部） */
    uint8_t  active_size;                    /**< active 的净载荷长度 */
    uint8_t  fragment;                       /**< 下一个要发的分片号 */
    uint16_t tx_sequence;                    /**< 本通道下一个消息序号 */
    uint32_t pending_ms;                     /**< waiting 写入时刻（用于过期判断） */
    uint32_t active_ms;                      /**< active 开始发送的时刻 */
    bool     pending;                        /**< waiting 是否有待发数据 */
    bool     started;                        /**< active 是否已成功发过至少一片 */
    bool     active_tx;                      /**< 是否正处于"发送中"状态 */
} channel_t;

/** ISR 投递到接收队列的一项：只有 8 字节负载和到达时刻 */
typedef struct
{
    uint8_t  channel; /**< 命中通道的下标 */
    uint8_t  data[8];
    uint32_t time;    /**< 到达时刻（HAL_GetTick） */
} rx_item_t;

static channel_t channels[LINK_MAX_CHANNELS];
static rx_item_t queue[LINK_RX_QUEUE];

/* 环形队列下标：head/tail 只在关中断区内更新；used 是当前项数。 */
static unsigned channel_count, head, tail, used;

/** 每轮 Service 从不同通道开始发片，避免低编号通道长期霸占邮箱。 */
static unsigned service_first;

/** 发送回调，Init 时绑定。为 NULL 表示传输层未就绪。 */
static c2c_send_fn sender;

/* ==========================================================================
 * 2. 小工具
 * ========================================================================== */

/**
  * @brief 进入关中断临界区
  * @retval 进入前的 PRIMASK，用于 unlock 还原
  * @note  CAN 接收中断优先级为 5，FreeRTOS 任务不会屏蔽它，所以 ISR 与任务
  *        之间共享的队列/快照必须显式关中断保护。临界区只做定长 memcpy。
  */
static uint32_t lock(void)
{
    uint32_t m = __get_PRIMASK();
    __disable_irq();
    return m;
}

/** @brief 退出关中断临界区，还原到进入前的屏蔽状态。 */
static void unlock(uint32_t m)
{
    __set_PRIMASK(m);
}

/** @brief 读 16 位小端。 */
static uint16_t read16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

/** @brief 写 16 位小端。 */
static void write16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

/**
  * @brief CRC16/CCITT-FALSE：初值 0xFFFF，多项式 0x1021，不做输入/输出反转
  * @param p    数据首地址
  * @param size 字节数
  * @retval 16 位校验值
  * @note  逐位实现（无查表），约 8 次移位/字节；在 5ms 周期任务里处理
  *        最长的 64 字节报文开销可忽略，换来的是不占 512 字节 Flash 表。
  */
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

/* ==========================================================================
 * 3. 初始化与发布
 * ========================================================================== */

bool C2C_Init(const c2c_route_t *routes, size_t count, c2c_send_fn send)
{
    /* ---- 参数与通道表合法性检查：任何一项不合法就整体拒绝 ---- */
    if (!routes || !send || count == 0 || count > LINK_MAX_CHANNELS)
        return false;
    for (size_t i = 0; i < count; i++)
    {
        if (routes[i].bus < 1 || routes[i].bus > 2 || routes[i].id > 0x7ff ||
            routes[i].timeout_ms == 0 || routes[i].timeout_ms > INT32_MAX)
            return false;
        /* 同一物理总线上的 ID 必须唯一，否则中断里无法区分归属 */
        for (size_t j = 0; j < i; j++)
            if (routes[i].bus == routes[j].bus && routes[i].id == routes[j].id)
                return false;
    }

    /* ---- 通过检查才动全局状态，失败时不破坏原有配置 ---- */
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
    /* 上一条还没被取走就被覆盖：说明生产快于消费，记一次统计 */
    if (c->pending)
        c->stats.tx_replaced++;
    memcpy(c->waiting, data, size);
    c->pending_size = (uint8_t)size;
    c->pending_ms = HAL_GetTick();
    c->pending = true;
    unlock(m);
    return true;
}

/* ==========================================================================
 * 4. 接收
 * ========================================================================== */

bool C2C_OnCanFrame(uint8_t bus, uint16_t id, const uint8_t *data, size_t size, uint32_t now)
{
    /* 线性查表：通道数 <= 16，比排序/二分更简单且开销可忽略 */
    for (unsigned i = 0; i < channel_count; i++)
    {
        channel_t *c = &channels[i];
        if (c->route.tx || c->route.bus != bus || c->route.id != id)
            continue;

        /* 命中本模块的 ID：无论后续是否合法都返回 true，免得调用方重复解析 */
        uint32_t m = lock();
        if (!data || size != 8)
            c->stats.rx_invalid++;          /* DLC 不是 8：直接判非法 */
        else if (used == LINK_RX_QUEUE)
            c->stats.rx_overflow++;          /* 队列满：丢弃，不进临界区做更多工作 */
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

/**
  * @brief 提交一条校验通过的完整报文
  * @param c    通道
  * @param data 净载荷
  * @param size 净载荷长度
  * @param seq  消息序号
  * @param now  提交时刻
  * @note  防重放规则：重复/倒序的序号不会刷新 received_ms，否则对端重发旧帧
  *        就能把"在线"无限延长。
  *
  *        **对端重启的处理**（以前这里是个 bug）：对端重启后序号从 0 重新开始，
  *        如果只要求"通道已超时才接受倒退序号"，那么重启后发来的小序号会一直被
  *        当成重复帧丢弃，直到序号追回旧值为止（按 10ms 一条算，可能要等好几分钟）。
  *        现在的做法：只要距离上一条被接受的报文已经超过一个"静默窗口"
  *        (LINK_RESYNC_MS)，就把序号基线重置——重启必然伴随一段静默，
  *        而正常连续发送的间隔远小于这个窗口，所以不会误判。
  */
static void accept(channel_t *c, const uint8_t *data, uint8_t size, uint16_t seq, uint32_t now)
{
    if (c->snapshot.received)
    {
        uint32_t age = LinkTime_AgeMs(now, c->snapshot.received_ms);
        uint16_t delta = (uint16_t)(seq - c->snapshot.sequence);

        /* ---- 静默超过窗口：认为对端可能重启过，序号基线作废、直接接受 ----
         * 这是唯一允许"倒退序号"通过的情形；其余情况下倒退帧一律当乱序丢弃。 */
        if (age > LINK_RESYNC_MS)
        {
            /* 落到下面直接覆盖基线 */
        }
        else if (delta == 0)
        {
            /* ---- 完全相同的序号：重复帧 ---- */
            c->stats.rx_duplicates++;
            return;
        }
        else if (delta >= 0x8000 && age <= c->route.timeout_ms)
        {
            /* ---- 序号倒退但仍在超时内：多半是乱序的老帧 ---- */
            c->stats.rx_duplicates++;
            return;
        }
    }

    /* 走到这里说明是一条可以接受的报文：整体覆盖基线 */
    uint32_t m = lock();
    memcpy(c->snapshot.data, data, size);
    c->snapshot.size = size;
    c->snapshot.sequence = seq;
    c->snapshot.received_ms = now;
    c->snapshot.received = true;
    c->stats.rx_messages++;
    unlock(m);
}

/**
  * @brief 处理一帧接收数据：单帧直接提交，分片则累积到组包缓冲区
  * @param item 队列项
  * @note  组包规则：
  *          - 不同消息序号 / 不同声明的长度：丢掉旧组重新开始；
  *           若新序号比旧序号还旧则视为重复帧直接丢弃。
  *          - 同一组分片可以乱序到达，用位图判齐。
  *          - 最后一片的填充字节必须为 0，否则判非法（防止对端长度不一致）。
  *          - 收齐后校验 CRC，通过才算一条有效消息。
  */
static void receive_item(const rx_item_t *item)
{
    channel_t *c = &channels[item->channel];
    const uint8_t *d = item->data;
    uint16_t seq = read16(d);

    /* ---- 单帧通道：一帧即一条消息，无 CRC ---- */
    if (c->route.short_frame)
    {
        accept(c, d, 8, seq, item->time);
        return;
    }

    /* ---- 分片通道：解析分片头并做范围检查 ---- */
    unsigned size = d[3];                                 /* 净载荷长度 */
    unsigned part = d[2];                                 /* 分片号 */
    unsigned parts = (size + 2U + 3U) / 4U;               /* 含 CRC 后的分片总数 */
    if (size == 0 || size > LINK_MAX_PAYLOAD || part >= parts)
    {
        c->stats.rx_invalid++;
        return;
    }

    /* 组包超时：丢弃半截数据重新开始 */
    if (c->assembling && LinkTime_AgeMs(item->time, c->assembly_ms) > LINK_GROUP_TIMEOUT_MS)
    {
        c->assembling = false;
        c->stats.rx_expired++;
    }

    /* 序号不一致：可能是重复帧，也可能是新消息打断旧消息 */
    if (c->assembling && seq != c->assembly_sequence)
    {
        uint16_t delta = (uint16_t)(seq - c->assembly_sequence);
        if (delta >= 0x8000)
        {
            c->stats.rx_duplicates++;   /* 更旧的序号：属于上一组，直接丢 */
            return;
        }
        c->assembling = false;          /* 更新的序号：放弃旧组，开始新组 */
    }

    if (!c->assembling)
    {
        c->assembling = true;
        c->assembly_sequence = seq;
        c->assembly_size = (uint8_t)size;
        c->assembly_ms = item->time;
        c->bitmap = 0;
    }

    /* 同一组内长度声明必须一致，否则无法判断哪片是对的 */
    if (c->assembly_size != size)
    {
        c->assembling = false;
        c->stats.rx_invalid++;
        return;
    }

    /* 把本片的 4 个数据字节放到组包缓冲区的对应位置；溢出部分必须是 0 */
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

    /* ---- 分片收齐：校验 CRC 后提交 ---- */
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

/* ==========================================================================
 * 5. 发送
 * ========================================================================== */

/**
  * @brief 推进一个发送通道：必要时开始新的一组，然后尝试发出一片
  * @param c   通道（必须是 tx 通道）
  * @param now HAL_GetTick()
  * @note  一次只发一片，邮箱忙就原地保留到下一个周期。
  *        "正在发送的一组"不会被新 Publish 的数据改写，保证对端收到的
  *        每个分片都属于同一序号、同一长度。
  */
static void transmit(channel_t *c, uint32_t now)
{
    /* 一组发太久还没发完（对端总线异常/邮箱长期占用）：放弃并换新序号 */
    if (c->active_tx && LinkTime_AgeMs(now, c->active_ms) > LINK_GROUP_TIMEOUT_MS)
    {
        c->active_tx = false;
        if (c->started)
            c->tx_sequence++;   /* 序号必须前进，让对端丢弃半截组包 */
        c->stats.tx_expired++;
    }

    /* ---- 从 waiting 取一组新数据开始发送 ---- */
    if (!c->active_tx)
    {
        uint32_t m = lock();
        /* 待发数据放太久就过期（例如总线一直不空），避免发陈旧控制量 */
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
            /* 单帧模式：序号覆盖前两字节；分片模式：CRC 追加到净载荷之后 */
            if (c->route.short_frame)
                write16(c->active, c->tx_sequence);
            else
                write16(c->active + c->active_size, crc16(c->active, c->active_size));
        }
        unlock(m);
    }
    if (!c->active_tx)
        return;

    /* ---- 组装本片的 8 字节帧 ---- */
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
            /* 不足 4 字节的尾部保持 0（对端会检查） */
        }
    }

    /* ---- 交给总线 ---- */
    c2c_send_result_t result = sender(c->route.bus, c->route.id, data);
    if (result == C2C_SEND_BUSY)
    {
        c->stats.tx_busy++;   /* 邮箱满：本片下一周期重发，进度不变 */
        return;
    }
    if (result != C2C_SEND_OK)
    {
        c->stats.tx_errors++; /* 硬错误：本片下一周期重试 */
        return;
    }

    c->stats.tx_frames++;
    c->started = true;
    c->fragment++;

    /* 单帧通道一片即完成；分片通道要等总片数满足 */
    if (c->route.short_frame || c->fragment >= (c->active_size + 5U) / 4U)
    {
        c->active_tx = false;
        c->stats.tx_messages++;
        c->tx_sequence++;
    }
}

/* ==========================================================================
 * 6. 对外接口
 * ========================================================================== */

void C2C_Service(uint32_t now)
{
    if (!sender)
        return;

    /* ---- 第一步：排空接收队列（最多一个队列长度，保证不长时间占 CPU） ---- */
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

    /* ---- 第二步：发送通道推片 ----
     *
     * 为什么不是"每个通道每轮只发一片"：一条 32 字节消息要 9 片，而 5ms 的服务
     * 周期里，心跳(1 片) + 命令(9 片) + 反馈(9 片) 如果每轮各只推 1 片，就永远
     * 追不上生产速度，消息会被拖过 100ms 的反馈有效期 / 150ms 的控制超时。
     *
     * 改成"总预算"：每轮最多推 LINK_TX_FRAMES_PER_SERVICE 片，按通道轮转发。
     * 轮转起点 service_first 每轮递增，保证多条发送通道公平分享预算，
     * 不会让先登记的心跳独占。片数太多时（邮箱满）transmit 会原地保留，
     * 预算剩余部分自然浪费掉，不会忙等。
     */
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
                    budget--;       /* 只有真的发出去了才扣预算 */
                    progressed = true;
                }
            }
            else if (c->assembling && LinkTime_AgeMs(now, c->assembly_ms) > LINK_GROUP_TIMEOUT_MS)
            {
                c->assembling = false;
                c->stats.rx_expired++;
            }
        }
        /* 一整轮下来所有发送通道都推不动（邮箱满/没数据）：别空转，直接结束 */
        if (!progressed)
            break;
    } while (budget > 0);

    /* 轮转起点：让每条通道轮流第一个发片，避免固定优先级饿死后面的通道 */
    service_first = (service_first + 1) % channel_count;
}

bool C2C_GetSnapshot(unsigned index, c2c_snapshot_t *out, uint32_t now)
{
    if (index >= channel_count || !out || channels[index].route.tx)
        return false;
    uint32_t m = lock();
    *out = channels[index].snapshot;
    unlock(m);
    /* 年龄与在线状态在锁外计算：只依赖刚才复制出来的快照 */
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
