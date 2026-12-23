/** @file LinkTypes.h  @brief 双板通信公共数据结构 */
#ifndef LINK_TYPES_H
#define LINK_TYPES_H

#include <stdbool.h>
#include <limits.h>
#include <stddef.h>
#include <stdint.h>

#include "LinkConfig.h"

/** 一次发送的结果 */
typedef enum
{
    C2C_SEND_OK = 0,   /* 已进邮箱 */
    C2C_SEND_BUSY,     /* 邮箱满，下周期重试 */
    C2C_SEND_ERROR,    /* 总线未就绪/白名单拒绝 */
} c2c_send_result_t;

/** 发送回调：把一片 8 字节交给具体总线 */
typedef c2c_send_result_t (*c2c_send_fn)(uint8_t bus, uint16_t id, const uint8_t data[8]);

/** 接收通道的最新完整报文 */
typedef struct
{
    uint8_t  data[LINK_MAX_PAYLOAD];
    uint8_t  size;
    uint16_t sequence;
    uint32_t received_ms;
    uint32_t age_ms;
    bool     received;
    bool     online;
} c2c_snapshot_t;

/** 通道收发计数（诊断用） */
typedef struct
{
    uint32_t tx_messages, tx_frames, tx_busy, tx_errors, tx_expired, tx_replaced;
    uint32_t rx_messages, rx_invalid, rx_crc_errors, rx_duplicates, rx_expired, rx_overflow;
} c2c_stats_t;

#endif
