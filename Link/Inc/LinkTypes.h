/**
  * @file    LinkTypes.h
  * @brief   双板通信公共数据结构：序号类型、收发快照、通道统计
  *
  * 这里只放"与具体通道无关"的数据类型。上层（LinkGimbal / Link）通过
  * c2c_snapshot_t 读取收到的完整报文，通过 c2c_stats_t 做诊断。
  *
  * 命名说明：c2c_ 前缀为历史沿用（chip-to-chip），全工程统一使用，
  *          不再混用 link_/robot_/gimbal_link_ 等多套前缀。
  */
#ifndef LINK_TYPES_H
#define LINK_TYPES_H

#include <stdbool.h>
#include <limits.h>
#include <stddef.h>
#include <stdint.h>

#include "LinkConfig.h"

/* ==========================================================================
 * 发送结果
 * ========================================================================== */

/** 一次发送尝试的结果，由传输层回传给通道层统计。 */
typedef enum
{
    C2C_SEND_OK = 0,   /**< 已成功塞进 CAN 邮箱 */
    C2C_SEND_BUSY,     /**< 邮箱满：本片留到下一周期重发，不计错误 */
    C2C_SEND_ERROR,    /**< 总线未就绪/白名单拒绝等硬错误 */
} c2c_send_result_t;

/**
  * @brief 发送回调：把一片 8 字节数据交给具体总线
  * @param bus 1=CAN1，2=CAN2
  * @param id  标准帧 ID
  * @param data 8 字节负载（DLC 固定 8）
  */
typedef c2c_send_result_t (*c2c_send_fn)(uint8_t bus, uint16_t id, const uint8_t data[8]);

/* ==========================================================================
 * 接收快照
 * ========================================================================== */

/**
  * @brief 某个接收通道"最后一次完整收到"的报文
  * @note  只有 CRC 通过、分片齐全的完整报文才会刷新这里的字段；
  *        sequence 是发送端维护的 16 位消息序号，用于识别重复帧。
  *        online 只表示"通信在线"，不代表对端允许运动。
  */
typedef struct
{
    uint8_t  data[LINK_MAX_PAYLOAD]; /**< 完整载荷（不含 2 字节 CRC） */
    uint8_t  size;                   /**< 载荷长度，字节 */
    uint16_t sequence;               /**< 发送端消息序号 */
    uint32_t received_ms;            /**< 本地收到时刻（HAL_GetTick） */
    uint32_t age_ms;                 /**< 查询时算出的年龄，见 C2C_GetSnapshot */
    bool     received;               /**< 是否至少收到过一帧 */
    bool     online;                 /**< age_ms <= 通道超时 */
} c2c_snapshot_t;

/* ==========================================================================
 * 通道统计
 * ========================================================================== */

/**
  * @brief 单个通道的收发计数，纯诊断用途，不影响控制逻辑
  * @note  tx_ok 只代表"帧已交给硬件"，不代表对端收到或执行。
  */
typedef struct
{
    /* ---- 发送侧 ---- */
    uint32_t tx_messages;   /**< 完整发出去的消息数（含心跳） */
    uint32_t tx_frames;     /**< 实际发出的 8 字节帧数 */
    uint32_t tx_busy;       /**< 遇到邮箱满的次数（会在下一周期重试） */
    uint32_t tx_errors;     /**< 硬错误次数 */
    uint32_t tx_expired;    /**< 待发数据过期被丢弃 / 分片超时 */
    uint32_t tx_replaced;   /**< 待发数据被新数据覆盖（说明上一条还没发完） */
    /* ---- 接收侧 ---- */
    uint32_t rx_messages;   /**< 完整收到的消息数 */
    uint32_t rx_invalid;    /**< 结构非法（长度/分片号/尾部填充不为 0） */
    uint32_t rx_crc_errors; /**< CRC16 校验失败 */
    uint32_t rx_duplicates; /**< 重复或倒序帧 */
    uint32_t rx_expired;    /**< 组包超时丢弃 */
    uint32_t rx_overflow;   /**< 接收队列溢出（ISR 丢掉） */
} c2c_stats_t;

#endif
