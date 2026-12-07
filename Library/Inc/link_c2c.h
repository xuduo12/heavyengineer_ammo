#ifndef LINK_C2C_H
#define LINK_C2C_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#define C2C_MAX_CHANNELS 16U
#define C2C_MAX_PAYLOAD 64U
#define C2C_RX_QUEUE 32U
#define C2C_GROUP_TIMEOUT_MS 30U

/* 一张表描述一个单向通道。tx=false是接收；short_frame=true是固定8字节单帧。 */
typedef struct
{
    uint8_t bus;
    uint16_t id;
    bool tx, short_frame;
    uint32_t timeout_ms;
} c2c_route_t;

typedef enum
{
    C2C_SEND_OK,
    C2C_SEND_BUSY,
    C2C_SEND_ERROR
} c2c_send_result_t;

typedef c2c_send_result_t (*c2c_send_fn)(uint8_t bus, uint16_t id, const uint8_t data[8]);

typedef struct
{
    uint8_t data[C2C_MAX_PAYLOAD], size;
    uint16_t sequence;
    uint32_t received_ms, age_ms;
    bool received, online;
} c2c_snapshot_t;

typedef struct
{
    uint32_t tx_messages, tx_frames, tx_busy, tx_errors, tx_expired, tx_replaced;
    uint32_t rx_messages, rx_invalid, rx_crc_errors, rx_duplicates, rx_expired, rx_overflow;
} c2c_stats_t;

/** @brief CAN启动前登记通道；失败不替换原配置，运行中不重新初始化。 */
bool C2C_Init(const c2c_route_t *routes, size_t count, c2c_send_fn send);
/** @brief 复制最新待发消息；短帧固定8字节，前两字节由库填写序号。仅任务调用。 */
bool C2C_Publish(unsigned channel, const void *data, size_t size);
/** @brief 中断只入队；返回true表示ID归本模块，包含已识别但无效的帧。 */
bool C2C_OnCanFrame(uint8_t bus, uint16_t id, const uint8_t *data, size_t size, uint32_t now);
/** @brief 单一任务周期调用：有限队列处理，每通道最多提交一片，不阻塞。 */
void C2C_Service(uint32_t now);
/** @brief 复制完整消息及本地年龄；返回当前是否在线，不刷新接收时间。 */
bool C2C_GetSnapshot(unsigned channel, c2c_snapshot_t *out, uint32_t now);
/** @brief 复制通道计数；成功提交不等于对端执行。 */
bool C2C_GetStats(unsigned channel, c2c_stats_t *out);
#endif
