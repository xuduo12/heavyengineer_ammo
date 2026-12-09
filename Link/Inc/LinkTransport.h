/**
  * @file    LinkTransport.h
  * @brief   通用分片传输层：把长度不定的报文切成 8 字节 CAN 帧，并反向重组
  *
  * 这一层完全不懂"命令""反馈"这类业务含义，只认 (bus, id) 两条通道。
  *
  * ---------------------------------------------------------------------------
  * 线路格式
  * ---------------------------------------------------------------------------
  * 两种帧格式由通道登记时的 short_frame 决定：
  *
  *   A. 单帧模式（short_frame = true）：一帧就是一条消息
  *        byte 0..1 : 16 位小端消息序号（库自动填写）
  *        byte 2..7 : 业务数据
  *      用于心跳这种"自带 6 字节即可"的短消息。
  *
  *   B. 分片模式（short_frame = false）：4 数据字节/帧
  *        byte 0..1 : 16 位小端消息序号（同一消息的所有分片相同）
  *        byte 2    : 分片号，从 0 开始
  *        byte 3    : 消息净载荷长度 size（不含 CRC）
  *        byte 4..7 : 净载荷的第 4*part .. 4*part+3 字节
  *      净载荷之后紧跟 2 字节 CRC16，同样参与分片。
  *      CRC16 算法：CCITT-FALSE（初值 0xFFFF，多项式 0x1021），
  *      覆盖范围 = 净载荷 size 字节，不包含序号/分片头。
  *      最后一片若不足 4 字节，剩余字节必须填 0。
  *
  * ---------------------------------------------------------------------------
  * 并发模型
  * ---------------------------------------------------------------------------
  *   C2C_OnCanFrame   —— 只允许在 CAN 接收中断里调用：只做长度检查 + 入队。
  *   C2C_Service      —— 只允许某一个任务周期调用：出队、组包、校验、发片。
  *   C2C_Publish      —— 任意任务调用（内部短暂关中断保护）。
  *   C2C_GetSnapshot/GetStats —— 任意任务只读。
  *   关中断只覆盖"复制固定长度缓冲区"这一小段，组包/CRC 都在任务上下文完成。
  */
#ifndef LINK_TRANSPORT_H
#define LINK_TRANSPORT_H

#include "LinkTypes.h"

/**
  * @brief 一条单向通道的物理描述
  * @note  tx = true 为发送通道（本板发布、对端接收）；
  *        tx = false 为接收通道（对端发布、本板接收）。
  *        同一总线上 (bus, id) 必须唯一，C2C_Init 会检查。
  */
typedef struct
{
    uint8_t  bus;        /**< 1=CAN1，2=CAN2 */
    uint16_t id;         /**< 11 位标准帧 ID，<= 0x7FF */
    bool     tx;         /**< true = **本板发布**这条通道（发送）；false = 本板接收。
                          *   注意语义方向：它不是"C2C 的收/发模式"，而是
                          *   "这块板子在这条通道上是发送方还是接收方"。 */
    bool     short_frame;/**< true=8 字节单帧（无分片头、无 CRC） */
    uint32_t timeout_ms; /**< 接收通道的在线判定超时；也必须 < INT32_MAX */
} c2c_route_t;

/**
  * @brief 登记全部通道并绑定发送回调
  * @param routes 通道表，必须在整个运行期保持有效（通常是常量表）
  * @param count  通道数量，1..LINK_MAX_CHANNELS
  * @param send   发送回调（通常是 LinkCan_Send）
  * @retval true  登记成功
  * @retval false 任一参数非法、总线号越界、ID 越界或在同一总线上重复
  * @note  只能在 CAN 启动前调用一次；失败时不替换原有配置，运行中不重新初始化。
  */
bool C2C_Init(const c2c_route_t *routes, size_t count, c2c_send_fn send);

/**
  * @brief 提交一条待发消息（同一通道只保留最新一条）
  * @param channel C2C_Init 时的下标
  * @param data    净载荷
  * @param size    净载荷长度，1..LINK_MAX_PAYLOAD；单帧模式必须正好 8
  * @retval true   已缓存，将在后续 C2C_Service 中发出
  * @retval false  通道号越界 / 不是发送通道 / 长度非法
  * @note  只能由任务调用。若上一条尚未发完就被覆盖，tx_replaced 会 +1。
  */
bool C2C_Publish(unsigned channel, const void *data, size_t size);

/**
  * @brief CAN 接收中断入口：只入队，不组包、不解码、不产生动作
  * @param bus  1=CAN1，2=CAN2
  * @param id   标准帧 ID
  * @param data 8 字节负载
  * @param size 实际 DLC
  * @param now  HAL_GetTick() 时间戳（调用方取一次传入，减少中断里读时基）
  * @retval true  该 ID 属于本模块（含结构非法但已识别的帧）
  * @retval false 不属于任何已登记的接收通道，调用方应继续交给自己解析
  * @note  必须在 CAN 接收中断上下文调用，不可在任务中调用。
  */
bool C2C_OnCanFrame(uint8_t bus, uint16_t id, const uint8_t *data, size_t size, uint32_t now);

/**
  * @brief 传输层主循环：排空接收队列 + 按预算推进各发送通道
  * @param now HAL_GetTick()
  * @note  必须由唯一一个任务按固定周期调用（本工程在 Data_Task 里，5ms）。
  *        每次调用最多发出 LINK_TX_FRAMES_PER_SERVICE 片（在 LinkConfig.h 里调），
  *        通道间轮转分享这个预算，因此一条 32 字节命令（9 片）约两个周期发完。
  *        不会阻塞：邮箱满时原地保留，下一周期继续。
  */
void C2C_Service(uint32_t now);

/**
  * @brief 读取某接收通道最新的完整报文
  * @param channel C2C_Init 时的下标
  * @param out     输出；调用前会被清零
  * @param now     HAL_GetTick()
  * @retval true   通道在线（收到过且未超时）
  * @retval false  离线 / 通道号非法 / 该通道是发送通道
  * @note  无论返回值如何，out 中的报文内容都被填充，可用于"看一眼最后的旧值"。
  */
bool C2C_GetSnapshot(unsigned channel, c2c_snapshot_t *out, uint32_t now);

/**
  * @brief 读取某通道的收发计数
  * @retval true 读取成功（out 已填充）；false 通道号非法
  */
bool C2C_GetStats(unsigned channel, c2c_stats_t *out);

#endif
