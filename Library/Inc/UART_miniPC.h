/**
  * @file    UART_miniPC.h
  * @brief   自瞄上位机通信（USART1 接收）
  *
  * 协议取自自瞄工程 tpid（英雄自瞄通信接口 v1.2 / v1.3），
  * **单位已按自瞄侧新协议改为弧度**：
  *
  *   帧结构：帧头 + 帧尾定界，无 CRC
  *     AA 55 | CMD(1) | SEQ(1) | LEN=8 | 数据(8) | 0xFF      整帧 14B
  *
  *   host -> MCU  CMD=0x01（20~30Hz）
  *     yaw   (float32, rad, 相对角)
  *     pitch (float32, rad, 相对角)
  *     fire  (uint8, 单发请求)
  *     flags (uint8, bit0=request_arm bit1=host_ready bit2=debug)
  *     reserved(2B, 0)
  *
  * 说明：原 tpid 协议里这两个字段是 int16 的 0.01°；自瞄侧会改成弧度发，
  * 所以这里直接按 float32 弧度解析，不再做 0.01° 换算。
  */
#ifndef UART_MINIPC
#define UART_MINIPC

#include "main.h"
#include "fifo.h"
#include "referee.h"

/* ---------------- 协议 1：平射（帧头帧尾定界，无 CRC） ---------------- */
#define UART_MINIPC_FRAME_LEN        14        /* AA55 + CMD + SEQ + LEN + 8B数据 + FF */
#define UART_MINIPC_PAYLOAD_LEN      8
#define UART_MINIPC_HEAD0            0xAA
#define UART_MINIPC_HEAD1            0x55
#define UART_MINIPC_TAIL             0xFF
#define UART_MINIPC_CMD_TARGET       0x01      /* 算法 -> 电控 目标帧 */
#define UART_MINIPC_CMD_STATE        0x81      /* 电控 -> 算法 状态帧 */
#define UART_MINIPC_TAIL_OFF         13        /* 帧尾偏移 */

/* 看门狗：超时没收到目标帧就认为自瞄离线 */
#define UART_MINIPC_WATCHDOG_MS      300

/* 角度格式：int16 小端，1 LSB = 1e-4 rad（双向都是） */
#define UART_MINIPC_ANG_LSB          0.0001f
#define UART_MINIPC_ANG_RAW(x)       ((int16_t)((x) / UART_MINIPC_ANG_LSB))
#define UART_MINIPC_ANG_RAD(raw)     ((float)(raw) * UART_MINIPC_ANG_LSB)

/* 限位（弧度），与自瞄协议一致：yaw ±90°，pitch -30..45° */
#define UART_MINIPC_YAW_LIMIT        1.5707963f  /* ±90° */
#define UART_MINIPC_PITCH_MIN        (-0.5235988f) /* -30° */
#define UART_MINIPC_PITCH_MAX        0.7853982f    /* +45° */

/* host flags 位定义 */
#define UART_MINIPC_FLAG_REQUEST_ARM 0x01
#define UART_MINIPC_FLAG_HOST_READY  0x02
#define UART_MINIPC_FLAG_DEBUG       0x04

/* 状态帧 status 位定义（电控 -> 算法） */
#define UART_MINIPC_ST_READY         0x01
#define UART_MINIPC_ST_FIRING        0x02
#define UART_MINIPC_ST_FAULT         0x04
#define UART_MINIPC_ST_ARMED         0x08
#define UART_MINIPC_ST_AT_TARGET     0x10

/* 状态帧 fault 枚举 */
#define UART_MINIPC_FAULT_NONE       0
#define UART_MINIPC_FAULT_OVERCURRENT 1
#define UART_MINIPC_FAULT_ENC_ERR    2
#define UART_MINIPC_FAULT_TIMEOUT    3
#define UART_MINIPC_FAULT_LIMIT      4
#define UART_MINIPC_FAULT_OTHER      5

/* 上行状态帧周期（建议 100Hz，文档也写 100Hz） */
#define UART_MINIPC_STATE_PERIOD_MS  10

/* 自瞄目标（给控制层用）
 *
 * 注意：yaw_abs / pitch_abs 是**相对角**（相对"收到这一帧时的电机位置"），
 * 单位**弧度**（自瞄侧已改成弧度发）。
 * 所以控制层必须：
 *   1. 在 frame_seq 变化时（收到新帧）记录一次基准 = 当前电机位置；
 *   2. 之后一直用 基准 + 自瞄角 作为目标，直到下一帧到来。
 * 否则每拍都重新加一次"当前 + 角度"会一直累加（失控）。
 */
typedef struct
{
    float    yaw_abs;      /* rad，相对角的 yaw 偏移 */
    float    pitch_abs;    /* rad，相对角的 pitch 偏移 */
    uint8_t  fire;         /* 1=请求单发 */
    uint8_t  flags;        /* UART_MINIPC_FLAG_* */
    uint32_t rx_ms;        /* 最近一次收到合法帧的时刻 */
    uint8_t  valid;        /* 是否曾收到过合法帧 */
    uint32_t frame_seq;    /* 每收到一帧 +1，控制层据此识别"新帧" */
    uint8_t  proto_seq;    /* 最近一帧的协议 SEQ，用于去重（重复帧不累加） */
} data_miniPC_aim_t;

/* 上行状态帧（电控 -> 算法）的负载
 * 角度格式同下行：int16 小端，1 LSB = 1e-4 rad。
 *   offset 5..6 : yaw   (int16)
 *   offset 7..8 : pitch (int16)
 *   offset 9    : status (UART_MINIPC_ST_*)
 *   offset 10   : fault  (UART_MINIPC_FAULT_*)
 *   offset 11..12: mcu_ms (uint16)
 */
typedef struct
{
    float    yaw;      /* rad，编码器 yaw 真实角 */
    float    pitch;    /* rad，编码器 pitch 真实角 */
    uint8_t  status;   /* UART_MINIPC_ST_* */
    uint8_t  fault;    /* UART_MINIPC_FAULT_* */
} data_miniPC_state_t;

/* 接收缓冲 */
#define UART_RX_BUF_LENGHT           40
#define UART_TX_BUF_LENGHT           256

extern data_miniPC_aim_t   data_miniPC_aim;
extern data_miniPC_state_t data_miniPC_state;

void miniPC_Init(void);
void miniPC_PollTask(void);
void uart_miniPC_Init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num);
void uart_miniPC_unpack_data(int n);

/* 目标帧是否在线（看门狗） */
uint8_t miniPC_target_online(uint32_t now_ms);

/**
  * @brief 控制层填状态帧（编码器弧度真实角 + status/fault）
  * @note  在 Gimbal 任务里每周期调用一次即可；发送由 miniPC_PollTask 按周期做。
  */
void miniPC_set_state(float yaw_rad, float pitch_rad, uint8_t status, uint8_t fault);

/** @brief 手动发一次状态帧（一般不用调，PollTask 会按周期自动发）。 */
void uart_miniPC_send_state(void);

#endif
