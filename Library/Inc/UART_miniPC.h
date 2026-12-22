/**
  * @file    UART_miniPC.h
  * @brief   自瞄上位机通信（USART1 接收）
  *
  * 协议取自自瞄工程 tpid（英雄自瞄通信接口 v1.2 / v1.3）：
  *
  *   帧结构：帧头 + 帧尾定界，无 CRC
  *     AA 55 | CMD(1) | SEQ(1) | LEN=8 | 数据(8) | 0xFF      整帧 14B
  *
  *   host -> MCU  CMD=0x01（20~30Hz）
  *     yaw_abs(int16, 0.01deg, 绝对角, 0=正前方, ±180 回绕, 限位 ±90)
  *     pitch_abs(int16, 0.01deg, 上正下负, 限位 -30..45)
  *     fire(uint8, 单发请求)
  *     flags(uint8, bit0=request_arm bit1=host_ready bit2=debug)
  *     reserved(2B, 0)
  *
  * 本工程只用到"接收目标帧 → 解析出 yaw/pitch 目标角"。
  * 反发的状态帧（CMD=0x81）保留在代码里但默认不启用。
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

/* 限位（0.01deg），与文档一致 */
#define UART_MINIPC_YAW_LIMIT        9000      /* ±90 度 */
#define UART_MINIPC_PITCH_MIN        (-3000)   /* -30 度 */
#define UART_MINIPC_PITCH_MAX        4500      /* +45 度 */

/* host flags 位定义 */
#define UART_MINIPC_FLAG_REQUEST_ARM 0x01
#define UART_MINIPC_FLAG_HOST_READY  0x02
#define UART_MINIPC_FLAG_DEBUG       0x04

/* 自瞄目标（给控制层用）
 *
 * 注意：yaw_abs / pitch_abs 是**相对角**（相对"收到这一帧时的电机位置"），
 * 不是绝对角。所以控制层必须：
 *   1. 在 frame_seq 变化时（收到新帧）记录一次基准 = 当前电机位置；
 *   2. 之后一直用 基准 + 自瞄角 作为目标，直到下一帧到来。
 * 否则每拍都重新加一次"当前 + 角度"会一直累加（失控）。
 */
typedef struct
{
    int16_t  yaw_abs;      /* 0.01deg，相对角的 yaw 偏移 */
    int16_t  pitch_abs;    /* 0.01deg，相对角的 pitch 偏移 */
    uint8_t  fire;         /* 1=请求单发 */
    uint8_t  flags;        /* UART_MINIPC_FLAG_* */
    uint32_t rx_ms;        /* 最近一次收到合法帧的充刻 */
    uint8_t  valid;        /* 是否曾收到过合法帧 */
    uint32_t frame_seq;    /* 每收到一帧 +1，控制层据此识别"新帧" */
} data_miniPC_aim_t;

/* 接收缓冲 */
#define UART_RX_BUF_LENGHT           40
#define UART_TX_BUF_LENGHT           256

extern data_miniPC_aim_t data_miniPC_aim;

void miniPC_Init(void);
void miniPC_PollTask(void);
void uart_miniPC_Init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num);
void uart_miniPC_unpack_data(int n);

/* 目标帧是否在线（看门狗） */
uint8_t miniPC_target_online(uint32_t now_ms);

#endif
