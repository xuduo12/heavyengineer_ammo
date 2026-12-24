/**
  * @file    UART_miniPC.h
  * @brief   自瞄上位机通信（USART1，PB7=RX / PA9=TX，115200 8N1，DMA 双缓冲）
  *
  * 协议（源自 tpid，定长 14B，帧头帧尾定界，无 CRC）：
  *   AA 55 | CMD(1) | SEQ(1) | LEN=8 | DATA(8B) | FF
  *
  * 角度编码（上下行一致）：int16 小端，1 LSB = 1e-4 rad。
  *
  *   下行 CMD=0x01 目标帧（括号内为帧内字节偏移）：
  *     yaw   int16 (5..6)    横向增量 delta，弧度
  *     pitch int16 (7..8)    纵向增量 delta，弧度（协议"上正下负"）
  *     fire  uint8 (9)       1=请求单发
  *     flags uint8 (10)      bit0=request_arm  bit1=host_ready  bit2=debug
  *     保留  (11..12)
  *
  *   上行 CMD=0x81 状态帧（10ms 周期回发，100Hz）：
  *     yaw   int16 (5..6)    编码器 yaw 真实角（弧度）
  *     pitch int16 (7..8)    编码器 pitch 真实角（弧度）
  *     status(9)             UART_MINIPC_ST_*
  *     fault(10)             UART_MINIPC_FAULT_*
  *     mcu_ms uint16 (11..12) 发送时间戳低 16 位
  *
  * 调用约定：
  *   1. Data_Task 开头调 miniPC_Init()，每拍循环调 miniPC_PollTask()（解析 + 回发状态帧）；
  *   2. 控制任务填 miniPC_set_state(...) 更新上报的编码器角度与状态；
  *   3. 目标为"增量"语义：frame_seq 变化时累加 yaw_abs / pitch_abs，
  *      在线状态用 miniPC_target_online(now) 判断（看门狗 300ms）。
  */
#ifndef UART_MINIPC
#define UART_MINIPC

#include "main.h"
#include "fifo.h"
#include "referee.h"

/* ---------------- 帧格式 ---------------- */
#define UART_MINIPC_FRAME_LEN        14        /* AA55 + CMD + SEQ + LEN + 8B数据 + FF */
#define UART_MINIPC_PAYLOAD_LEN      8
#define UART_MINIPC_HEAD0            0xAA
#define UART_MINIPC_HEAD1            0x55
#define UART_MINIPC_TAIL             0xFF
#define UART_MINIPC_TAIL_OFF         13        /* 帧尾偏移 */

#define UART_MINIPC_CMD_TARGET       0x01      /* 算法 -> 电控：目标帧 */
#define UART_MINIPC_CMD_STATE        0x81      /* 电控 -> 算法：状态帧 */

/* 载荷在帧内的绝对偏移（下行/上行同位置字段数值相同，语义见注释） */
#define UART_MINIPC_OFF_YAW          5
#define UART_MINIPC_OFF_PITCH        7
#define UART_MINIPC_OFF_FIRE         9
#define UART_MINIPC_OFF_FLAGS        10
#define UART_MINIPC_OFF_STATUS       9
#define UART_MINIPC_OFF_FAULT        10
#define UART_MINIPC_OFF_MS           11

/* 目标帧看门狗：超时未收到合法目标帧即判自瞄离线 */
#define UART_MINIPC_WATCHDOG_MS      300

/* 角度格式：int16 小端，1 LSB = 1e-4 rad（双向） */
#define UART_MINIPC_ANG_LSB          0.0001f
#define UART_MINIPC_ANG_RAW(x)       ((int16_t)((x) / UART_MINIPC_ANG_LSB))
#define UART_MINIPC_ANG_RAD(raw)     ((float)(raw) * UART_MINIPC_ANG_LSB)

/* 单帧载荷限幅（弧度）：yaw ±90°，pitch -30..45° */
#define UART_MINIPC_YAW_LIMIT        1.5707963f
#define UART_MINIPC_PITCH_MIN        (-0.5235988f)
#define UART_MINIPC_PITCH_MAX        0.7853982f

/* host flags 位定义 */
#define UART_MINIPC_FLAG_REQUEST_ARM 0x01
#define UART_MINIPC_FLAG_HOST_READY  0x02
#define UART_MINIPC_FLAG_DEBUG       0x04

/* 状态帧 status 位定义 */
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

/* 上行状态帧周期：10ms = 100Hz */
#define UART_MINIPC_STATE_PERIOD_MS  10

/** 下行目标：增量语义（单位 rad），由控制层累加 */
typedef struct
{
    float    yaw_abs;      /* 本帧 yaw 增量 */
    float    pitch_abs;    /* 本帧 pitch 增量（协议方向，控制层决定符号） */
    uint8_t  fire;         /* 1=请求单发 */
    uint8_t  flags;        /* UART_MINIPC_FLAG_* */
    uint32_t rx_ms;        /* 最近一次合法帧的 HAL_GetTick() */
    uint8_t  valid;        /* 是否曾收到过合法目标帧 */
    uint32_t frame_seq;    /* 每解析一帧合法目标 +1，控制层据此识别新帧 */
} data_miniPC_aim_t;

/** 上行状态内容：由控制层填写，驱动层负责编码发送 */
typedef struct
{
    float    yaw;      /* rad，编码器 yaw 真实角 */
    float    pitch;    /* rad，编码器 pitch 真实角 */
    uint8_t  status;   /* UART_MINIPC_ST_* */
    uint8_t  fault;    /* UART_MINIPC_FAULT_* */
} data_miniPC_state_t;

/* 接收双缓冲长度 / 发送缓冲长度 */
#define UART_RX_BUF_LENGHT           40
#define UART_TX_BUF_LENGHT           256

extern data_miniPC_aim_t   data_miniPC_aim;
extern data_miniPC_state_t data_miniPC_state;

void    miniPC_Init(void);
void    miniPC_PollTask(void);
uint8_t miniPC_target_online(uint32_t now_ms);
void    miniPC_set_state(float yaw_rad, float pitch_rad, uint8_t status, uint8_t fault);
void    uart_miniPC_send_state(void);   /* 立即发一帧状态（底层空闲才发）；周期发送由 PollTask 做 */

#endif
