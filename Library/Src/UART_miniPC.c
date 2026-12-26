/**
  * @file    UART_miniPC.c
  * @brief   自瞄上位机通信实现（USART1 DMA 双缓冲接收 + 任务内解析，协议见 .h）
  *
  * 分层：
  *   ISR（USART1_IRQHandler）：只切 DMA 缓冲、记录本次有效字节数、置就绪标志；
  *   任务（miniPC_PollTask）  ：按"有效长度"扫帧解析 + 按 5ms 周期回发状态帧（200Hz）。
  */
#include "UART_miniPC.h"
#include <string.h>

data_miniPC_aim_t   data_miniPC_aim   = {0};
data_miniPC_state_t data_miniPC_state = {0};

static uint8_t usart1_buf[2][UART_RX_BUF_LENGHT];

/* 中断与任务共享的就绪标志 / 本次有效字节数（ISR 写、任务读后清） */
static volatile uint8_t  miniPC_rx_ready[2] = {0, 0};
static volatile uint16_t miniPC_rx_len[2]   = {0, 0};

static uint8_t  miniPC_tx_seq = 0;
static uint32_t miniPC_tx_ms  = 0;

extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef  hdma_usart1_rx;
extern DMA_HandleTypeDef  hdma_usart1_tx;

static uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static void     put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static float    clampf(float v, float lo, float hi) { return v > hi ? hi : (v < lo ? lo : v); }

static void miniPC_DmaStart(void);
static void miniPC_ParseBuf(int n);

/** @brief 使能串口 DMA 与 IDLE 中断，启动 DMA 双缓冲接收（Data_Task 开头调一次） */
void miniPC_Init(void)
{
    miniPC_DmaStart();
}

static void miniPC_DmaStart(void)
{
    SET_BIT(huart1.Instance->CR3, USART_CR3_DMAR);
    SET_BIT(huart1.Instance->CR3, USART_CR3_DMAT);
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);

    /* 双缓冲 RX：M0/M1 固定指向两块静态缓冲 */
    __HAL_DMA_DISABLE(&hdma_usart1_rx);
    while (hdma_usart1_rx.Instance->CR & DMA_SxCR_EN)
        __HAL_DMA_DISABLE(&hdma_usart1_rx);
    __HAL_DMA_CLEAR_FLAG(&hdma_usart1_rx, DMA_LISR_TCIF1);

    hdma_usart1_rx.Instance->PAR   = (uint32_t)&(USART1->DR);
    hdma_usart1_rx.Instance->M0AR  = (uint32_t)usart1_buf[0];
    hdma_usart1_rx.Instance->M1AR  = (uint32_t)usart1_buf[1];
    __HAL_DMA_SET_COUNTER(&hdma_usart1_rx, UART_RX_BUF_LENGHT);
    SET_BIT(hdma_usart1_rx.Instance->CR, DMA_SxCR_DBM);
    __HAL_DMA_ENABLE(&hdma_usart1_rx);

    /* TX 走 DMA（状态帧），PAR 同样指向 USART1->DR */
    __HAL_DMA_DISABLE(&hdma_usart1_tx);
    while (hdma_usart1_tx.Instance->CR & DMA_SxCR_EN)
        __HAL_DMA_DISABLE(&hdma_usart1_tx);
    hdma_usart1_tx.Instance->PAR = (uint32_t)&(USART1->DR);
}

/** @brief 解析一帧 CMD=0x01 目标；成功则写入绝对目标角并递增 frame_seq */
static uint8_t miniPC_ParseTarget(const uint8_t *f)
{
    if (f[UART_MINIPC_TAIL_OFF] != UART_MINIPC_TAIL || f[4] != UART_MINIPC_PAYLOAD_LEN)
        return 0;

    data_miniPC_aim.yaw_abs   = clampf(UART_MINIPC_ANG_RAD((int16_t)get_u16(f + UART_MINIPC_OFF_YAW)),
                                       -UART_MINIPC_YAW_LIMIT, UART_MINIPC_YAW_LIMIT);
    data_miniPC_aim.pitch_abs = clampf(UART_MINIPC_ANG_RAD((int16_t)get_u16(f + UART_MINIPC_OFF_PITCH)),
                                       UART_MINIPC_PITCH_MIN, UART_MINIPC_PITCH_MAX);
    data_miniPC_aim.fire      = f[UART_MINIPC_OFF_FIRE];
    data_miniPC_aim.flags     = f[UART_MINIPC_OFF_FLAGS];
    data_miniPC_aim.rx_ms     = HAL_GetTick();
    data_miniPC_aim.valid     = 1;
    data_miniPC_aim.frame_seq++;
    return 1;
}

/** @brief 只在本轮实际收到的 [0, miniPC_rx_len[n]) 内滑窗找 AA 55，避免重扫残留旧帧 */
static void miniPC_ParseBuf(int n)
{
    int len = (int)miniPC_rx_len[n];

    for (int i = 0; i + UART_MINIPC_FRAME_LEN <= len; i++)
    {
        if (usart1_buf[n][i] != UART_MINIPC_HEAD0 || usart1_buf[n][i + 1] != UART_MINIPC_HEAD1)
            continue;
        if (usart1_buf[n][i + 2] == UART_MINIPC_CMD_TARGET &&
            miniPC_ParseTarget(&usart1_buf[n][i]))
        {
            i += UART_MINIPC_FRAME_LEN - 1;   /* 已消费整帧，从下一帧开始找 */
        }
    }
}

uint8_t miniPC_target_online(uint32_t now_ms)
{
    return data_miniPC_aim.valid &&
           (uint32_t)(now_ms - data_miniPC_aim.rx_ms) <= UART_MINIPC_WATCHDOG_MS;
}

void miniPC_set_state(float yaw_rad, float pitch_rad, uint8_t status, uint8_t fault)
{
    data_miniPC_state.yaw    = yaw_rad;
    data_miniPC_state.pitch  = pitch_rad;
    data_miniPC_state.status = status;
    data_miniPC_state.fault  = fault;
}

void uart_miniPC_send_state(void)
{
    static uint8_t frame[UART_MINIPC_FRAME_LEN];   /* DMA 异步发送，缓冲必须 static */

    if (huart1.gState != HAL_UART_STATE_READY)
        return;

    memset(frame, 0, sizeof(frame));
    frame[0] = UART_MINIPC_HEAD0;
    frame[1] = UART_MINIPC_HEAD1;
    frame[2] = UART_MINIPC_CMD_STATE;
    frame[3] = miniPC_tx_seq++;
    frame[4] = UART_MINIPC_PAYLOAD_LEN;

    put_u16(frame + UART_MINIPC_OFF_YAW,
            (uint16_t)(int16_t)UART_MINIPC_ANG_RAW(data_miniPC_state.yaw));
    put_u16(frame + UART_MINIPC_OFF_PITCH,
            (uint16_t)(int16_t)UART_MINIPC_ANG_RAW(data_miniPC_state.pitch));
    frame[UART_MINIPC_OFF_STATUS] = data_miniPC_state.status;
    frame[UART_MINIPC_OFF_FAULT]  = data_miniPC_state.fault;
    put_u16(frame + UART_MINIPC_OFF_MS, (uint16_t)(miniPC_tx_ms & 0xFFFF));

    frame[UART_MINIPC_TAIL_OFF] = UART_MINIPC_TAIL;
    (void)HAL_UART_Transmit_DMA(&huart1, frame, UART_MINIPC_FRAME_LEN);
}

/** @brief 任务周期调用：消费就绪缓冲 + 按 5ms 周期回发状态帧（200Hz） */
void miniPC_PollTask(void)
{
    for (int n = 0; n < 2; n++)
    {
        if (miniPC_rx_ready[n])
        {
            miniPC_rx_ready[n] = 0;
            miniPC_ParseBuf(n);
        }
    }

    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - miniPC_tx_ms) >= (UART_MINIPC_STATE_PERIOD_MS - 1u))  /* 容忍 1ms 节拍抖动 */
    {
        miniPC_tx_ms = now;
        uart_miniPC_send_state();
    }
}

/** @brief 空闲中断：算本次有效长度 -> 切到另一块 DMA 缓冲 -> 置就绪标志（不做解析） */
void USART1_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart1);

    if (USART1->SR & UART_FLAG_IDLE)
    {
        __HAL_UART_CLEAR_PEFLAG(&huart1);

        uint16_t len = (uint16_t)(UART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(huart1.hdmarx));
        uint8_t  buf = (huart1.hdmarx->Instance->CR & DMA_SxCR_CT) ? 1 : 0;

        __HAL_DMA_DISABLE(huart1.hdmarx);
        __HAL_DMA_SET_COUNTER(huart1.hdmarx, UART_RX_BUF_LENGHT);
        if (buf == 0)
            huart1.hdmarx->Instance->CR |= DMA_SxCR_CT;    /* 切到缓冲 1，刚收满的是缓冲 0 */
        else
            huart1.hdmarx->Instance->CR &= ~DMA_SxCR_CT;   /* 切到缓冲 0，刚收满的是缓冲 1 */
        __HAL_DMA_ENABLE(huart1.hdmarx);

        miniPC_rx_len[buf]   = len;
        miniPC_rx_ready[buf] = 1;
    }
}
