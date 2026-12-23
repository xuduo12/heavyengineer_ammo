/**
  * @file    UART_miniPC.c
  * @brief   自瞄上位机通信（USART1 接收）
  *
  * 协议见 UART_miniPC.h。接收走 USART1 的 DMA 双缓冲 + 空闲中断：
  *   USART1_IRQHandler 只搬运缓冲区、置标志；
  *   真正的扫帧解析放在任务里的 miniPC_PollTask() 做，
  *   这样即使上位机一帧都不发，也不会有任何阻塞。
  */
#include "UART_miniPC.h"
#include <string.h>

data_miniPC_aim_t data_miniPC_aim = {0};

uint8_t usart1_buf[2][UART_RX_BUF_LENGHT];
uint8_t usart1_send_buf[2][UART_TX_BUF_LENGHT];

/* 接收缓冲区就绪标志（中断置位，任务清除） */
static volatile uint8_t miniPC_rx_ready[2] = {0, 0};
/* 每块缓冲区本次实际收到的字节数（中断里从 DMA 计数器算出）。
 * 只扫有效部分，避免把上一轮残留的旧帧重复解析（会让累加器暴涨）。 */
static volatile uint16_t miniPC_rx_len[2] = {0, 0};
static uint32_t miniPC_last_poll_ms = 0;

extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;

/** @brief 读 16 位小端（角度是 int16，1 LSB = 1e-4 rad）。 */
static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

/**
  * @brief 初始化自瞄串口（USART1 接收）
  * @note  在 Data_Task 开头调用一次即可。
  */
void miniPC_Init(void)
{
    uart_miniPC_Init(usart1_buf[0], usart1_buf[1], UART_RX_BUF_LENGHT);
}

void uart_miniPC_Init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)
{
    /* 使能 DMA 收/发请求 + 空闲中断 */
    SET_BIT(huart1.Instance->CR3, USART_CR3_DMAR);
    SET_BIT(huart1.Instance->CR3, USART_CR3_DMAT);
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);

    __HAL_DMA_DISABLE(&hdma_usart1_rx);
    while (hdma_usart1_rx.Instance->CR & DMA_SxCR_EN)
        __HAL_DMA_DISABLE(&hdma_usart1_rx);

    __HAL_DMA_CLEAR_FLAG(&hdma_usart1_rx, DMA_LISR_TCIF1);

    hdma_usart1_rx.Instance->PAR = (uint32_t)&(USART1->DR);
    hdma_usart1_rx.Instance->M0AR = (uint32_t)(rx1_buf);
    hdma_usart1_rx.Instance->M1AR = (uint32_t)(rx2_buf);
    __HAL_DMA_SET_COUNTER(&hdma_usart1_rx, dma_buf_num);
    SET_BIT(hdma_usart1_rx.Instance->CR, DMA_SxCR_DBM); /* 双缓冲 */
    __HAL_DMA_ENABLE(&hdma_usart1_rx);

    __HAL_DMA_DISABLE(&hdma_usart1_tx);
    while (hdma_usart1_tx.Instance->CR & DMA_SxCR_EN)
        __HAL_DMA_DISABLE(&hdma_usart1_tx);
    hdma_usart1_tx.Instance->PAR = (uint32_t)&(USART1->DR);
}

/**
  * @brief 解析一帧自瞄目标（CMD=0x01，14 字节，帧头帧尾定界）
  * @param f 指向帧头（0xAA）的指针
  * @retval 1=解析成功  0=帧不合法
  * @note  yaw/pitch 单位**弧度**，格式 int16 小端，1 LSB = 1e-4 rad。
  *        数据段 8 字节：
  *           offset 5..6 : yaw   (int16)
  *           offset 7..8 : pitch (int16)
  *           offset 9..12: 其它（fire/flags/保留）
  *        只做限位（yaw ±90°、pitch -30..45°）。
  */
static uint8_t miniPC_parse_target(const uint8_t *f)
{
    float yaw, pitch;

    if (f[UART_MINIPC_TAIL_OFF] != UART_MINIPC_TAIL)
        return 0;
    if (f[4] != UART_MINIPC_PAYLOAD_LEN)
        return 0;


    yaw   = UART_MINIPC_ANG_RAD((int16_t)get_u16(&f[5]));
    pitch = UART_MINIPC_ANG_RAD((int16_t)get_u16(&f[7]));

    /* 限位（弧度）：yaw ±90°，pitch -30..45° */
    if (yaw > UART_MINIPC_YAW_LIMIT)
        yaw = UART_MINIPC_YAW_LIMIT;
    if (yaw < -UART_MINIPC_YAW_LIMIT)
        yaw = -UART_MINIPC_YAW_LIMIT;
    if (pitch > UART_MINIPC_PITCH_MAX)
        pitch = UART_MINIPC_PITCH_MAX;
    if (pitch < UART_MINIPC_PITCH_MIN)
        pitch = UART_MINIPC_PITCH_MIN;

    data_miniPC_aim.yaw_abs = yaw;
    data_miniPC_aim.pitch_abs = pitch;
    data_miniPC_aim.fire = f[9];
    data_miniPC_aim.flags = f[10];
    data_miniPC_aim.rx_ms = HAL_GetTick();
    data_miniPC_aim.valid = 1;
    data_miniPC_aim.frame_seq++;   /* 控制层据此识别"新帧" */

    return 1;
}

/**
  * @brief 在接收缓冲里扫出完整帧并解析
  * @param n 缓冲区编号（0 或 1）
  * @note  滑窗找 AA 55 帧头，再校验尾部与长度；不合法的继续往后扫。
  */
void uart_miniPC_unpack_data(int n)
{
    /* 只扫本次实际收到的字节，避免重复解析上一轮残留的旧帧 */
    unsigned len = miniPC_rx_len[n];

    for (int i = 0; i + UART_MINIPC_FRAME_LEN <= (int)len; i++)
    {
        if (usart1_buf[n][i] != UART_MINIPC_HEAD0 ||
            usart1_buf[n][i + 1] != UART_MINIPC_HEAD1)
            continue;

        if (usart1_buf[n][i + 2] == UART_MINIPC_CMD_TARGET)
        {
            if (miniPC_parse_target(&usart1_buf[n][i]))
            {
                i += UART_MINIPC_FRAME_LEN - 1; /* 跳到这一帧之后 */
            }
        }
    }
}

uint8_t miniPC_target_online(uint32_t now_ms)
{
    if (!data_miniPC_aim.valid)
        return 0;
    return ((uint32_t)(now_ms - data_miniPC_aim.rx_ms) <= UART_MINIPC_WATCHDOG_MS) ? 1 : 0;
}

/* ==========================================================================
 * 上行状态帧（电控 -> 算法，CMD=0x81）
 *   角度格式与下行一致：int16 小端，1 LSB = 1e-4 rad
 * ========================================================================== */

data_miniPC_state_t data_miniPC_state = {0};

static uint8_t  miniPC_tx_seq       = 0;
static uint32_t miniPC_tx_ms        = 0;

/** @brief 控制层填写状态（编码器弧度真实角 + status/fault） */
void miniPC_set_state(float yaw_rad, float pitch_rad, uint8_t status, uint8_t fault)
{
    data_miniPC_state.yaw   = yaw_rad;
    data_miniPC_state.pitch = pitch_rad;
    data_miniPC_state.status = status;
    data_miniPC_state.fault  = fault;
}

/** @brief 发一帧状态（14 字节）；只有底层空闲时才发，不阻塞 */
void uart_miniPC_send_state(void)
{
    /* DMA 异步发送：缓冲必须是静态的，不能用栈上的数组 */
    static uint8_t frame[UART_MINIPC_FRAME_LEN];

    if (huart1.gState != HAL_UART_STATE_READY)
        return;

    memset(frame, 0, sizeof(frame));

    frame[0] = UART_MINIPC_HEAD0;
    frame[1] = UART_MINIPC_HEAD1;
    frame[2] = UART_MINIPC_CMD_STATE;
    frame[3] = miniPC_tx_seq++;
    frame[4] = UART_MINIPC_PAYLOAD_LEN;

    uint16_t yaw_raw   = (uint16_t)(int16_t)UART_MINIPC_ANG_RAW(data_miniPC_state.yaw);
    uint16_t pitch_raw = (uint16_t)(int16_t)UART_MINIPC_ANG_RAW(data_miniPC_state.pitch);
    frame[5] = (uint8_t)yaw_raw;
    frame[6] = (uint8_t)(yaw_raw >> 8);
    frame[7] = (uint8_t)pitch_raw;
    frame[8] = (uint8_t)(pitch_raw >> 8);
    frame[9] = data_miniPC_state.status;
    frame[10] = data_miniPC_state.fault;
    frame[11] = (uint8_t)(miniPC_tx_ms & 0xFF);
    frame[12] = (uint8_t)((miniPC_tx_ms >> 8) & 0xFF);
    frame[13] = UART_MINIPC_TAIL;

    (void)HAL_UART_Transmit_DMA(&huart1, frame, UART_MINIPC_FRAME_LEN);
}

/**
  * @brief 任务里周期调用：处理收到的缓冲
  * @note  放在 Data_Task 的循环里（和 referee_unpack_fifo_data 一起）。
  */
void miniPC_PollTask(void)
{
    if (miniPC_rx_ready[0])
    {
        miniPC_rx_ready[0] = 0;
        uart_miniPC_unpack_data(0);
    }
    if (miniPC_rx_ready[1])
    {
        miniPC_rx_ready[1] = 0;
        uart_miniPC_unpack_data(1);
    }
    miniPC_last_poll_ms = HAL_GetTick();

    /* 状态帧按周期回发（100Hz，只有 UART 空闲时才发） */
    if ((uint32_t)(miniPC_last_poll_ms - miniPC_tx_ms) >= UART_MINIPC_STATE_PERIOD_MS)
    {
        miniPC_tx_ms = miniPC_last_poll_ms;
        uart_miniPC_send_state();
    }
}

/**
  * @brief USART1 中断：空闲中断里切换 DMA 缓冲区并置标志
  * @note  只搬运，不解析。解析在 miniPC_PollTask 里做。
  */
void USART1_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart1);

    if (USART1->SR & UART_FLAG_IDLE)
    {
        __HAL_UART_CLEAR_PEFLAG(&huart1);

        /* 本次收到的字节数 = 缓冲大小 - 剩余计数器 */
        uint16_t len = (uint16_t)(UART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(huart1.hdmarx));

        if ((huart1.hdmarx->Instance->CR & DMA_SxCR_CT) == RESET)
        {
            __HAL_DMA_DISABLE(huart1.hdmarx);
            __HAL_DMA_SET_COUNTER(huart1.hdmarx, UART_RX_BUF_LENGHT);
            huart1.hdmarx->Instance->CR |= DMA_SxCR_CT;
            __HAL_DMA_ENABLE(huart1.hdmarx);
            miniPC_rx_len[0] = len;
            miniPC_rx_ready[0] = 1;
        }
        else
        {
            __HAL_DMA_DISABLE(huart1.hdmarx);
            __HAL_DMA_SET_COUNTER(huart1.hdmarx, UART_RX_BUF_LENGHT);
            huart1.hdmarx->Instance->CR &= ~(DMA_SxCR_CT);
            __HAL_DMA_ENABLE(huart1.hdmarx);
            miniPC_rx_len[1] = len;
            miniPC_rx_ready[1] = 1;
        }
    }
}
