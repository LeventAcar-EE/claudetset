/**
 * @file    uart_comm.c
 * @brief   Kit 1 (STM32F303RE) USART3 non-blocking haberlesme surucusu.
 *          RX byte-byte kesme ile SbwUartParser_t uzerinden ayristirilir ve
 *          halka tampona yazilir; ana dongu UartComm_Receive() ile ceker.
 */
#include "uart_comm.h"

#define UART_RX_QUEUE_LEN   16U
#define UART_RX_QUEUE_MASK  (UART_RX_QUEUE_LEN - 1U)

static UART_HandleTypeDef *s_huart = NULL;
static uint8_t             s_rx_byte = 0U;
static SbwUartParser_t     s_parser;
static uint8_t             s_tx_buf[SBW_UART_MAX_FRAME_LEN];

static volatile UartRxFrame_t s_rxq[UART_RX_QUEUE_LEN];
static volatile uint8_t       s_head = 0U;
static volatile uint8_t       s_tail = 0U;

static uint32_t               s_tx_fail     = 0U;
static volatile uint32_t      s_rx_overflow = 0U;
static volatile uint32_t      s_uart_err    = 0U;

HAL_StatusTypeDef UartComm_Init(UART_HandleTypeDef *huart)
{
    if (huart == NULL)
    {
        return HAL_ERROR;
    }

    s_huart = huart;
    s_head  = 0U;
    s_tail  = 0U;
    SbwUart_ParserInit(&s_parser);

    return HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1U);
}

HAL_StatusTypeDef UartComm_SendFrame(uint8_t msg_id, const uint8_t *payload, uint8_t len)
{
    if (s_huart == NULL || payload == NULL)
    {
        s_tx_fail++;
        return HAL_ERROR;
    }

    if (s_huart->gState != HAL_UART_STATE_READY)
    {
        s_tx_fail++;
        return HAL_BUSY;
    }

    uint8_t frame_len = SbwUart_PackFrame(msg_id, payload, len, s_tx_buf);
    if (frame_len == 0U)
    {
        s_tx_fail++;
        return HAL_ERROR;
    }

    HAL_StatusTypeDef st = HAL_UART_Transmit_IT(s_huart, s_tx_buf, frame_len);
    if (st != HAL_OK)
    {
        s_tx_fail++;
    }
    return st;
}

uint8_t UartComm_Receive(UartRxFrame_t *out_frame)
{
    if (s_tail == s_head || out_frame == NULL)
    {
        return 0U;
    }

    out_frame->id  = s_rxq[s_tail].id;
    out_frame->len = s_rxq[s_tail].len;
    for (uint8_t i = 0U; i < out_frame->len; i++)
    {
        out_frame->data[i] = s_rxq[s_tail].data[i];
    }

    s_tail = (uint8_t)((s_tail + 1U) & UART_RX_QUEUE_MASK);
    return 1U;
}

uint32_t UartComm_TxFailCount(void)     { return s_tx_fail; }
uint32_t UartComm_RxOverflowCount(void) { return s_rx_overflow; }
uint32_t UartComm_ErrorCount(void)      { return s_uart_err; }

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint8_t msg_id  = 0U;
    uint8_t msg_len = 0U;
    uint8_t payload[SBW_UART_MAX_PAYLOAD];

    if (huart != s_huart)
    {
        return;
    }

    if (SbwUart_FeedByte(&s_parser, s_rx_byte, &msg_id, payload, &msg_len))
    {
        uint8_t next = (uint8_t)((s_head + 1U) & UART_RX_QUEUE_MASK);
        if (next == s_tail)
        {
            s_rx_overflow++;
        }
        else
        {
            s_rxq[s_head].id  = msg_id;
            s_rxq[s_head].len = msg_len;
            for (uint8_t i = 0U; i < msg_len; i++)
            {
                s_rxq[s_head].data[i] = payload[i];
            }
            s_head = next;
        }
    }

    HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1U);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != s_huart)
    {
        return;
    }

    s_uart_err++;
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
    SbwUart_ParserInit(&s_parser);
    HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1U);
}
