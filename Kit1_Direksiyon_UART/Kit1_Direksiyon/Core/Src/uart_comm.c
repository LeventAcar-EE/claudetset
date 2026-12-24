/**
 * @file    uart_comm.c
 * @brief   Kit1 <-> Kit2 UART link (USART3), interrupt driven in both directions.
 */
#include "uart_comm.h"

static UART_HandleTypeDef *s_huart = NULL;

/* TX: must stay valid until the interrupt-driven transfer finishes */
static uint8_t           s_tx_frame[SBW_UART_MAX_FRAME_LEN];
static uint32_t          s_tx_count = 0U;
static uint32_t          s_tx_fail  = 0U;

/* RX: written in the USART3 interrupt */
static uint8_t           s_rx_byte;
static SbwUartParser_t   s_parser;
static SbwSafetyMsg_t    s_safety;
static SbwDriveFbMsg_t   s_drive_fb;
static volatile uint8_t  s_has_safety   = 0U;
static volatile uint8_t  s_has_drive_fb = 0U;
static volatile uint32_t s_rx_count     = 0U;

HAL_StatusTypeDef UartComm_Init(UART_HandleTypeDef *huart)
{
    s_huart = huart;
    SbwUart_ParserInit(&s_parser);
    return HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1U);
}

HAL_StatusTypeDef UartComm_SendSteerCmd(const SbwSteerCmdMsg_t *msg)
{
    uint8_t payload[SBW_STD_PAYLOAD_LEN];
    uint8_t len;

    if (s_huart->gState != HAL_UART_STATE_READY)
    {
        s_tx_fail++;                  /* previous frame still going out: do not touch its buffer */
        return HAL_BUSY;
    }

    SbwProto_PackSteerCmd(msg, payload);
    len = SbwUart_PackFrame(UART_MSG_STEER_CMD, payload, SBW_STD_PAYLOAD_LEN, s_tx_frame);

    if (HAL_UART_Transmit_IT(s_huart, s_tx_frame, len) != HAL_OK)
    {
        s_tx_fail++;
        return HAL_ERROR;
    }
    s_tx_count++;
    return HAL_OK;
}

uint8_t UartComm_GetSafety(SbwSafetyMsg_t *out)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out = s_safety;
    __set_PRIMASK(primask);
    return s_has_safety;
}

uint8_t UartComm_GetDriveFb(SbwDriveFbMsg_t *out)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out = s_drive_fb;
    __set_PRIMASK(primask);
    return s_has_drive_fb;
}

uint32_t UartComm_TxCount(void)     { return s_tx_count; }
uint32_t UartComm_TxFailCount(void) { return s_tx_fail; }
uint32_t UartComm_RxCount(void)     { return s_rx_count; }

/* ---------------- HAL callbacks (override the __weak ones) ---------------- */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint8_t id  = 0U;
    uint8_t len = 0U;
    uint8_t payload[SBW_UART_MAX_PAYLOAD];

    if (huart != s_huart)
    {
        return;
    }

    if (SbwUart_FeedByte(&s_parser, s_rx_byte, &id, payload, &len))
    {
        if ((id == UART_MSG_SAFETY) && SbwProto_UnpackSafety(payload, len, &s_safety))
        {
            s_has_safety = 1U;
            s_rx_count++;
        }
        else if ((id == UART_MSG_DRIVE_FB) && SbwProto_UnpackDriveFb(payload, len, &s_drive_fb))
        {
            s_has_drive_fb = 1U;
            s_rx_count++;
        }
    }

    (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1U);
}

/* HAL stops reception on an error; clear flags, resynchronise and restart it. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != s_huart)
    {
        return;
    }
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
    SbwUart_ParserInit(&s_parser);
    (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1U);
}
