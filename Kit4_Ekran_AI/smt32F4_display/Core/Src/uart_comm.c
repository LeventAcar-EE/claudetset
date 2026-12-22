/**
 * @file    uart_comm.c
 * @brief   Kit 4 (STM32F446RE) UART5 non-blocking haberlesme surucusu.
 */
#include "uart_comm.h"

#define UART_RX_QUEUE_LEN   16U
#define UART_RX_QUEUE_MASK  (UART_RX_QUEUE_LEN - 1U)

typedef struct
{
    uint8_t id;
    uint8_t len;
    uint8_t data[SBW_UART_MAX_PAYLOAD];
} UartRxFrame_t;

static UART_HandleTypeDef *s_huart = NULL;
static uint8_t             s_rx_byte = 0U;
static SbwUartParser_t     s_parser;

static volatile UartRxFrame_t s_rxq[UART_RX_QUEUE_LEN];
static volatile uint8_t       s_head = 0U;
static volatile uint8_t       s_tail = 0U;

static volatile uint32_t s_rx_irq_count   = 0U;
static volatile uint32_t s_rx_frame_count = 0U;
static volatile uint32_t s_rx_overflow    = 0U;
static volatile uint32_t s_uart_err_count = 0U;

HAL_StatusTypeDef UartComm_Init(UART_HandleTypeDef *huart)
{
    if (huart == NULL) {
        return HAL_ERROR;
    }

    s_huart = huart;
    SbwUart_ParserInit(&s_parser);

    return HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1U);
}

HAL_StatusTypeDef UartComm_SendFrame(uint8_t msg_id, const uint8_t *payload, uint8_t len)
{
    static uint8_t tx_buf[SBW_UART_MAX_FRAME_LEN];
    uint8_t frame_len;

    if (s_huart == NULL || payload == NULL) {
        return HAL_ERROR;
    }

    frame_len = SbwUart_PackFrame(msg_id, payload, len, tx_buf);
    if (frame_len == 0U) {
        return HAL_ERROR;
    }

    return HAL_UART_Transmit_IT(s_huart, tx_buf, frame_len);
}

static uint8_t UartComm_PopFrame(UartRxFrame_t *out_frame)
{
    if (s_tail == s_head || out_frame == NULL) {
        return 0U;
    }

    out_frame->id  = s_rxq[s_tail].id;
    out_frame->len = s_rxq[s_tail].len;
    for (uint8_t i = 0U; i < out_frame->len; i++) {
        out_frame->data[i] = s_rxq[s_tail].data[i];
    }

    s_tail = (uint8_t)((s_tail + 1U) & UART_RX_QUEUE_MASK);
    return 1U;
}

void UartComm_ProcessRx(SbwVehicleState_t *state)
{
    UartRxFrame_t frame;
    uint32_t now = HAL_GetTick();

    if (state == NULL) {
        return;
    }

    while (UartComm_PopFrame(&frame)) {
        switch (frame.id) {
            case UART_MSG_SAFETY:
                if (SbwProto_UnpackSafety(frame.data, frame.len, &state->safety)) {
                    state->last_rx_safety_ms = now;
                    state->has_safety        = 1U;
                }
                break;

            case UART_MSG_STEER_CMD:
                if (SbwProto_UnpackSteerCmd(frame.data, frame.len, &state->steer_cmd)) {
                    state->last_rx_steer_ms = now;
                }
                break;

            case UART_MSG_DRIVE_FB:
                if (SbwProto_UnpackDriveFb(frame.data, frame.len, &state->drive_fb)) {
                    state->last_rx_drive_ms = now;
                    state->has_drive_fb     = 1U;
                }
                break;

            case UART_MSG_TELEMETRY:
                if (SbwProto_UnpackTelemetry(frame.data, frame.len, &state->telemetry)) {
                    state->last_rx_tlm_ms = now;
                    state->has_telemetry  = 1U;
                }
                break;

            default:
                break;
        }
    }
}

void UartComm_GetErrorState(UartErrorState_t *out_err)
{
    if (out_err == NULL) {
        return;
    }

    out_err->rx_irq_count   = s_rx_irq_count;
    out_err->rx_frame_count = s_rx_frame_count;
    out_err->rx_overflow    = s_rx_overflow;
    out_err->uart_err_count = s_uart_err_count;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint8_t msg_id  = 0U;
    uint8_t msg_len = 0U;
    uint8_t payload[SBW_UART_MAX_PAYLOAD];

    if (huart != s_huart) {
        return;
    }

    s_rx_irq_count++;

    if (SbwUart_FeedByte(&s_parser, s_rx_byte, &msg_id, payload, &msg_len)) {
        uint8_t next = (uint8_t)((s_head + 1U) & UART_RX_QUEUE_MASK);
        if (next == s_tail) {
            s_rx_overflow++;
        } else {
            s_rxq[s_head].id  = msg_id;
            s_rxq[s_head].len = msg_len;
            for (uint8_t i = 0U; i < msg_len; i++) {
                s_rxq[s_head].data[i] = payload[i];
            }
            s_head = next;
            s_rx_frame_count++;
        }
    }

    HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1U);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != s_huart) {
        return;
    }

    s_uart_err_count++;
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
    SbwUart_ParserInit(&s_parser);
    HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1U);
}