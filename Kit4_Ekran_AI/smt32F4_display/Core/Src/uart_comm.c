/**
 * @file    uart_comm.c
 * @brief   Kit 4 (STM32F446RE) UART5 (Kit 2) ve USART3 (ESP32) non-blocking surucusu.
 */
#include "uart_comm.h"

#define KIT2_RX_QUEUE_LEN   16U
#define KIT2_RX_QUEUE_MASK  (KIT2_RX_QUEUE_LEN - 1U)

#define ESP_RX_QUEUE_LEN    4U
#define ESP_RX_QUEUE_MASK   (ESP_RX_QUEUE_LEN - 1U)

#define ESP_TX_QUEUE_LEN    8U
#define ESP_TX_QUEUE_MASK   (ESP_TX_QUEUE_LEN - 1U)

typedef struct
{
    uint8_t id;
    uint8_t len;
    uint8_t data[SBW_UART_MAX_PAYLOAD];
} UartRxFrame_t;

typedef struct
{
    uint8_t data[SBW_UART_MAX_FRAME_LEN];
    uint8_t len;
} UartTxItem_t;

/* UART handle referanslari */
static UART_HandleTypeDef *s_huart_kit2 = NULL;
static UART_HandleTypeDef *s_huart_esp  = NULL;

/* Kit 2 (UART5) RX parser ve kuyrugu */
static uint8_t                s_kit2_rx_byte = 0U;
static SbwUartParser_t        s_kit2_parser;
static volatile UartRxFrame_t s_kit2_rxq[KIT2_RX_QUEUE_LEN];
static volatile uint8_t       s_kit2_head = 0U;
static volatile uint8_t       s_kit2_tail = 0U;

/* ESP32 (USART3) RX parser ve kuyrugu */
static uint8_t                s_esp_rx_byte = 0U;
static SbwUartParser_t        s_esp_parser;
static volatile UartRxFrame_t s_esp_rxq[ESP_RX_QUEUE_LEN];
static volatile uint8_t       s_esp_rx_head = 0U;
static volatile uint8_t       s_esp_rx_tail = 0U;

/* ESP32 (USART3) TX kuyrugu */
static UartTxItem_t           s_esp_txq[ESP_TX_QUEUE_LEN];
static uint8_t                s_esp_tx_active[SBW_UART_MAX_FRAME_LEN];
static volatile uint8_t       s_esp_tx_head = 0U;
static volatile uint8_t       s_esp_tx_tail = 0U;
static volatile uint8_t       s_esp_tx_busy = 0U;

/* Sayaclar */
static volatile uint32_t s_rx_irq_count       = 0U;
static volatile uint32_t s_rx_frame_count     = 0U;
static volatile uint32_t s_rx_overflow        = 0U;
static volatile uint32_t s_uart_err_count     = 0U;

static volatile uint32_t s_esp_rx_frame_count = 0U;
static volatile uint32_t s_esp_tx_drop_count  = 0U;
static volatile uint32_t s_esp_err_count      = 0U;

static void Esp_KickTx(void)
{
    if (s_huart_esp == NULL || s_esp_tx_busy != 0U || s_esp_tx_tail == s_esp_tx_head) {
        return;
    }

    uint8_t len = s_esp_txq[s_esp_tx_tail].len;
    for (uint8_t i = 0U; i < len; i++) {
        s_esp_tx_active[i] = s_esp_txq[s_esp_tx_tail].data[i];
    }
    s_esp_tx_tail = (uint8_t)((s_esp_tx_tail + 1U) & ESP_TX_QUEUE_MASK);
    s_esp_tx_busy = 1U;

    if (HAL_UART_Transmit_IT(s_huart_esp, s_esp_tx_active, len) != HAL_OK) {
        s_esp_tx_busy = 0U;
        s_esp_tx_drop_count++;
    }
}

static uint8_t Esp_QueueFrame(uint8_t msg_id, const uint8_t *payload, uint8_t len)
{
    uint8_t frame[SBW_UART_MAX_FRAME_LEN];
    uint8_t frame_len = SbwUart_PackFrame(msg_id, payload, len, frame);
    if (frame_len == 0U || s_huart_esp == NULL) {
        return 0U;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    uint8_t next = (uint8_t)((s_esp_tx_head + 1U) & ESP_TX_QUEUE_MASK);
    if (next == s_esp_tx_tail) {
        s_esp_tx_drop_count++;
        __set_PRIMASK(primask);
        return 0U;
    }

    for (uint8_t i = 0U; i < frame_len; i++) {
        s_esp_txq[s_esp_tx_head].data[i] = frame[i];
    }
    s_esp_txq[s_esp_tx_head].len = frame_len;
    s_esp_tx_head = next;

    Esp_KickTx();
    __set_PRIMASK(primask);
    return 1U;
}

static uint8_t PopKit2Frame(UartRxFrame_t *out_frame)
{
    if (s_kit2_tail == s_kit2_head || out_frame == NULL) {
        return 0U;
    }

    out_frame->id  = s_kit2_rxq[s_kit2_tail].id;
    out_frame->len = s_kit2_rxq[s_kit2_tail].len;
    for (uint8_t i = 0U; i < out_frame->len; i++) {
        out_frame->data[i] = s_kit2_rxq[s_kit2_tail].data[i];
    }
    s_kit2_tail = (uint8_t)((s_kit2_tail + 1U) & KIT2_RX_QUEUE_MASK);
    return 1U;
}

static uint8_t PopEspFrame(UartRxFrame_t *out_frame)
{
    if (s_esp_rx_tail == s_esp_rx_head || out_frame == NULL) {
        return 0U;
    }

    out_frame->id  = s_esp_rxq[s_esp_rx_tail].id;
    out_frame->len = s_esp_rxq[s_esp_rx_tail].len;
    for (uint8_t i = 0U; i < out_frame->len; i++) {
        out_frame->data[i] = s_esp_rxq[s_esp_rx_tail].data[i];
    }
    s_esp_rx_tail = (uint8_t)((s_esp_rx_tail + 1U) & ESP_RX_QUEUE_MASK);
    return 1U;
}

HAL_StatusTypeDef UartComm_Init(UART_HandleTypeDef *huart_kit2, UART_HandleTypeDef *huart_esp)
{
    if (huart_kit2 == NULL && huart_esp == NULL) {
        return HAL_ERROR;
    }

    s_huart_kit2 = huart_kit2;
    s_huart_esp  = huart_esp;

    s_kit2_head = 0U;
    s_kit2_tail = 0U;
    SbwUart_ParserInit(&s_kit2_parser);

    s_esp_rx_head = 0U;
    s_esp_rx_tail = 0U;
    s_esp_tx_head = 0U;
    s_esp_tx_tail = 0U;
    s_esp_tx_busy = 0U;
    SbwUart_ParserInit(&s_esp_parser);

    if (s_huart_kit2 != NULL) {
        if (HAL_UART_Receive_IT(s_huart_kit2, &s_kit2_rx_byte, 1U) != HAL_OK) {
            return HAL_ERROR;
        }
    }

    if (s_huart_esp != NULL) {
        if (HAL_UART_Receive_IT(s_huart_esp, &s_esp_rx_byte, 1U) != HAL_OK) {
            return HAL_ERROR;
        }
    }

    return HAL_OK;
}

HAL_StatusTypeDef UartComm_SendFrameToKit2(uint8_t msg_id, const uint8_t *payload, uint8_t len)
{
    static uint8_t tx_buf[SBW_UART_MAX_FRAME_LEN];
    uint8_t frame_len;

    if (s_huart_kit2 == NULL || payload == NULL) {
        return HAL_ERROR;
    }

    if (s_huart_kit2->gState != HAL_UART_STATE_READY) {
        return HAL_BUSY;
    }

    frame_len = SbwUart_PackFrame(msg_id, payload, len, tx_buf);
    if (frame_len == 0U) {
        return HAL_ERROR;
    }

    return HAL_UART_Transmit_IT(s_huart_kit2, tx_buf, frame_len);
}

void UartComm_ProcessRx(SbwVehicleState_t *state)
{
    UartRxFrame_t frame;
    uint32_t now = HAL_GetTick();

    if (state == NULL) {
        return;
    }

    /* 1) Kit 2 (UART5) gelen paketler */
    while (PopKit2Frame(&frame)) {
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
                    state->has_steer_cmd    = 1U;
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

    /* 2) ESP32 (USART3) gelen AI geri bildirimi (0x40) */
    while (PopEspFrame(&frame)) {
        if (frame.id == UART_MSG_AI_FEEDBACK) {
            if (SbwProto_UnpackAiFeedback(frame.data, frame.len, &state->ai_fb)) {
                state->last_rx_ai_ms = now;
                state->has_ai_fb     = 1U;
#if SBW_FWD_AI_TO_KIT2
                UartComm_SendFrameToKit2(UART_MSG_AI_FEEDBACK, frame.data, frame.len);
#endif
            }
        }
    }
}

/* Kit 4'teki guncel verileri ESP32'ye (USART3) iletir (main.c icinde 100 ms'de bir cagir) */
void UartComm_SendTelemetryToEsp(const SbwVehicleState_t *state)
{
    uint8_t payload[SBW_STD_PAYLOAD_LEN];

    if (state == NULL || s_huart_esp == NULL) {
        return;
    }

    if (state->has_steer_cmd) {
        SbwProto_PackSteerCmd(&state->steer_cmd, payload);
        Esp_QueueFrame(UART_MSG_STEER_CMD, payload, SBW_STD_PAYLOAD_LEN);
    }

    if (state->has_drive_fb) {
        SbwProto_PackDriveFb(&state->drive_fb, payload);
        Esp_QueueFrame(UART_MSG_DRIVE_FB, payload, SBW_STD_PAYLOAD_LEN);
    }

    if (state->has_telemetry) {
        SbwProto_PackTelemetry(&state->telemetry, payload);
        Esp_QueueFrame(UART_MSG_TELEMETRY, payload, SBW_STD_PAYLOAD_LEN);
    }
}

void UartComm_GetErrorState(UartErrorState_t *out_err)
{
    if (out_err == NULL) {
        return;
    }

    out_err->rx_irq_count       = s_rx_irq_count;
    out_err->rx_frame_count     = s_rx_frame_count;
    out_err->rx_overflow        = s_rx_overflow;
    out_err->uart_err_count     = s_uart_err_count;
    out_err->esp_rx_frame_count = s_esp_rx_frame_count;
    out_err->esp_tx_drop_count  = s_esp_tx_drop_count;
    out_err->esp_err_count      = s_esp_err_count;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == s_huart_esp) {
        s_esp_tx_busy = 0U;
        Esp_KickTx();
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint8_t msg_id  = 0U;
    uint8_t msg_len = 0U;
    uint8_t payload[SBW_UART_MAX_PAYLOAD];

    if (huart == s_huart_kit2) {
        s_rx_irq_count++;

        if (SbwUart_FeedByte(&s_kit2_parser, s_kit2_rx_byte, &msg_id, payload, &msg_len)) {
            uint8_t next = (uint8_t)((s_kit2_head + 1U) & KIT2_RX_QUEUE_MASK);
            if (next == s_kit2_tail) {
                s_rx_overflow++;
            } else {
                s_kit2_rxq[s_kit2_head].id  = msg_id;
                s_kit2_rxq[s_kit2_head].len = msg_len;
                for (uint8_t i = 0U; i < msg_len; i++) {
                    s_kit2_rxq[s_kit2_head].data[i] = payload[i];
                }
                s_kit2_head = next;
                s_rx_frame_count++;
            }
        }

        HAL_UART_Receive_IT(s_huart_kit2, &s_kit2_rx_byte, 1U);
    } else if (huart == s_huart_esp) {
        if (SbwUart_FeedByte(&s_esp_parser, s_esp_rx_byte, &msg_id, payload, &msg_len)) {
            uint8_t next = (uint8_t)((s_esp_rx_head + 1U) & ESP_RX_QUEUE_MASK);
            if (next != s_esp_rx_tail) {
                s_esp_rxq[s_esp_rx_head].id  = msg_id;
                s_esp_rxq[s_esp_rx_head].len = msg_len;
                for (uint8_t i = 0U; i < msg_len; i++) {
                    s_esp_rxq[s_esp_rx_head].data[i] = payload[i];
                }
                s_esp_rx_head = next;
                s_esp_rx_frame_count++;
            }
        }

        HAL_UART_Receive_IT(s_huart_esp, &s_esp_rx_byte, 1U);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);

    if (huart == s_huart_kit2) {
        s_uart_err_count++;
        SbwUart_ParserInit(&s_kit2_parser);
        HAL_UART_Receive_IT(s_huart_kit2, &s_kit2_rx_byte, 1U);
    } else if (huart == s_huart_esp) {
        s_esp_err_count++;
        SbwUart_ParserInit(&s_esp_parser);
        HAL_UART_Receive_IT(s_huart_esp, &s_esp_rx_byte, 1U);
    }
}