/**
* @file    uart_comm.h
 * @brief   Kit 4 (STM32F446RE) cift UART surucusu:
 *          - UART5  (PC12/PD2) : Kit 2 -> Kit 4 telemetri
 *          - USART3 (PC10/PC11): Kit 4 <-> ESP32-WROOM-32D (10 Hz TX, 0x40 AI RX)
 */
#ifndef UART_COMM_H
#define UART_COMM_H

#include "main.h"
#include "uart_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 1 yapilirsa ESP32'den gelen 0x40 paketi UART5 uzerinden Kit 2'ye de iletilir */
#define SBW_FWD_AI_TO_KIT2      0U

/* ESP32 -> Kit 4 ai_warning bit maskesi (uart_link.h ile ayni) */
#define AI_WARN_BIT_DRIVER      (1U << 0)
#define AI_WARN_BIT_PAUSED      (1U << 1)
#define AI_WARN_BIT_VALID       (1U << 2)

typedef struct
{
	SbwSafetyMsg_t      safety;
	SbwSteerCmdMsg_t    steer_cmd;
	SbwDriveFbMsg_t     drive_fb;
	SbwTelemetryMsg_t   telemetry;
	SbwAiFeedbackMsg_t  ai_fb;

	uint32_t last_rx_safety_ms;
	uint32_t last_rx_steer_ms;
	uint32_t last_rx_drive_ms;
	uint32_t last_rx_tlm_ms;
	uint32_t last_rx_ai_ms;

	uint8_t  has_safety;
	uint8_t  has_steer_cmd;
	uint8_t  has_drive_fb;
	uint8_t  has_telemetry;
	uint8_t  has_ai_fb;
} SbwVehicleState_t;

typedef struct
{
	uint32_t rx_irq_count;
	uint32_t rx_frame_count;
	uint32_t rx_overflow;
	uint32_t uart_err_count;

	uint32_t esp_rx_frame_count;
	uint32_t esp_tx_drop_count;
	uint32_t esp_err_count;
} UartErrorState_t;

HAL_StatusTypeDef UartComm_Init(UART_HandleTypeDef *huart_kit2, UART_HandleTypeDef *huart_esp);
HAL_StatusTypeDef UartComm_SendFrameToKit2(uint8_t msg_id, const uint8_t *payload, uint8_t len);
void              UartComm_ProcessRx(SbwVehicleState_t *state);
void              UartComm_SendTelemetryToEsp(const SbwVehicleState_t *state);
void              UartComm_GetErrorState(UartErrorState_t *out_err);

#ifdef __cplusplus
}
#endif

#endif /* UART_COMM_H */