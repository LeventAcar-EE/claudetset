/**
* @file    uart_comm.h
 * @brief   Kit 4 (STM32F446RE) UART5 haberlesme surucusu.
 */
#ifndef UART_COMM_H
#define UART_COMM_H

#include "main.h"
#include "uart_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
	SbwSafetyMsg_t      safety;
	SbwSteerCmdMsg_t    steer_cmd;
	SbwDriveFbMsg_t     drive_fb;
	SbwTelemetryMsg_t   telemetry;

	uint32_t last_rx_safety_ms;
	uint32_t last_rx_steer_ms;
	uint32_t last_rx_drive_ms;
	uint32_t last_rx_tlm_ms;

	uint8_t  has_safety;
	uint8_t  has_drive_fb;
	uint8_t  has_telemetry;
} SbwVehicleState_t;

typedef struct
{
	uint32_t rx_irq_count;
	uint32_t rx_frame_count;
	uint32_t rx_overflow;
	uint32_t uart_err_count;
} UartErrorState_t;

HAL_StatusTypeDef UartComm_Init(UART_HandleTypeDef *huart);
HAL_StatusTypeDef UartComm_SendFrame(uint8_t msg_id, const uint8_t *payload, uint8_t len);
void              UartComm_ProcessRx(SbwVehicleState_t *state);
void              UartComm_GetErrorState(UartErrorState_t *out_err);

#ifdef __cplusplus
}
#endif

#endif /* UART_COMM_H */