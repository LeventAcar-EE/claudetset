/**
 * @file    uart_comm.h
 * @brief   Kit 1 (STM32F303RE) USART3 (PB10 TX / PB11 RX) non-blocking UART surucusu.
 *          Ortak uart_protocol.h cerceve formatini (115200 bps, 8N1) kullanir.
 */
#ifndef UART_COMM_H
#define UART_COMM_H

#include "main.h"
#include "../../../Ortak/uart_protocol.h"
#include <stdint.h>

typedef struct
{
    uint8_t id;
    uint8_t len;
    uint8_t data[SBW_UART_MAX_PAYLOAD];
} UartRxFrame_t;

HAL_StatusTypeDef UartComm_Init(UART_HandleTypeDef *huart);
HAL_StatusTypeDef UartComm_SendFrame(uint8_t msg_id, const uint8_t *payload, uint8_t len);
uint8_t           UartComm_Receive(UartRxFrame_t *out_frame);

uint32_t          UartComm_TxFailCount(void);
uint32_t          UartComm_RxOverflowCount(void);
uint32_t          UartComm_ErrorCount(void);

#endif /* UART_COMM_H */
