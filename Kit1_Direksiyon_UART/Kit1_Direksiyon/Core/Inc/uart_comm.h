/**
 * @file    uart_comm.h
 * @brief   Kit1 <-> Kit2 UART link on USART3 (PC10 TX / PC11 RX, 115200 8N1).
 *          Frame format and messages: Ortak/uart_protocol.h
 */
#ifndef UART_COMM_H
#define UART_COMM_H

#include "main.h"
#include <stdint.h>
#include "../../../../Ortak/uart_protocol.h"

HAL_StatusTypeDef UartComm_Init(UART_HandleTypeDef *huart);

/* Sends steering + throttle (UART_MSG_STEER_CMD, 0x20). Never blocks. */
HAL_StatusTypeDef UartComm_SendSteerCmd(const SbwSteerCmdMsg_t *msg);

/* Latest messages received from Kit2. Return 1 if one has ever arrived, else 0. */
uint8_t           UartComm_GetSafety(SbwSafetyMsg_t *out);
uint8_t           UartComm_GetDriveFb(SbwDriveFbMsg_t *out);

uint32_t          UartComm_TxCount(void);       /* frames handed to the UART     */
uint32_t          UartComm_TxFailCount(void);   /* frames skipped (UART busy)    */
uint32_t          UartComm_RxCount(void);       /* valid frames from Kit2        */

#endif /* UART_COMM_H */
