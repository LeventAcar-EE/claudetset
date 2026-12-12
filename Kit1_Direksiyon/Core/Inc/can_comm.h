/**
 * @file    can_comm.h
 * @brief   Thin CAN driver: init + filter, non-blocking send, interrupt RX queue.
 *          Reusable as-is on any F3 kit that has CAN.
 */
#ifndef CAN_COMM_H
#define CAN_COMM_H

#include "main.h"
#include <stdint.h>

typedef struct
{
    uint32_t id;
    uint8_t  dlc;
    uint8_t  data[8];
} CanFrame_t;

HAL_StatusTypeDef CanComm_Init(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef CanComm_Send(uint32_t std_id, const uint8_t *data, uint8_t dlc);
uint8_t           CanComm_Receive(CanFrame_t *frame);   /* 1 = frame returned, 0 = queue empty */

uint32_t          CanComm_TxFailCount(void);
uint32_t          CanComm_RxOverflowCount(void);
uint8_t           CanComm_IsBusOff(void);

#endif /* CAN_COMM_H */
