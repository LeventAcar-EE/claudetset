/**
 * @file    can_comm.h
 * @brief   Kit 4 (STM32F446RE) bxCAN surucusu: 16-bit ID-List filtre,
 *          RX0 kesme tabanli ring buffer ve CAN hata durumu izleme.
 */
#ifndef KIT4_CAN_COMM_H
#define KIT4_CAN_COMM_H

#include "main.h"
#include "can_protocol.h"
#include <stdint.h>

typedef struct
{
    uint32_t id;
    uint8_t  dlc;
    uint8_t  data[8];
} CanRxFrame_t;

typedef struct
{
    SbwSafetyMsg_t    safety;
    SbwSteerCmdMsg_t  steer_cmd;
    SbwDriveFbMsg_t   drive_fb;
    SbwTelemetryMsg_t telemetry;
    uint32_t          last_rx_safety_ms;
    uint32_t          last_rx_steer_ms;
    uint32_t          last_rx_drive_ms;
    uint32_t          last_rx_tlm_ms;
    uint8_t           has_safety;
    uint8_t           has_drive_fb;
    uint8_t           has_telemetry;
} SbwVehicleState_t;

typedef struct
{
    uint8_t  bus_off;
    uint8_t  error_passive;
    uint8_t  error_warning;
    uint8_t  tec;
    uint8_t  rec;
    uint32_t rx_overflow;
    uint32_t rx_irq_count;
} CanErrorState_t;

HAL_StatusTypeDef CanComm_Init(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef CanComm_Send(uint32_t std_id, const uint8_t *data, uint8_t dlc);
uint8_t           CanComm_PopFrame(CanRxFrame_t *out_frame);
void              CanComm_ProcessRx(SbwVehicleState_t *state);
void              CanComm_GetErrorState(CanErrorState_t *out_err);

#endif /* KIT4_CAN_COMM_H */
