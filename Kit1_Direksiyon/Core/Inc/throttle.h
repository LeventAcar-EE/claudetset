/**
 * @file    throttle.h
 * @brief   Gas pedal (slide potentiometer) via ADC1 + DMA, triggered by TIM6 at 1 kHz.
 */
#ifndef THROTTLE_H
#define THROTTLE_H

#include "main.h"
#include <stdint.h>

typedef struct
{
    uint16_t raw;        /* averaged ADC value (after THR_INVERT) - use for calibration */
    uint16_t permille;   /* 0..1000 = 0.0..100.0 %                                       */
    uint8_t  fault;      /* [REVIEW] YENI: 1 = raw pencere disinda (kablo kopuk), permille = 0 */
} ThrottleData_t;

HAL_StatusTypeDef Throttle_Init(ADC_HandleTypeDef *hadc, TIM_HandleTypeDef *htim_trigger);
void              Throttle_Read(ThrottleData_t *out);

#endif /* THROTTLE_H */
