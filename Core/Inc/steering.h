/**
 * @file    steering.h
 * @brief   Steering wheel angle from HW-040 quadrature encoder (TIM encoder mode).
 */
#ifndef STEERING_H
#define STEERING_H

#include "main.h"
#include <stdint.h>

typedef struct
{
    int32_t raw_counts;   /* encoder counts since last zero (after inversion) */
    int16_t angle_x10;    /* steering wheel angle, 0.1 deg, + = right         */
    uint8_t at_limit;     /* 1 = angle clamped to +/-STEER_LIMIT_DEG_X10      */
} SteeringData_t;

HAL_StatusTypeDef Steering_Init(TIM_HandleTypeDef *htim);
void              Steering_Zero(void);                 /* current position = 0 deg */
void              Steering_Read(SteeringData_t *out);

#endif /* STEERING_H */
