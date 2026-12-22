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
    int32_t raw_counts;     /* encoder counts since last zero (after inversion)     */
    int16_t angle_x10;      /* steering wheel angle, 0.1 deg, + = right             */
    uint8_t servo_cmd_deg;  /* mapped servo cmd: 0 (left) .. 90 (center) .. 180 (right) */
    uint8_t at_limit;       /* 1 = angle clamped to +/-STEER_LIMIT_DEG_X10          */
} SteeringData_t;

HAL_StatusTypeDef Steering_Init(TIM_HandleTypeDef *htim);
void              Steering_Zero(void);                 /* current position = 0 deg */
void              Steering_Read(SteeringData_t *out);
uint8_t           Steering_AngleToCmd(int16_t angle_x10);

#endif /* STEERING_H */
