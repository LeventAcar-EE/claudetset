/**
 * @file    steering.c
 * @brief   Steering wheel angle from HW-040 encoder.
 *
 * The timer counts quadrature edges in hardware (no CPU load, no missed
 * steps). The 16-bit counter is read as int16_t, so turning left past 0
 * simply gives negative values (65535 -> -1).
 */
#include "steering.h"
#include "app_config.h"

static TIM_HandleTypeDef *s_htim = NULL;

HAL_StatusTypeDef Steering_Init(TIM_HandleTypeDef *htim)
{
    s_htim = htim;
    __HAL_TIM_SET_COUNTER(s_htim, 0U);   /* no centering spring: power-up position = 0 deg */
    return HAL_TIM_Encoder_Start(s_htim, TIM_CHANNEL_ALL);
}

void Steering_Zero(void)
{
    __HAL_TIM_SET_COUNTER(s_htim, 0U);
}

void Steering_Read(SteeringData_t *out)
{
    int32_t counts = (int16_t)__HAL_TIM_GET_COUNTER(s_htim);

#if STEER_INVERT
    counts = -counts;
#endif

    /* wheel angle = counts / (counts per encoder rev) * (enc teeth / wheel teeth) * 360 deg */
    int64_t angle = ((int64_t)counts * 3600 * ENC_GEAR_TEETH)
                  / ((int64_t)ENC_COUNTS_PER_REV * WHEEL_GEAR_TEETH);

    out->at_limit = 0U;
    if (angle > STEER_LIMIT_DEG_X10)
    {
        angle = STEER_LIMIT_DEG_X10;
        out->at_limit = 1U;
    }
    else if (angle < -STEER_LIMIT_DEG_X10)
    {
        angle = -STEER_LIMIT_DEG_X10;
        out->at_limit = 1U;
    }

    out->raw_counts = counts;
    out->angle_x10  = (int16_t)angle;
}
