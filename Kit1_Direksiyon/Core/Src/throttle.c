/**
 * @file    throttle.c
 * @brief   Gas pedal reading.
 *
 * TIM6 TRGO (1 kHz) starts one ADC conversion; DMA (circular) writes it into
 * s_adc_buf. The CPU only averages the buffer when it needs a value, so the
 * sampling itself costs no CPU time and has a fixed, jitter-free rate.
 */
#include "throttle.h"
#include "app_config.h"

static volatile uint16_t s_adc_buf[THR_ADC_SAMPLES];

HAL_StatusTypeDef Throttle_Init(ADC_HandleTypeDef *hadc, TIM_HandleTypeDef *htim_trigger)
{
    /* F3 ADC must be calibrated while disabled, i.e. before starting it */
    if (HAL_ADCEx_Calibration_Start(hadc, ADC_SINGLE_ENDED) != HAL_OK)
    {
        return HAL_ERROR;
    }
    if (HAL_ADC_Start_DMA(hadc, (uint32_t *)s_adc_buf, THR_ADC_SAMPLES) != HAL_OK)
    {
        return HAL_ERROR;
    }
    return HAL_TIM_Base_Start(htim_trigger);   /* starts the 1 kHz conversion trigger */
}

void Throttle_Read(ThrottleData_t *out)
{
    uint32_t sum = 0U;
    for (uint32_t i = 0U; i < THR_ADC_SAMPLES; i++)
    {
        sum += s_adc_buf[i];
    }
    uint16_t raw = (uint16_t)(sum / THR_ADC_SAMPLES);

#if THR_INVERT
    raw = (uint16_t)(THR_ADC_FULL_SCALE - raw);
#endif

    /* Map [THR_RAW_MIN .. THR_RAW_MAX] -> [0 .. 1000]; below MIN acts as dead zone */
    int32_t span = (int32_t)THR_RAW_MAX - (int32_t)THR_RAW_MIN;
    int32_t pos  = (int32_t)raw - (int32_t)THR_RAW_MIN;
    if (pos < 0)    { pos = 0; }
    if (pos > span) { pos = span; }

    out->raw      = raw;
    out->permille = (uint16_t)((pos * (int32_t)THR_MAX_PERMILLE) / span);

    /* [REVIEW] YENI: kablo kopma algilama (rehberdeki R1/R2 pencere tasarimi). Ham ADC degerine bakilir
       (THR_INVERT oncesi), cunku kopuk kablo fiziksel olarak 0 V ya da besleme tarafina gider. */
    static uint8_t s_out_cnt = 0U;
    uint16_t phys = (uint16_t)(sum / THR_ADC_SAMPLES);
    if ((phys < THR_FAULT_RAW_LOW) || (phys > THR_FAULT_RAW_HIGH)) {
        if (s_out_cnt < THR_FAULT_DEBOUNCE) { s_out_cnt++; }
    } else {
        s_out_cnt = 0U;
    }
    out->fault = (uint8_t)(s_out_cnt >= THR_FAULT_DEBOUNCE);
    if (out->fault) { out->permille = 0U; }
}
