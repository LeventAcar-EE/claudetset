/**
 * @file    app.h
 * @brief   Kit1 application layer. main.c only calls App_Init() and App_Run().
 */
#ifndef APP_H
#define APP_H

#include "main.h"

/* All CubeMX-generated handles the application needs, passed in from main.c */
typedef struct
{
    TIM_HandleTypeDef  *htim_encoder;    /* TIM3 - encoder mode          */
    ADC_HandleTypeDef  *hadc_throttle;   /* ADC1 - slide pot             */
    TIM_HandleTypeDef  *htim_adc_trig;   /* TIM6 - 1 kHz ADC trigger     */
    CAN_HandleTypeDef  *hcan;            /* CAN  - bus to other kits     */
    UART_HandleTypeDef *huart_debug;     /* USART2 - ST-Link virtual COM */
} AppHandles_t;

void App_Init(const AppHandles_t *handles);
void App_Run(void);   /* call continuously from while(1) */

#endif /* APP_H */
