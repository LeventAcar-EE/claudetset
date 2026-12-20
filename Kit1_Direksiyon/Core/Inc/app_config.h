/**
 * @file    app_config.h
 * @brief   Kit1 (steering wheel + throttle unit) - all tunable parameters.
 *          Change values HERE, not inside the modules.
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* ------------------------------------------------------------------ */
/* Scheduler                                                          */
/* ------------------------------------------------------------------ */
#define APP_TASK_PERIOD_MS      10U     /* read inputs + send CAN frame (100 Hz) */
#define APP_DEBUG_PERIOD_MS     100U    /* UART debug print (10 Hz)               */
#define APP_DEBUG_UART_ENABLE   1       /* 0 = no UART output                     */

/* ------------------------------------------------------------------ */
/* Steering: HW-040 encoder driven by the wheel shaft through 2 gears  */
/* ------------------------------------------------------------------ */
#define ENC_COUNTS_PER_REV      80      /* 20 detents x 4 edges (TIM encoder TI1+TI2) */
#define WHEEL_GEAR_TEETH        60      /* teeth on wheel-shaft gear   -> MEASURE & UPDATE */ /* [REVIEW] 40 -> 60: Ortak/ELE417 CAD'de P02_Disli_60T + P03_Disli_20T (oran 3:1). 40 ile aci 1.5 kat buyuk cikiyordu */
#define ENC_GEAR_TEETH          20      /* teeth on encoder-shaft gear -> MEASURE & UPDATE */
#define STEER_INVERT            0       /* 1 if turning RIGHT gives a NEGATIVE angle   */
#define STEER_LIMIT_DEG_X10     1800    /* output clamp: +/-180.0 deg                  */

/* Encoder push button (re-centre). Debounce = N x task period. */
#define BTN_DEBOUNCE_TICKS      3U      /* 3 x 10 ms = 30 ms */

/* ------------------------------------------------------------------ */
/* Throttle: slide potentiometer on ADC1_IN1 (PA0 / A0)                */
/* ------------------------------------------------------------------ */
#define THR_ADC_SAMPLES         16U     /* DMA circular buffer length (averaged) */
#define THR_ADC_FULL_SCALE      4095U   /* 12-bit ADC                            */
#define THR_INVERT              0       /* 1 if pedal released reads HIGH        */
#define THR_RAW_MIN             80U     /* raw at pedal released (+ dead zone) -> CALIBRATE */
#define THR_RAW_MAX             4000U   /* raw at pedal fully pressed          -> CALIBRATE */
#define THR_MAX_PERMILLE        1000U   /* output range 0..1000 (= 0.0..100.0 %)            */

#endif /* APP_CONFIG_H */
