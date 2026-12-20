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
#define ENC_COUNTS_PER_REV      120     /* 30 detents x 4 edges (TIM encoder TI1+TI2) */ /* [REVIEW] 80 -> 120: rehber HW-040 = 30 tik/tur (300 sayim/simit turu, 1.2 derece/sayim) */
#define WHEEL_GEAR_TEETH        50      /* teeth on wheel-shaft gear   -> MEASURE & UPDATE */ /* [REVIEW] 40 -> 50: gercek disli 50T / 20T (oran 2.5:1), kullanici onayladi */
#define ENC_GEAR_TEETH          20      /* teeth on encoder-shaft gear -> MEASURE & UPDATE */
#define STEER_INVERT            0       /* 1 if turning RIGHT gives a NEGATIVE angle   */
#define STEER_LIMIT_DEG_X10     1350    /* output clamp: +/-135.0 deg                  */ /* [REVIEW] 1800 -> 1350: rehberdeki yazilim araligi +/-135 (mekanik stop +/-150) */

/* Encoder push button (re-centre). Debounce = N x task period. */
#define BTN_DEBOUNCE_TICKS      3U      /* 3 x 10 ms = 30 ms */

/* ------------------------------------------------------------------ */
/* Throttle: slide potentiometer on ADC1_IN1 (PA0 / A0)                */
/* ------------------------------------------------------------------ */
#define THR_ADC_SAMPLES         16U     /* DMA circular buffer length (averaged) */
#define THR_ADC_FULL_SCALE      4095U   /* 12-bit ADC                            */
#define THR_INVERT              0       /* 1 if pedal released reads HIGH        */
#define THR_RAW_MIN             380U    /* raw at pedal released (+ dead zone) -> CALIBRATE */ /* [REVIEW] 80 -> 380: R1/R2/10k agiyla serbest pedal ~313 raw; 80 ile pedal bosta ~%6 gaz veriyordu */
#define THR_RAW_MAX             3350U   /* raw at pedal fully pressed          -> CALIBRATE */ /* [REVIEW] 4000 -> 3350: tam basili ~3440 raw (hesap); 4000'e hic ulasilamazdi */
#define THR_MAX_PERMILLE        1000U   /* output range 0..1000 (= 0.0..100.0 %)            */
/* [REVIEW] YENI: kablo kopma algilama (rehber: R1/R2 = 1k pencere + 10k pull-down).
   Normal kullanimda raw bu pencerenin icinde kalir; disina cikarsa sensor hatasi (bit2) ve gaz = 0.
   Pedal serbest/tam basili raw degerlerini olcup pencereyi onlarin biraz disina koyun -> CALIBRATE */
#define THR_FAULT_RAW_LOW       150U    /* bunun alti: wiper veya VCC ucu kopuk (pull-down 0 V'a ceker) */
#define THR_FAULT_RAW_HIGH      3600U   /* bunun ustu: GND ucu kopuk (~3720 raw)               */
#define THR_FAULT_DEBOUNCE      5U      /* art arda 5 okuma (5 x 10 ms) disarida kalirsa hata  */

#endif /* APP_CONFIG_H */
