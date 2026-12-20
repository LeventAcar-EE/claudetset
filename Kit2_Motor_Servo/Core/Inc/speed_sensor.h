/**
 * @file    speed_sensor.h
 * @brief   [REVIEW] YENI DOSYA - Arac hizi kaynagi (hiza bagli direksiyon orani icin).
 *
 *  Iki versiyon var, SPEED_SOURCE ile secilir:
 *    SPEED_FROM_FC33     : FC-33 optik hiz sensoru (PB6 / Arduino D10, EXTI6) darbe sayar.
 *    SPEED_FROM_THROTTLE : Hiz, Kit 1'den gelen gaz degerinden tahmin edilir
 *                          (gercek arac gibi yavas hizlansin diye 1. derece alcak geciren filtre).
 *
 *  Cikis: 0..1000 (permille) = azami hizin binde kaci. steer_ratio.c bunu kullanir.
 *
 *  FC-33 baglantisi: VCC -> 3V3 (5V de olur, PB6 5V toleransli), GND -> GND, D0 -> PB6.
 *  NOT: PB6 pinini CubeMX'te baska bir ise ATAMAYIN. Pin bu dosyada (kullanici kodunda)
 *       ayarlaniyor; boylece CubeMX "Generate Code" bu ayari silemez.
 */
#ifndef INC_SPEED_SENSOR_H_
#define INC_SPEED_SENSOR_H_

#include <stdint.h>

/* ------------------------- Versiyon secimi ------------------------- */
#define SPEED_FROM_FC33        1
#define SPEED_FROM_THROTTLE    2

#define SPEED_SOURCE           SPEED_FROM_FC33   /* <-- burayi degistirerek iki versiyon arasinda gec */

/* ------------------------- FC-33 ayarlari -------------------------- */
#define FC33_PULSES_PER_REV    20U    /* enkoder diskindeki delik sayisi -> SAYIP GUNCELLE      */
#define FC33_MIN_PULSE_US      300U   /* bundan kisa aralikli kenarlar ziplama sayilir (debounce) */
#define SPEED_MAX_RPM          300U   /* %100 hiz kabul edilen tekerlek devri -> OLCUP GUNCELLE   */
#define SPEED_UPDATE_MS        100U   /* hiz hesap periyodu                                      */
#define SPEED_WINDOW_SLOTS     4U     /* 4 x 100 ms = 400 ms kayan pencere (dusuk devirde puruzsuz) */

/* ---------------------- Gazdan tahmin ayarlari --------------------- */
#define THR_APPLIED_MAX_PCT    50U    /* Kit 2 motora en fazla %50 guc veriyor (Motor_max = 500/999) */
#define THR_SPEED_TAU_MS       800U   /* tahmini hizin %63'e ulasma suresi (arac ataleti)           */

void     SpeedSensor_Init(void);
/* Ana donguden her 5 ms cagrilir. applied_speed_pct: Kit 2'nin motora uyguladigi guc (0..50). */
void     SpeedSensor_Update(uint32_t now_ms, uint8_t applied_speed_pct);
uint16_t SpeedSensor_GetPermille(void);   /* 0..1000 */
uint16_t SpeedSensor_GetRpm(void);        /* sadece FC-33 versiyonunda anlamli */

#endif /* INC_SPEED_SENSOR_H_ */
