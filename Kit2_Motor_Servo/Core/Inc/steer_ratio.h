/**
 * @file    steer_ratio.h
 * @brief   [REVIEW] YENI DOSYA - Hiza bagli degisken direksiyon orani (variable steering ratio).
 *
 *  Oran = direksiyon simidi acisi / tekerlek acisi.
 *    Dusuk hiz  -> kucuk oran (3.2:1): az cevirince tekerlek cok doner, park kolay.
 *    Yuksek hiz -> buyuk oran (ornek 8:1): ayni cevirme tekerlegi az dondurur, arac stabil.
 *  Aradaki hizlarda oran dogrusal (lineer) olarak degisir.
 *
 *  Eski sabit oran 4:1 idi (simit +/-180 -> tekerlek +/-45). Simit yazilim siniri +/-144 (= 80 enkoder sayimi)
 *  oldugu icin sabit ve dusuk hiz orani 3.2:1: 144 / 3.2 = 45 derece, tam kilit tam sinirda.
 *  STEER_VARIABLE_RATIO_ENABLE = 0 yapilirsa eski sabit oran davranisina donulur.
 */
#ifndef INC_STEER_RATIO_H_
#define INC_STEER_RATIO_H_

#include <stdint.h>

#define STEER_VARIABLE_RATIO_ENABLE  1

#define STEER_RATIO_FIXED_X10        32U    /* sabit oran 3.2:1 (ENABLE = 0 iken): Kit1 +/-144 -> tekerlek +/-45 */
#define STEER_RATIO_LOW_X10          32U    /* 3.2:1  -> dusuk hizda: +/-80 sayim (+/-144) = tam +/-45 tekerlek */
#define STEER_RATIO_HIGH_X10         80U    /* 8.0:1  -> yuksek hizda                     */
#define STEER_SPEED_LOW_PERMILLE     100U   /* %10 hizin altinda: LOW oran                */
#define STEER_SPEED_HIGH_PERMILLE    700U   /* %70 hizin ustunde: HIGH oran               */

#define STEER_WHEEL_MAX_DEG_X10      450    /* tekerlek mekanik siniri +/-45.0 derece     */

/* Hiza gore oran (x10). speed_permille: 0..1000 */
uint16_t SteerRatio_GetX10(uint16_t speed_permille);

/* Simit acisi (0.1 derece, + = sag) ve oran -> Smooth_Servo'nun bekledigi 0..180 komut (90 = merkez) */
uint8_t  SteerRatio_ToServoCmd(int16_t steer_angle_x10, uint16_t ratio_x10);

#endif /* INC_STEER_RATIO_H_ */
