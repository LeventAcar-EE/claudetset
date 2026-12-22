/**
 * @file    steer_ratio.c
 * @brief   [REVIEW] YENI DOSYA - Hiza bagli degisken direksiyon orani. Aciklama steer_ratio.h icinde.
 */
#include "steer_ratio.h"

uint16_t SteerRatio_GetX10(uint16_t speed_permille)
{
#if STEER_VARIABLE_RATIO_ENABLE
  if (speed_permille <= STEER_SPEED_LOW_PERMILLE) {
    return STEER_RATIO_LOW_X10;
  }
  if (speed_permille >= STEER_SPEED_HIGH_PERMILLE) {
    return STEER_RATIO_HIGH_X10;
  }
  /* Lineer interpolasyon: LOW + (HIGH - LOW) * (v - vL) / (vH - vL) */
  uint32_t span_v = STEER_SPEED_HIGH_PERMILLE - STEER_SPEED_LOW_PERMILLE;
  uint32_t dv     = (uint32_t)speed_permille - STEER_SPEED_LOW_PERMILLE;
  return (uint16_t)(STEER_RATIO_LOW_X10 + ((STEER_RATIO_HIGH_X10 - STEER_RATIO_LOW_X10) * dv) / span_v);
#else
  (void)speed_permille;
  return STEER_RATIO_FIXED_X10;
#endif
}

uint8_t SteerRatio_ToServoCmd(int16_t steer_angle_x10, uint16_t ratio_x10)
{
  if (ratio_x10 == 0U) {
    ratio_x10 = STEER_RATIO_FIXED_X10;
  }

  /* Tekerlek acisi (0.1 derece) = simit acisi / oran */
  int32_t wheel_x10 = ((int32_t)steer_angle_x10 * 10) / (int32_t)ratio_x10;
  if (wheel_x10 >  STEER_WHEEL_MAX_DEG_X10) { wheel_x10 =  STEER_WHEEL_MAX_DEG_X10; }
  if (wheel_x10 < -STEER_WHEEL_MAX_DEG_X10) { wheel_x10 = -STEER_WHEEL_MAX_DEG_X10; }

  /* Smooth_Servo: 0..180 komut = Servo_Wheel_Min_us..Max_us = tekerlekte -/+STEER_WHEEL_MAX_DEG_X10.
     komut = 90 + wheel_x10 * 90 / STEER_WHEEL_MAX_DEG_X10  (+/-35 derecede 1 birim = 0.39 derece) */
  int32_t cmd = 90 + ((wheel_x10 * 90) / STEER_WHEEL_MAX_DEG_X10);
  if (cmd < 0)   { cmd = 0; }
  if (cmd > 180) { cmd = 180; }
  return (uint8_t)cmd;
}
