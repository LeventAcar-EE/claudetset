#include "actuators.h"
#include "main.h"
#include "tim.h"

/* Live Expressions teshisi icin hedef ve anlik servo PWM degerleri (us) */
volatile uint16_t g_servo_target_us  = Servo_Center_us;
volatile uint16_t g_servo_current_us = Servo_Center_us;

static uint8_t s_servo_hw_ok = 0U;

/* Sistem acildiginda PWM kanallarini baslatir ve tekerlekleri guvenli konuma alir */
void Actuators_Init(void)
{
  //PWM kanallarini baslat
  HAL_StatusTypeDef s1 = HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1); // PA6 Sol Servo
  HAL_StatusTypeDef s2 = HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2); // PA7 Sag Servo
  s_servo_hw_ok = ((s1 == HAL_OK) && (s2 == HAL_OK)) ? 1U : 0U;
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1); // PA0 L298N ENA
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2); // PA1 L298N ENB

  //baslangic: servolar 90 derece merkezde, motorlar durmus
  g_servo_target_us  = Servo_Center_us;
  g_servo_current_us = Servo_Center_us;
  TIM3->CCR1 = Servo_Center_us;
  TIM3->CCR2 = Servo_Center_us;
  Motor_Set(Motor_stop, 0U);
}

uint8_t Actuators_IsServoHealthy(void)
{
  if (s_servo_hw_ok == 0U) {
    return 0U;
  }
  if ((TIM3->CR1 & TIM_CR1_CEN) == 0U) {
    return 0U;
  }
  if ((TIM3->CCER & (TIM_CCER_CC1E | TIM_CCER_CC2E)) != (TIM_CCER_CC1E | TIM_CCER_CC2E)) {
    return 0U;
  }
  if ((g_servo_current_us < Servo_HW_Min_us) || (g_servo_current_us > Servo_HW_Max_us)) {
    return 0U;
  }
  return 1U;
}

/* Slew-rate + lineer hiz-duyarli direksiyon hassasiyeti (tam sayi, float yok):
 * 0..17 m/dk   (0..1 km/h) -> %100 (+/-35 deg -> +/-389 us)
 * 17..133 m/dk (1..8 km/h) -> lineer %100 -> %29
 * 133+ m/dk    (8 km/h)    -> %29 (~+/-10 deg -> +/-113 us)  [REVIEW] araliklar actuators.h'den */
uint8_t Smooth_Servo(uint8_t target_cmd, uint8_t speed_mpm) {
  // Mekanik koruma: 180 ustu deger gelirse sinirda kilitle
  if (target_cmd > 180U) {
    target_cmd = 180U;
  }

  // Hiza gore lineer hassasiyet (%100 -> %29) - yalnizca tam sayi hesabi
  uint32_t sens_pct;
  if (speed_mpm <= STEER_START_MPM) {
    sens_pct = 100U;
  } else if (speed_mpm >= STEER_FULL_MPM) {
    sens_pct = STEER_SENS_MIN_PCT;
  } else {
    uint32_t speed_delta = (uint32_t)(speed_mpm - STEER_START_MPM);
    uint32_t speed_range = (uint32_t)(STEER_FULL_MPM - STEER_START_MPM);
    uint32_t pct_drop    = 100U - STEER_SENS_MIN_PCT;
    sens_pct = 100U - ((speed_delta * pct_drop + (speed_range / 2U)) / speed_range);
  }

  // target_cmd (0..90..180) -> merkez (1500 us) etrafinda simetrik sapma (delta_us)
  int32_t  cmd_offset    = (int32_t)target_cmd - 90;
  uint32_t abs_cmd       = (cmd_offset >= 0) ? (uint32_t)cmd_offset : (uint32_t)(-cmd_offset);
  uint32_t max_half_span = (uint32_t)(Servo_Wheel_Max_us - Servo_Center_us);
  uint32_t abs_delta_us  = (abs_cmd * max_half_span * sens_pct + 4500U) / 9000U;
  int32_t  delta_us      = (cmd_offset >= 0) ? (int32_t)abs_delta_us : -(int32_t)abs_delta_us;

  uint32_t target_angle_us = (uint32_t)((int32_t)Servo_Center_us + delta_us);
  g_servo_target_us = (uint16_t)target_angle_us;

  uint16_t current_servo_us = g_servo_current_us;

  /*********************** mevcut acıyı günceller******************** */
  if (current_servo_us < target_angle_us) {
    uint32_t diff = target_angle_us - current_servo_us;
    if (diff > Servo_Step_us) {
      current_servo_us += Servo_Step_us;
    } else {
      current_servo_us += (uint16_t)diff;
    }
  } else if (current_servo_us > target_angle_us) {
    uint32_t diff = current_servo_us - target_angle_us;
    if (diff > Servo_Step_us) {
      current_servo_us -= Servo_Step_us;
    } else {
      current_servo_us -= (uint16_t)diff;
    }
  }

  g_servo_current_us = current_servo_us;
  TIM3->CCR1 = current_servo_us; // PA6 Sol servo
  TIM3->CCR2 = current_servo_us; // PA7 Sag servo

  // Mikrosaniye degerini donanim referansina (500..2500 us -> 0..180 deg) gore yuvarlayarak dereceye cevir
  uint16_t clamped_us = current_servo_us;
  if (clamped_us < Servo_HW_Min_us) {
    clamped_us = Servo_HW_Min_us;
  } else if (clamped_us > Servo_HW_Max_us) {
    clamped_us = Servo_HW_Max_us;
  }

  uint32_t hw_span_us = (uint32_t)(Servo_HW_Max_us - Servo_HW_Min_us);
  return (uint8_t)((((uint32_t)(clamped_us - Servo_HW_Min_us) * 180U) + (hw_span_us / 2U)) / hw_span_us);
}

void Motor_Set(MotorState_t dir, uint8_t speed_pct) {
  // dir: direction of motor               speed_pct: 0-100% speed

  if (speed_pct > 100U) {
    speed_pct = 100U;
  }

  // 0-100 yuzde hizini 0-500 CCR araligina oranlar (motor maximum 6V de çalıştıgı icin)
  uint32_t gas_us = (((uint32_t)speed_pct * Motor_max) / 100U);

  // Bit set reset. 0-15 : set ,  16-31: reset
  /***************
      In1: PA8
      In2: PB6
      In3: PB4
      In4: PB5

      In1-In2 (SAĞ TT MOTOR): ileri (10) | geri (01) | Serbest Dur (00) | Ani fren (11)
  ***************/
  if (dir == Motor_forward) {
    GPIOA->BSRR = (uint32_t)IN1_Pin; //uint32 cünkü BSRR 32 bitte çalışıyor. // IN1 = 1
    GPIOB->BSRR = (uint32_t)IN3_Pin | ((uint32_t)(IN2_Pin | IN4_Pin) << 16U); // IN3 = 1, IN2 , IN4 = 0
  } else if (dir == Motor_reverse) {
    GPIOA->BSRR = ((uint32_t)IN1_Pin << 16U); // IN1 = 0 (RESET)
    GPIOB->BSRR = (uint32_t)(IN2_Pin | IN4_Pin) | ((uint32_t)IN3_Pin << 16U); // IN2 , IN4 = 1, IN3 = 0
  } else if (dir == Motor_brake) {
    // L298N ani fren: motor state 11 yapılır ve ena/eba 999 yapilir
    GPIOA->BSRR = (uint32_t)IN1_Pin; // IN1 = 1
    GPIOB->BSRR = (uint32_t)(IN2_Pin | IN3_Pin | IN4_Pin); // IN2, IN3, IN4 = 1
    gas_us = 999U; // Aktif frenin calismasi icin ENA/ENB acik olmali
  } else { // Motor_stop veya baska bir şey
    GPIOA->BSRR = ((uint32_t)IN1_Pin << 16U); // IN1 = 0
    GPIOB->BSRR = ((uint32_t)(IN2_Pin | IN3_Pin | IN4_Pin) << 16U); // IN2, IN3, IN4 = 0
    gas_us = 0U; // Dururken PWM hizini da kesin sifirla
  }

  TIM2->CCR1 = gas_us; // PA0 - L298N ENA (Sag Motor Hiz)
  TIM2->CCR2 = gas_us; // PA1 - L298N ENB (Sol Motor Hiz)
}
