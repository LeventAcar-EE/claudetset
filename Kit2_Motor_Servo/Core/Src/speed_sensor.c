/**
 * @file    speed_sensor.c
 * @brief   [REVIEW] YENI DOSYA - Arac hizi kaynagi. Aciklama speed_sensor.h icinde.
 */
#include "speed_sensor.h"
#include "main.h"

static uint16_t s_speed_permille = 0U;
static uint16_t s_rpm            = 0U;

#if (SPEED_SOURCE == SPEED_FROM_FC33)
/* ======================= Versiyon 1: FC-33 sensor ======================= */

#define FC33_GPIO_PORT   GPIOB
#define FC33_PIN         GPIO_PIN_6

static volatile uint32_t s_pulse_count   = 0U;  /* ISR'de artar, Update'te okunup sifirlanir */
static volatile uint32_t s_last_edge_cyc = 0U;  /* son gecerli kenarin DWT zaman damgasi     */
static uint32_t          s_min_cycles    = 0U;  /* FC33_MIN_PULSE_US'in cevrim karsiligi      */
static uint16_t          s_window[SPEED_WINDOW_SLOTS] = {0};
static uint8_t           s_win_idx       = 0U;
static uint32_t          s_t_update      = 0U;

void SpeedSensor_Init(void)
{
  /* DWT cevrim sayaci: kenarlar arasi sureyi mikrosaniye hassasiyetinde olcmek icin */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT       = 0U;
  DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;
  s_min_cycles      = (SystemCoreClock / 1000000U) * FC33_MIN_PULSE_US;

  /* PB6: dusen kenar kesmesi, dahili pull-up (FC-33 D0 cikisi) */
  __HAL_RCC_GPIOB_CLK_ENABLE();
  GPIO_InitTypeDef gpio = {0};
  gpio.Pin  = FC33_PIN;
  gpio.Mode = GPIO_MODE_IT_FALLING;
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(FC33_GPIO_PORT, &gpio);

  /* Oncelik: acil fren UART (0) ve CAN (1)'den dusuk */
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  s_t_update = HAL_GetTick();
}

/* EXTI 5..9 hatlarinin ortak kesmesi. CubeMX bu handler'i uretmiyor (PB6 .ioc'ta atanmadi),
   bu yuzden cakisma yok. Ileride CubeMX'te 5..9 arasi bir EXTI eklenirse bu fonksiyon tasinmali. */
void EXTI9_5_IRQHandler(void)
{
  if (__HAL_GPIO_EXTI_GET_IT(FC33_PIN) != 0U) {
    __HAL_GPIO_EXTI_CLEAR_IT(FC33_PIN);

    uint32_t now_cyc = DWT->CYCCNT;
    if ((now_cyc - s_last_edge_cyc) >= s_min_cycles) {  /* ziplama filtresi */
      s_last_edge_cyc = now_cyc;
      s_pulse_count++;
    }
  }
}

void SpeedSensor_Update(uint32_t now_ms, uint8_t applied_speed_pct)
{
  (void)applied_speed_pct;

  if ((now_ms - s_t_update) < SPEED_UPDATE_MS) {
    return;
  }
  s_t_update += SPEED_UPDATE_MS;

  /* Son 100 ms'deki darbe sayisini atomik olarak al */
  __disable_irq();
  uint32_t cnt  = s_pulse_count;
  s_pulse_count = 0U;
  __enable_irq();

  s_window[s_win_idx] = (uint16_t)((cnt > 0xFFFFU) ? 0xFFFFU : cnt);
  s_win_idx = (uint8_t)((s_win_idx + 1U) % SPEED_WINDOW_SLOTS);

  uint32_t sum = 0U;
  for (uint8_t i = 0U; i < SPEED_WINDOW_SLOTS; i++) {
    sum += s_window[i];
  }

  /* rpm = darbe * 60000 / (delik sayisi * pencere_ms) */
  uint32_t rpm = (sum * 60000U) / (FC33_PULSES_PER_REV * SPEED_UPDATE_MS * SPEED_WINDOW_SLOTS);
  s_rpm = (uint16_t)((rpm > 0xFFFFU) ? 0xFFFFU : rpm);

  uint32_t pm = (rpm * 1000U) / SPEED_MAX_RPM;
  s_speed_permille = (uint16_t)((pm > 1000U) ? 1000U : pm);
}

#else
/* ================= Versiyon 2: Hizi gaz degerinden tahmin et ================= */

static uint32_t s_est_x1000 = 0U;   /* tahmini hiz, permille x 1000 (tamsayi filtre hassasiyeti) */
static uint32_t s_t_last    = 0U;

void SpeedSensor_Init(void)
{
  s_t_last = HAL_GetTick();
}

void SpeedSensor_Update(uint32_t now_ms, uint8_t applied_speed_pct)
{
  uint32_t dt = now_ms - s_t_last;
  s_t_last = now_ms;
  if (dt > THR_SPEED_TAU_MS) { dt = THR_SPEED_TAU_MS; }

  if (applied_speed_pct > THR_APPLIED_MAX_PCT) { applied_speed_pct = THR_APPLIED_MAX_PCT; }
  uint32_t target_x1000 = ((uint32_t)applied_speed_pct * 1000U * 1000U) / THR_APPLIED_MAX_PCT;

  /* 1. derece alcak geciren filtre: est += (hedef - est) * dt / tau */
  if (target_x1000 >= s_est_x1000) {
    s_est_x1000 += ((target_x1000 - s_est_x1000) * dt) / THR_SPEED_TAU_MS;
  } else {
    s_est_x1000 -= ((s_est_x1000 - target_x1000) * dt) / THR_SPEED_TAU_MS;
  }

  s_speed_permille = (uint16_t)(s_est_x1000 / 1000U);
  s_rpm            = 0U;
}

#endif /* SPEED_SOURCE */

uint16_t SpeedSensor_GetPermille(void) { return s_speed_permille; }
uint16_t SpeedSensor_GetRpm(void)      { return s_rpm; }
