/**
 * @file    test_console.c
 * @brief   [TEST] YENI DOSYA - Kit2 masa testi. Aciklama test_console.h icinde.
 *
 *  USART2 (PA2/PA3) pinleri MX_GPIO_Init'te zaten AF7 olarak ayarli (Nucleo ST-Link sanal COM).
 *  .ioc'ye dokunmamak icin USART2 burada register seviyesinde aciliyor; kesme kullanilmiyor
 *  (yoklama), boylece can_comm.c'deki HAL_UART_RxCpltCallback etkilenmiyor.
 */
#include "test_console.h"

#if HOME_TEST_MODE

#include "main.h"
#include <stdio.h>

volatile int16_t  dbg_steer_deg_x10   = 0;
volatile uint16_t dbg_speed_permille  = 0U;
volatile uint16_t dbg_ratio_x10       = 0U;
volatile int16_t  dbg_target_tire_x10 = 0;
volatile uint16_t dbg_servo_us        = 0U;
volatile int16_t  dbg_tire_deg_x10    = 0;
volatile uint16_t dbg_motor_ccr       = 0U;
volatile uint8_t  dbg_motor_dir       = 0U;
volatile uint8_t  dbg_applied_speed   = 0U;
volatile uint8_t  dbg_sys_status      = 0U;

#define TC_BAUD          115200U
#define TC_PRINT_MS      200U
#define TC_LINE_MAX      24U
#define TC_TX_MAX        200U

static char     s_line[TC_LINE_MAX];
static uint8_t  s_line_len = 0U;
static char     s_tx[TC_TX_MAX];
static uint16_t s_tx_len   = 0U;
static uint16_t s_tx_pos   = 0U;
static uint32_t s_t_print  = 0U;

/* 0.1 derece degerini "+45.0" gibi yazar (float printf kullanmadan) */
static int fmt_x10(char *buf, int size, int32_t v)
{
  char sign = (v < 0) ? '-' : '+';
  if (v < 0) { v = -v; }
  return snprintf(buf, (size_t)size, "%c%ld.%ld", sign, (long)(v / 10), (long)(v % 10));
}

static void tc_queue(const char *str, int len)
{
  if (s_tx_pos < s_tx_len) { return; }          /* onceki satir hala gidiyor: bu satiri atla */
  if (len > (int)TC_TX_MAX) { len = (int)TC_TX_MAX; }
  for (int i = 0; i < len; i++) { s_tx[i] = str[i]; }
  s_tx_len = (uint16_t)len;
  s_tx_pos = 0U;
}

static int32_t clamp32(int32_t v, int32_t lo, int32_t hi)
{
  if (v < lo) { return lo; }
  if (v > hi) { return hi; }
  return v;
}

/* "a -140" -> cmd 'a', deger -140. Deger yoksa has_val = 0 */
static void tc_execute(void)
{
  s_line[s_line_len] = '\0';
  char cmd = s_line[0];
  if (cmd >= 'A' && cmd <= 'Z') { cmd = (char)(cmd - 'A' + 'a'); }

  int32_t val = 0; int neg = 0; int has_val = 0;
  for (uint8_t i = 1U; i < s_line_len; i++) {
    char c = s_line[i];
    if (c == '-' && !has_val) { neg = 1; }
    else if (c >= '0' && c <= '9') { val = val * 10 + (c - '0'); has_val = 1; if (val > 10000) { val = 10000; } }
  }
  if (neg) { val = -val; }

  char msg[64];
  int n;
  switch (cmd) {
    case 'v': if (!has_val) { goto bad; } test_speed = (int8_t)clamp32(val, -100, 100);
              n = snprintf(msg, sizeof msg, "OK hiz=%d%%\r\n", (int)test_speed); break;
    case 'a': if (!has_val) { goto bad; } test_steer_deg = (int16_t)clamp32(val, -140, 140);
              n = snprintf(msg, sizeof msg, "OK simit=%d derece\r\n", (int)test_steer_deg); break;
    case 'f': if (!has_val) { goto bad; } test_force_fixed_ratio = (val != 0) ? 1U : 0U;
              n = snprintf(msg, sizeof msg, "OK oran=%s\r\n", test_force_fixed_ratio ? "sabit 3.1" : "hiza bagli"); break;
    case 'e': if (!has_val) { goto bad; } test_estop = (val != 0) ? 1U : 0U;
              n = snprintf(msg, sizeof msg, "OK acil fren=%u\r\n", (unsigned)test_estop); break;
    case 'd': if (!has_val) { goto bad; } test_dist = (uint8_t)clamp32(val, 0, 255);
              n = snprintf(msg, sizeof msg, "OK mesafe=%u cm\r\n", (unsigned)test_dist); break;
    case 's': test_speed = 0; test_steer_deg = 0; test_estop = 0U;
              n = snprintf(msg, sizeof msg, "OK sifirlandi\r\n"); break;
    default:
    bad:      n = snprintf(msg, sizeof msg, "? komutlar: v a f e d s (ornek: v 40, a -140)\r\n"); break;
  }
  s_tx_pos = s_tx_len;   /* cevap durum satirindan once gitsin */
  tc_queue(msg, n);
}

void TestConsole_Init(void)
{
  /* PA2/PA3 MX_GPIO_Init'te AF7 (USART2). USART2 saati PCLK1 (32 MHz). */
  __HAL_RCC_USART2_CLK_ENABLE();
  USART2->CR1 = 0U;
  USART2->BRR = (HAL_RCC_GetPCLK1Freq() + (TC_BAUD / 2U)) / TC_BAUD;
  USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

  s_t_print = HAL_GetTick();
  static const char hello[] = "\r\nKit2 TEST modu. Komutlar: v <hiz%>, a <simit derece>, f <0|1>, e <0|1>, d <cm>, s\r\n";
  tc_queue(hello, (int)(sizeof hello - 1U));
}

void TestConsole_Process(uint32_t now_ms)
{
  /* --- RX: yoklama --- */
  uint32_t isr = USART2->ISR;
  if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {
    USART2->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NCF;
  }
  if (isr & USART_ISR_RXNE) {
    char c = (char)(USART2->RDR & 0xFFU);
    if (c == '\r' || c == '\n') {
      if (s_line_len > 0U) { tc_execute(); }
      s_line_len = 0U;
    } else if (s_line_len < (TC_LINE_MAX - 1U)) {
      s_line[s_line_len++] = c;
    }
  }

  /* --- TX: her turda en fazla 1 karakter (bloklamaz) --- */
  if ((s_tx_pos < s_tx_len) && (USART2->ISR & USART_ISR_TXE)) {
    USART2->TDR = (uint8_t)s_tx[s_tx_pos++];
  }

  /* --- 200 ms durum satiri --- */
  if ((now_ms - s_t_print) >= TC_PRINT_MS) {
    s_t_print = now_ms;
    char a[10], t[10], w[10];
    fmt_x10(a, sizeof a, dbg_steer_deg_x10);
    fmt_x10(t, sizeof t, dbg_target_tire_x10);
    fmt_x10(w, sizeof w, dbg_tire_deg_x10);
    char line[TC_TX_MAX];
    int n = snprintf(line, sizeof line,
        "SIMIT=%s ORAN=%u.%u HIZ=%u/1000 | HEDEF=%s SERVO=%uus TEKER=%s | MOTOR dir=%u ccr=%u guc=%u%% | ST=%u RX=%lu\r\n",
        a, (unsigned)(dbg_ratio_x10 / 10U), (unsigned)(dbg_ratio_x10 % 10U), (unsigned)dbg_speed_permille,
        t, (unsigned)dbg_servo_us, w,
        (unsigned)dbg_motor_dir, (unsigned)dbg_motor_ccr, (unsigned)dbg_applied_speed,
        (unsigned)dbg_sys_status, (unsigned long)dbg_rx_kit1_count);
    tc_queue(line, n);
  }
}

void TestConsole_UpdateDebug(int16_t steer_x10, uint16_t speed_permille, uint16_t ratio_x10,
                             uint8_t servo_cmd, uint8_t motor_dir, uint8_t applied_speed,
                             uint8_t sys_status)
{
  dbg_steer_deg_x10   = steer_x10;
  dbg_speed_permille  = speed_permille;
  dbg_ratio_x10       = ratio_x10;
  dbg_target_tire_x10 = (int16_t)(((int16_t)servo_cmd - 90) * 5);   /* komut 0..180 -> +/-450 */
  dbg_servo_us        = (uint16_t)TIM3->CCR1;
  /* MG996R: 1000..2000 us = 0..180 derece -> 1 us = 0.18 derece; 1500 us = merkez */
  dbg_tire_deg_x10    = (int16_t)((((int32_t)dbg_servo_us - 1500) * 18) / 10);
  dbg_motor_ccr       = (uint16_t)TIM2->CCR1;
  dbg_motor_dir       = motor_dir;
  dbg_applied_speed   = applied_speed;
  dbg_sys_status      = sys_status;
}

#endif /* HOME_TEST_MODE */
