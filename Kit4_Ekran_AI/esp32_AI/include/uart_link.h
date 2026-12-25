#ifndef ESP32_AI_UART_LINK_H
#define ESP32_AI_UART_LINK_H

#include <stdbool.h>
#include <stdint.h>
#include "ai_client.h"
#include "uart_protocol.h"

/* ESP32-WROOM-32D Serial2 pinleri */
#define ESP_UART_RX_PIN         16
#define ESP_UART_TX_PIN         17
#define ESP_UART_RX_BUF_SIZE    2048U

/* Pencere icinde olay tespit esikleri [REVIEW] m/dk olcegine guncellendi (arac 0..133 m/dk = 0..8 km/h).
 * Kit2 hizi 500 ms'de bir gunceller; ESP32 100 ms'de bir alir, yani degisim tek ornekte gorunur. */
#define HARD_BRAKE_DELTA_MPM    40    /* bir guncellemede >= 40 m/dk (2.4 km/h) dusus = sert fren   (eskiden 8 km/h) */
#define RAPID_ACCEL_DELTA_MPM   30    /* bir guncellemede >= 30 m/dk (1.8 km/h) artis = ani hizlanma (eskiden 8 km/h) */
#define EVENT_COOLDOWN_SAMPLES  5U    /* Ayni fren/gaz olayini 500 ms icinde cift sayma */
#define FOLLOW_WARN_DIST_CM     30U   /* Takip ihlali mesafe esigi (cm) */

/* SbwAiFeedbackMsg_t.ai_warning bit maskesi */
#define AI_WARN_BIT_DRIVER      (1U << 0)
#define AI_WARN_BIT_PAUSED      (1U << 1)
#define AI_WARN_BIT_VALID       (1U << 2)

typedef struct
{
	uint32_t rx_frames;
	uint32_t rx_bytes;
	uint32_t tx_frames;
	uint32_t steer_samples;
	uint32_t speed_samples;
} UartLinkStats_t;

void uart_link_init(void);
void uart_link_poll(void);
bool uart_link_build_summary(TelemetrySummary_t *out_summary);
void uart_link_reset_window(bool flush_rx);
void uart_link_send_ai_feedback(const AIDecision_t *decision, bool is_paused);
void uart_link_get_stats(UartLinkStats_t *out_stats);

#endif /* ESP32_AI_UART_LINK_H */