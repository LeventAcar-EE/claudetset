#include <Arduino.h>
#include <WiFi.h>
#include "secrets.h"
#include "ai_client.h"
#include "web_client.h"
#include "uart_link.h"

#define WINDOW_INTERVAL_MS   5000
#define MAX_TEST_WINDOWS     0      /* 0 yapilirsa sinirsiz calisir */
#define USE_SIMULATED_DATA   0      /* 0: Kit 4 UART verisi, 1: sahte test verisi */

TelemetrySummary_t telemetry_data = {0};
DriverHistory_t    driver_history = {Profile_Normal, 80, 80, 80, 0, false, false};
AIDecision_t       AI_Data        = {Profile_Normal, 0.0f, false, false};

static uint32_t last_window_ms = 0;
static uint32_t sent_windows   = 0;

#if USE_SIMULATED_DATA
/* [REVIEW] sahte hizlar m/dk olcegine cekildi (arac 0..133 m/dk = 0..8 km/h) */
static void load_simulated_telemetry(uint32_t step, TelemetrySummary_t *out)
{
    switch (step % 3) {
        case 0:
            out->avg_speed = 50; out->max_speed = 60; out->hard_brakes = 0;
            out->rapid_accel = 0; out->following_violation = 0; out->steering_variance = 8;
            break;
        case 1:
            out->avg_speed = 105; out->max_speed = 130; out->hard_brakes = 3;
            out->rapid_accel = 4; out->following_violation = 60; out->steering_variance = 22;
            break;
        case 2:
            out->avg_speed = 55; out->max_speed = 62; out->hard_brakes = 0;
            out->rapid_accel = 1; out->following_violation = 5; out->steering_variance = 65;
            break;
    }
}
#endif

void setup()
{
    Serial.begin(115200);
    delay(500);

    uart_link_init();
    Serial.printf("[UART] Serial2 baslatildi (RX=%d, TX=%d, %u bps)\n",
                  ESP_UART_RX_PIN, ESP_UART_TX_PIN, SBW_UART_BAUDRATE_BPS);

    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    Serial.printf("Connecting to %s \n", WIFI_SSID);
    uint8_t attempts = 0;
    while (WiFi.status() != WL_CONNECTED) {
        delay(500);
        Serial.print(".");
        attempts++;
        if (attempts > 20) {
            Serial.println("\nCan't connect to WiFi");
            break;
        }
    }

    if (WiFi.status() == WL_CONNECTED) {
        Serial.println("\nWiFi connected");
        Serial.println(WiFi.localIP());

        Serial.println("[MAIN] Sunucudan surucu gecmisi cekiliyor...");
        if (web_client_fetch_baseline(&driver_history)) {
            Serial.printf("[MAIN] Gecmis Yuklendi -> Baskin: %s | Guven: %u | Fren: %u | Serit: %u | Pencere: %u\n",
                          ai_client_profile_to_str(driver_history.dominant_profile),
                          driver_history.overall_trust_score,
                          driver_history.brake_score,
                          driver_history.lane_score,
                          driver_history.total_windows);
        } else {
            Serial.println("[MAIN] Sunucuya ulasilamadi, varsayilan profil (80 puan) ile devam ediliyor.");
        }
    }

    last_window_ms = millis();
}

void loop()
{
    /* Wi-Fi durumundan bagimsiz olarak UART RX hattini surekli bosalt */
    uart_link_poll();

    if (WiFi.status() != WL_CONNECTED) {
        return;
    }

    if (MAX_TEST_WINDOWS > 0 && sent_windows >= MAX_TEST_WINDOWS) {
        return;
    }

    uint32_t now = millis();
    if (now - last_window_ms < WINDOW_INTERVAL_MS) {
        return;
    }

    if (driver_history.is_paused) {
        Serial.println("[MAIN] Akis web panelinden duraklatildi. Devam komutu bekleniyor...");
        web_client_fetch_baseline(&driver_history);
        uart_link_send_ai_feedback(&AI_Data, driver_history.is_paused);
        uart_link_reset_window(true);
        last_window_ms = millis();
        return;
    }

#if USE_SIMULATED_DATA
    load_simulated_telemetry(sent_windows, &telemetry_data);
#else
    if (!uart_link_build_summary(&telemetry_data)) {
        UartLinkStats_t st;
        uart_link_get_stats(&st);
        Serial.printf("[MAIN] 5 sn icinde telemetri (0x30) gelmedi (rxBytes=%lu, rxFrames=%lu). AI atlandi.\n",
                      (unsigned long)st.rx_bytes, (unsigned long)st.rx_frames);
        uart_link_reset_window(false);
        last_window_ms = millis();
        return;
    }
#endif

    Serial.printf("\n[MAIN] Pencere #%lu -> Avg:%u Max:%u Fren:%u Gaz:%u Takip:%u%% Var:%u\n",
                  (unsigned long)(sent_windows + 1U),
                  telemetry_data.avg_speed,
                  telemetry_data.max_speed,
                  telemetry_data.hard_brakes,
                  telemetry_data.rapid_accel,
                  telemetry_data.following_violation,
                  telemetry_data.steering_variance);

    if (ai_client_evaluate(&telemetry_data, &driver_history, &AI_Data)) {
        Serial.printf("[AI] Profil: %s | Guven: %.2f | Uyari: %s\n",
                      ai_client_profile_to_str(AI_Data.profile),
                      AI_Data.confidence,
                      AI_Data.warn_driver ? "EVET" : "HAYIR");

        /* Karari web POST beklemeden hemen Kit 4'e geri gonder */
        uart_link_send_ai_feedback(&AI_Data, driver_history.is_paused);

        bool paused_flag = false;
        if (web_client_post_telemetry(&telemetry_data, &AI_Data, &paused_flag)) {
            driver_history.is_paused = paused_flag;
            Serial.printf("[WEB] Telemetri islendi. (Duraklatma: %s)\n",
                          driver_history.is_paused ? "AKTIF" : "KAPALI");
        }
    } else {
        Serial.println("[MAIN] AI degerlendirmesi basarisiz oldu.");
    }

    sent_windows++;
    /* HTTPS cagrisi sirasinda biriken bayat paketleri temizle, yeni pencereyi sifirdan ac */
    uart_link_reset_window(true);
    last_window_ms = millis();
}