#include <Arduino.h>
#include <WiFi.h>
#include "secrets.h"
#include "ai_client.h"
#include "web_client.h"

#define TEST_WINDOW_INTERVAL_MS  5000
#define MAX_TEST_WINDOWS         6

TelemetrySummary_t telemetry_data = {0};
DriverHistory_t driver_history = {Profile_Normal, 80, 80, 80, 0, false, false};
AIDecision_t AI_Data              = {Profile_Normal, 0.0f, false, false};

static uint32_t last_window_ms = 0;
static uint8_t sent_windows    = 0;

// Grafikte degisimi gorebilmek icin 6 farkli surus senaryosu
static void load_simulated_telemetry(uint8_t step, TelemetrySummary_t *out)
{
    switch (step % 3) {
        case 0: // Normal / sakin surus
            out->avg_speed           = 68;
            out->max_speed           = 76;
            out->hard_brakes         = 0;
            out->rapid_accel         = 0;
            out->following_violation = 0;
            out->steering_variance   = 8;
            break;
        case 1: // Agresif / yakin takip surusu
            out->avg_speed           = 98;
            out->max_speed           = 122;
            out->hard_brakes         = 3;
            out->rapid_accel         = 4;
            out->following_violation = 60;
            out->steering_variance   = 22;
            break;
        case 2: // Yorgun / serit salinimli surus
            out->avg_speed           = 74;
            out->max_speed           = 80;
            out->hard_brakes         = 0;
            out->rapid_accel         = 1;
            out->following_violation = 5;
            out->steering_variance   = 65;
            break;
    }
}

void setup() {
    Serial.begin(115200);
    delay(1000);

    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    Serial.printf("Connecting to %s \n", WIFI_SSID);
    uint8_t attempts = 0;
    while (WiFi.status() != WL_CONNECTED)
    {
        delay(500);
        Serial.print(".");
        attempts++;
        if (attempts > 20)
        {
            Serial.println("\nCan't connect to WiFi");
            break;
        }
    }

    if (WiFi.status() == WL_CONNECTED)
    {
        Serial.println("\nWiFi connected");
        Serial.println(WiFi.localIP());

        // 1. Acilista web sunucudan uzun vadeli surucu karnesini cek
        Serial.println("[MAIN] Sunucudan surucu gecmisi cekiliyor...");
        if (web_client_fetch_baseline(&driver_history))
        {
            Serial.printf("[MAIN] Gecmis Yuklendi -> Baskin: %s | Guven: %u | Fren: %u | Serit: %u | Pencere: %u\n",
                          ai_client_profile_to_str(driver_history.dominant_profile),
                          driver_history.overall_trust_score,
                          driver_history.brake_score,
                          driver_history.lane_score,
                          driver_history.total_windows);
        }
        else
        {
            Serial.println("[MAIN] Sunucuya ulasilamadi, varsayilan profil (80 puan) ile devam ediliyor.");
        }
    }
}

void loop() {
    if (WiFi.status() != WL_CONNECTED) {
        return;
    }

    // Kota korumasi: Reset basina 6 pencere (30 sn) test verisi gonderip durur
    if (sent_windows >= MAX_TEST_WINDOWS) {
        return;
    }

    uint32_t now = millis();
    if (now - last_window_ms >= TEST_WINDOW_INTERVAL_MS)
    {
        last_window_ms = now;

        // Web panelinden akis durdurulduysa AI kotasi harcama, sadece durum kontrol et
        if (driver_history.is_paused)
        {
            Serial.println("[MAIN] Akis web panelinden duraklatildi. Devam komutu bekleniyor...");
            web_client_fetch_baseline(&driver_history);
            return;
        }

        load_simulated_telemetry(sent_windows, &telemetry_data);
        Serial.printf("\n[MAIN] Pencere #%u gonderiliyor (Hiz: %u km/h, Salinim: %u)...\n",
                      sent_windows + 1,
                      telemetry_data.avg_speed,
                      telemetry_data.steering_variance);

        if (ai_client_evaluate(&telemetry_data, &driver_history, &AI_Data))
        {
            Serial.printf("[AI] Profil: %s | Guven: %.2f | Uyari: %s\n",
                          ai_client_profile_to_str(AI_Data.profile),
                          AI_Data.confidence,
                          AI_Data.warn_driver ? "EVET" : "HAYIR");

            bool paused_flag = false;
            if (web_client_post_telemetry(&telemetry_data, &AI_Data, &paused_flag))
            {
                driver_history.is_paused = paused_flag;
                Serial.printf("[WEB] Telemetri islendi. (Duraklatma: %s)\n",
                              driver_history.is_paused ? "AKTIF" : "KAPALI");
            }
        }
        else
        {
            Serial.println("[MAIN] AI degerlendirmesi basarisiz oldu.");
        }

        sent_windows++;
    }
}