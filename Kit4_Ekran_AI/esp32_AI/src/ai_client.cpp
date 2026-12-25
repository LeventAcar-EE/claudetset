//
// Created by Muhammed Enes Deger on 9.12.2026.
//

#include "ai_client.h"
#include "secrets.h"

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <string.h>

#define GEMINI_DECISION_URL         "https://generativelanguage.googleapis.com/v1beta/decisions"
#define GEMINI_MODEL_PRIMARY        "gemini-decision-2"
#define GEMINI_MODEL_FALLBACK       "gemini-decision-1"

#define CONFIDENCE_THRESHOLD        0.70f
#define WARN_PROB_THRESHOLD         0.80f

#define PRIMARY_TIMEOUT_MS          3500U
#define FALLBACK_TIMEOUT_MS         4000U

/* Hata tipine gore Decision 2'yi gecici olarak atlama sureleri */
#define COOLDOWN_NETWORK_MS         30000UL   /* Timeout / baglanti hatasi: 30 sn */
#define COOLDOWN_RATE_OR_SERVER_MS  60000UL   /* HTTP 429 / 5xx: 60 sn            */
#define COOLDOWN_MODEL_ERR_MS       300000UL  /* HTTP 400/404 veya JSON hatasi: 5 dk */

static bool     s_primary_blocked     = false;
static uint32_t s_primary_fail_ms     = 0U;
static uint32_t s_primary_cooldown_ms = 0U;

const char* ai_client_profile_to_str(DrivingProfile_t profile)
{
    switch (profile) {
        case Profile_Defensive:    return "DEFENSIVE";
        case Profile_FatiguedSafe: return "FATIGUED_SAFE";
        case Profile_EcoSmooth:    return "ECO_SMOOTH";
        case Profile_Normal:
        default:                   return "NORMAL";
    }
}

static String aiClient_SetPrompt(const char *model_name,
                                 const TelemetrySummary_t *telemetry,
                                 const DriverHistory_t *history)
{
    char input_buf[360]; /* [REVIEW] 280 -> 360: m/dk aciklamasi icin */

    DrivingProfile_t dom_prof = (history != NULL) ? history->dominant_profile : Profile_Normal;
    uint8_t trust_score       = (history != NULL) ? history->overall_trust_score : 80;
    uint8_t brake_score       = (history != NULL) ? history->brake_score : 80;
    uint8_t lane_score        = (history != NULL) ? history->lane_score : 80;
    uint16_t total_win        = (history != NULL) ? history->total_windows : 0;

    snprintf(input_buf, sizeof(input_buf),
             "[HISTORY: Dominant=%s, Trust=%u/100, BrakeScore=%u/100, LaneScore=%u/100, Windows=%u] | "
             "[LIVE 5s: AvgSpeed=%u m/min, MaxSpeed=%u m/min (vehicle range 0-133 m/min = 0-8 km/h), HardBrakes=%u, RapidAccel=%u, FollowingViolation=%u%%, SteeringVar=%u]",
             ai_client_profile_to_str(dom_prof),
             trust_score,
             brake_score,
             lane_score,
             total_win,
             telemetry->avg_speed,
             telemetry->max_speed,
             telemetry->hard_brakes,
             telemetry->rapid_accel,
             telemetry->following_violation,
             telemetry->steering_variance);

    JsonDocument doc;
    doc["model"] = model_name;
    doc["input"] = input_buf;

    doc["questions"]["driving_profile"]["type"] = "choice";
    doc["questions"]["driving_profile"]["instructions"] =
        "Select the safest Steer-by-Wire driving profile by combining the driver's long-term history with the live 5-second telemetry.";
    doc["questions"]["driving_profile"]["criteria"]["NORMAL"] =
        "Smooth speed, low steering variance, no following distance violations, and solid trust history.";
    doc["questions"]["driving_profile"]["criteria"]["DEFENSIVE"] =
        "Aggressive driving or low trust/brake score: high speed, repeated hard braking, or frequent following distance violations.";
    doc["questions"]["driving_profile"]["criteria"]["FATIGUED_SAFE"] =
        "Drowsy or distracted driving: high steering oscillation variance or low lane score with steady speed.";
    doc["questions"]["driving_profile"]["criteria"]["ECO_SMOOTH"] =
        "Erratic throttle: frequent rapid accelerations without tailgating risk.";

    doc["questions"]["warn_driver"]["type"] = "noul";
    doc["questions"]["warn_driver"]["instructions"] =
        "Should the dashboard display an immediate safety warning to the driver?";

    String json_out;
    serializeJson(doc, json_out);
    return json_out;
}

static DrivingProfile_t aiClient_ParseProfile(const char *choice_str)
{
    if (choice_str == NULL) {
        return Profile_Normal;
    }
    if (strcmp(choice_str, "DEFENSIVE") == 0) {
        return Profile_Defensive;
    }
    if (strcmp(choice_str, "FATIGUED_SAFE") == 0) {
        return Profile_FatiguedSafe;
    }
    if (strcmp(choice_str, "ECO_SMOOTH") == 0) {
        return Profile_EcoSmooth;
    }
    return Profile_Normal;
}

static uint32_t aiClient_GetCooldownMs(int http_code)
{
    if (http_code == 429 || http_code >= 500) {
        return COOLDOWN_RATE_OR_SERVER_MS;
    }
    if (http_code == 400 || http_code == 404 || http_code == 200) {
        return COOLDOWN_MODEL_ERR_MS;
    }
    return COOLDOWN_NETWORK_MS;
}

static bool aiClient_CallModel(const char *model_name,
                               const TelemetrySummary_t *telemetry,
                               const DriverHistory_t *history,
                               uint16_t timeout_ms,
                               int *out_http_code,
                               AIDecision_t *out_decision)
{
    *out_http_code = -1;

    String payload = aiClient_SetPrompt(model_name, telemetry, history);

    WiFiClientSecure client;
    client.setInsecure();

    HTTPClient http;
    if (!http.begin(client, GEMINI_DECISION_URL)) {
        Serial.printf("[AI] %s icin HTTP baslatilamadi.\n", model_name);
        return false;
    }

    http.addHeader("Content-Type", "application/json");
    http.addHeader("x-goog-api-key", GEMINI_API_KEY);
    http.setTimeout(timeout_ms);

    int http_code = http.POST(payload);
    *out_http_code = http_code;

    if (http_code != 200) {
        Serial.printf("[AI] %s HTTP Hatasi: %d\n", model_name, http_code);
        if (http_code > 0) {
            Serial.println(http.getString());
        }
        http.end();
        return false;
    }

    String response = http.getString();
    http.end();

    JsonDocument res_doc;
    DeserializationError err = deserializeJson(res_doc, response);
    if (err) {
        Serial.printf("[AI] %s JSON Ayristirma Hatasi: %s\n", model_name, err.c_str());
        return false;
    }

    const char *choice = res_doc["answers"]["driving_profile"]["choice"];
    if (choice == NULL || choice[0] == '\0') {
        Serial.printf("[AI] %s yanitinda 'choice' alani bulunamadi.\n", model_name);
        return false;
    }

    float conf      = res_doc["answers"]["driving_profile"]["confidence"] | 0.0f;
    float warn_prob = res_doc["answers"]["warn_driver"]["noul"] | 0.0f;

    DrivingProfile_t selected = aiClient_ParseProfile(choice);

    /* Deterministik guvenlik siniri: Model kararsizsa NORMAL modda kal */
    if (conf < CONFIDENCE_THRESHOLD) {
        selected = Profile_Normal;
    }

    out_decision->profile     = selected;
    out_decision->confidence  = conf;
    out_decision->warn_driver = (warn_prob >= WARN_PROB_THRESHOLD);
    out_decision->is_valid    = true;

    return true;
}

bool ai_client_evaluate(const TelemetrySummary_t *telemetry,
                        const DriverHistory_t *history,
                        AIDecision_t *out_decision)
{
    if (telemetry == NULL || out_decision == NULL) {
        return false;
    }

    /* Guvenli varsayilan baslangic */
    out_decision->profile     = Profile_Normal;
    out_decision->confidence  = 0.0f;
    out_decision->warn_driver = false;
    out_decision->is_valid    = false;

    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("[AI] WiFi baglantisi yok.");
        return false;
    }

    bool try_primary = true;
    if (s_primary_blocked) {
        if ((uint32_t)(millis() - s_primary_fail_ms) < s_primary_cooldown_ms) {
            try_primary = false;
            Serial.printf("[AI] %s bekleme suresinde, dogrudan %s deneniyor.\n",
                          GEMINI_MODEL_PRIMARY, GEMINI_MODEL_FALLBACK);
        } else {
            s_primary_blocked = false;
        }
    }

    int http_code = 0;

    /* 1) Ana hedef: Decision 2 */
    if (try_primary) {
        if (aiClient_CallModel(GEMINI_MODEL_PRIMARY, telemetry, history,
                               PRIMARY_TIMEOUT_MS, &http_code, out_decision)) {
            s_primary_blocked = false;
            Serial.printf("[AI] Aktif model: %s\n", GEMINI_MODEL_PRIMARY);
            return true;
        }

        /* API anahtari/yetki hatasinda diger model de ayni hatayi verecektir */
        if (http_code == 401 || http_code == 403) {
            return false;
        }

        s_primary_cooldown_ms = aiClient_GetCooldownMs(http_code);
        s_primary_fail_ms     = millis();
        s_primary_blocked     = true;

        Serial.printf("[AI] %s basarisiz (kod: %d), %lu sn beklemeye alindi -> %s deneniyor.\n",
                      GEMINI_MODEL_PRIMARY,
                      http_code,
                      (unsigned long)(s_primary_cooldown_ms / 1000UL),
                      GEMINI_MODEL_FALLBACK);
    }

    /* 2) Yedek hedef: Decision 1 */
    if (aiClient_CallModel(GEMINI_MODEL_FALLBACK, telemetry, history,
                           FALLBACK_TIMEOUT_MS, &http_code, out_decision)) {
        Serial.printf("[AI] Aktif model: %s (fallback)\n", GEMINI_MODEL_FALLBACK);
        return true;
    }

    return false;
}