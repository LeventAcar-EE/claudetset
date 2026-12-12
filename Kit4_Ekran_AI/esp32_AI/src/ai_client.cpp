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

#define GEMINI_DECISION_URL   "https://generativelanguage.googleapis.com/v1beta/decisions"
#define CONFIDENCE_THRESHOLD  0.70f
#define WARN_PROB_THRESHOLD   0.80f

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

static String aiClient_SetPrompt(const TelemetrySummary_t *telemetry, const DriverHistory_t *history)
{
    char input_buf[280];

    DrivingProfile_t dom_prof = (history != NULL) ? history->dominant_profile : Profile_Normal;
    uint8_t trust_score       = (history != NULL) ? history->overall_trust_score : 80;
    uint8_t brake_score       = (history != NULL) ? history->brake_score : 80;
    uint8_t lane_score        = (history != NULL) ? history->lane_score : 80;
    uint16_t total_win        = (history != NULL) ? history->total_windows : 0;

    snprintf(input_buf, sizeof(input_buf),
             "[HISTORY: Dominant=%s, Trust=%u/100, BrakeScore=%u/100, LaneScore=%u/100, Windows=%u] | "
             "[LIVE 5s: AvgSpeed=%u km/h, MaxSpeed=%u km/h, HardBrakes=%u, RapidAccel=%u, FollowingViolation=%u%%, SteeringVar=%u]",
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
    doc["model"] = "gemini-decision-1";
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

bool ai_client_evaluate(const TelemetrySummary_t *telemetry, const DriverHistory_t *history, AIDecision_t *out_decision)
{
    if (telemetry == NULL || out_decision == NULL) {
        return false;
    }

    // Guvenli varsayilan baslangic
    out_decision->profile     = Profile_Normal;
    out_decision->confidence  = 0.0f;
    out_decision->warn_driver = false;
    out_decision->is_valid    = false;

    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("[AI] WiFi baglantisi yok.");
        return false;
    }

    String payload = aiClient_SetPrompt(telemetry, history);

    WiFiClientSecure client;
    client.setInsecure();

    HTTPClient http;
    if (!http.begin(client, GEMINI_DECISION_URL)) {
        Serial.println("[AI] HTTP baslatilamadi.");
        return false;
    }

    http.addHeader("Content-Type", "application/json");
    http.addHeader("x-goog-api-key", GEMINI_API_KEY);
    http.setTimeout(5000);

    int http_code = http.POST(payload);
    if (http_code != 200) {
        Serial.printf("[AI] HTTP Hatasi: %d\n", http_code);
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
        Serial.printf("[AI] JSON Ayristirma Hatasi: %s\n", err.c_str());
        return false;
    }

    const char *choice = res_doc["answers"]["driving_profile"]["choice"] | "NORMAL";
    float conf         = res_doc["answers"]["driving_profile"]["confidence"] | 0.0f;
    float warn_prob    = res_doc["answers"]["warn_driver"]["noul"] | 0.0f;

    DrivingProfile_t selected = aiClient_ParseProfile(choice);

    // Deterministik guvenlik siniri: Model kararsizsa NORMAL modda kal
    if (conf < CONFIDENCE_THRESHOLD) {
        selected = Profile_Normal;
    }

    out_decision->profile     = selected;
    out_decision->confidence  = conf;
    out_decision->warn_driver = (warn_prob >= WARN_PROB_THRESHOLD);
    out_decision->is_valid    = true;

    return true;
}