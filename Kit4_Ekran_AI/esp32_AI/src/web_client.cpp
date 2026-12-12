//
// Created by Muhammed Enes Deger on 11.12.2026.
//

#include "web_client.h"
#include "secrets.h"
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>

static void webClient_SetDefaults(DriverHistory_t *history)
{
    history->dominant_profile    = Profile_Normal;
    history->overall_trust_score = 80;
    history->brake_score         = 80;
    history->lane_score          = 80;
    history->total_windows       = 0;
    history->is_loaded           = false;
    history->is_paused           = false;
}

bool web_client_fetch_baseline(DriverHistory_t *out_history)
{
    if (out_history == NULL) {
        return false;
    }

    webClient_SetDefaults(out_history);

    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("[WEB] WiFi yok, varsayilan surucu profili yuklendi.");
        return false;
    }

    WiFiClientSecure client;
    client.setInsecure();

    HTTPClient http;
    if (!http.begin(client, WEB_BASELINE_URL)) {
        Serial.println("[WEB] Baseline baglantisi baslatilamadi.");
        return false;
    }

    http.addHeader("X-Api-Key", WEB_API_KEY);
    http.setTimeout(5000);

    int http_code = http.GET();
    if (http_code != 200) {
        Serial.printf("[WEB] Baseline GET Hatasi: %d\n", http_code);
        http.end();
        return false;
    }

    String response = http.getString();
    http.end();

    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, response);
    if (err) {
        Serial.printf("[WEB] Baseline JSON Hatasi: %s\n", err.c_str());
        return false;
    }

    int prof_id = doc["dominantProfile"] | 0;
    if (prof_id < 0 || prof_id > 3) {
        prof_id = 0;
    }

    out_history->dominant_profile    = (DrivingProfile_t)prof_id;
    out_history->overall_trust_score = doc["overallTrustScore"] | 80;
    out_history->brake_score         = doc["brakeScore"] | 80;
    out_history->lane_score          = doc["laneScore"] | 80;
    out_history->total_windows       = doc["totalWindows"] | 0;
    out_history->is_loaded           = true;
    out_history->is_paused           = doc["isPaused"] | false;

    return true;
}

bool web_client_post_telemetry(const TelemetrySummary_t *telemetry, const AIDecision_t *decision, bool *out_is_paused)
{
    if (telemetry == NULL || decision == NULL || !decision->is_valid) {
        return false;
    }

    if (WiFi.status() != WL_CONNECTED) {
        return false;
    }

    JsonDocument doc;
    doc["avgSpeed"]           = telemetry->avg_speed;
    doc["maxSpeed"]           = telemetry->max_speed;
    doc["hardBrakes"]         = telemetry->hard_brakes;
    doc["rapidAccel"]         = telemetry->rapid_accel;
    doc["followingViolation"] = telemetry->following_violation;
    doc["steeringVariance"]   = telemetry->steering_variance;
    doc["selectedProfile"]    = (int)decision->profile;
    doc["confidence"]         = decision->confidence;
    doc["warnDriver"]         = decision->warn_driver;

    String payload;
    serializeJson(doc, payload);

    WiFiClientSecure client;
    client.setInsecure();

    HTTPClient http;
    if (!http.begin(client, WEB_TELEMETRY_URL)) {
        return false;
    }

    http.addHeader("Content-Type", "application/json");
    http.addHeader("X-Api-Key", WEB_API_KEY);
    http.setTimeout(5000);

    int http_code = http.POST(payload);
    if (http_code != 200) {
        Serial.printf("[WEB] Telemetry POST Hatasi: %d\n", http_code);
        if (http_code > 0) {
            Serial.println(http.getString());
        }
        http.end();
        return false;
    }

    String response = http.getString();
    http.end();

    if (out_is_paused != NULL) {
        JsonDocument res_doc;
        if (!deserializeJson(res_doc, response)) {
            *out_is_paused = res_doc["isPaused"] | false;
        }
    }

    return true;
}