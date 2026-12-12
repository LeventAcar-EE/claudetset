//
// Created by Muhammed Enes Deger on 11.12.2026.
//

#ifndef ESP32_AI_WEB_CLIENT_H
#define ESP32_AI_WEB_CLIENT_H

#include <stdbool.h>
#include "ai_client.h"

bool web_client_fetch_baseline(DriverHistory_t *out_history);
bool web_client_post_telemetry(const TelemetrySummary_t *telemetry, const AIDecision_t *decision, bool *out_is_paused);

#endif // ESP32_AI_WEB_CLIENT_H