//
// Created by Muhammed Enes Deger on 9.12.2026.
//

#ifndef ESP32_AI_AI_CLIENT_H
#define ESP32_AI_AI_CLIENT_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
	Profile_Normal = 0,
	Profile_Defensive = 1,
	Profile_FatiguedSafe = 2,
	Profile_EcoSmooth = 3
} DrivingProfile_t;

typedef struct
{
	uint8_t avg_speed;
	uint8_t max_speed;
	uint8_t hard_brakes;
	uint8_t rapid_accel;
	uint8_t following_violation;
	uint8_t steering_variance;
} TelemetrySummary_t;

typedef struct
{
	DrivingProfile_t dominant_profile;
	uint8_t overall_trust_score;
	uint8_t brake_score;
	uint8_t lane_score;
	uint16_t total_windows;
	bool is_loaded;
	bool is_paused;
} DriverHistory_t;

typedef struct {
	DrivingProfile_t profile;
	float confidence;
	bool warn_driver;
	bool is_valid;
} AIDecision_t;

bool ai_client_evaluate(const TelemetrySummary_t *telemetry, const DriverHistory_t *history, AIDecision_t *out_decision);

const char* ai_client_profile_to_str(DrivingProfile_t profile);

#endif //ESP32_AI_AI_CLIENT_H