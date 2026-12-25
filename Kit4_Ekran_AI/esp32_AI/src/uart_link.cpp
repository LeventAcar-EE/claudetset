//
// Created by Muhammed Enes Deger on 22.12.2026.
//
#include "uart_link.h"
#include <Arduino.h>

typedef struct
{
    uint32_t speed_samples;
    uint32_t speed_sum;
    uint8_t  max_speed;

    bool     has_prev_speed;
    uint8_t  prev_speed;
    uint8_t  prev_estop;
    uint8_t  brake_cooldown;
    uint8_t  accel_cooldown;
    uint16_t hard_brakes;
    uint16_t rapid_accel;
    uint32_t follow_violation_cnt;

    /* Direksiyon acisi varyansi icin Welford durumu */
    uint32_t steer_samples;
    double   steer_mean;
    double   steer_m2;
} TelemetryAgg_t;

static SbwUartParser_t s_parser;
static TelemetryAgg_t  s_agg;
static UartLinkStats_t s_stats;
static uint8_t         s_tx_alive = 0U;

static void agg_add_steer(float angle_deg)
{
    s_agg.steer_samples++;
    s_stats.steer_samples++;
    double delta  = (double)angle_deg - s_agg.steer_mean;
    s_agg.steer_mean += delta / (double)s_agg.steer_samples;
    double delta2 = (double)angle_deg - s_agg.steer_mean;
    s_agg.steer_m2 += delta * delta2;
}

static void agg_add_telemetry(const SbwTelemetryMsg_t *tlm)
{
    uint8_t spd   = tlm->speed_kmh; /* [REVIEW] deger m/dk (0..133) */
    uint8_t estop = ((tlm->status_flags & SBW_TLM_FLAG_ESTOP) != 0U) ? 1U : 0U;

    s_agg.speed_samples++;
    s_stats.speed_samples++;
    s_agg.speed_sum += spd;
    if (spd > s_agg.max_speed) {
        s_agg.max_speed = spd;
    }

    if (s_agg.brake_cooldown > 0U) { s_agg.brake_cooldown--; }
    if (s_agg.accel_cooldown > 0U) { s_agg.accel_cooldown--; }

    if (s_agg.has_prev_speed) {
        int16_t delta = (int16_t)spd - (int16_t)s_agg.prev_speed;
        bool estop_edge = (estop != 0U && s_agg.prev_estop == 0U);

        if ((delta <= -HARD_BRAKE_DELTA_MPM || estop_edge) && s_agg.brake_cooldown == 0U) {
            s_agg.hard_brakes++;
            s_agg.brake_cooldown = EVENT_COOLDOWN_SAMPLES;
        }
        if (delta >= RAPID_ACCEL_DELTA_MPM && s_agg.accel_cooldown == 0U) {
            s_agg.rapid_accel++;
            s_agg.accel_cooldown = EVENT_COOLDOWN_SAMPLES;
        }
    }

    s_agg.prev_speed     = spd;
    s_agg.prev_estop     = estop;
    s_agg.has_prev_speed = true;

    bool close_dist = (tlm->obstacle_dist_cm > 0U && tlm->obstacle_dist_cm < FOLLOW_WARN_DIST_CM);
    bool warn_flag  = ((tlm->status_flags & SBW_TLM_FLAG_FOLLOW_WARN) != 0U);
    if (close_dist || warn_flag) {
        s_agg.follow_violation_cnt++;
    }
}

static void handle_frame(uint8_t msg_id, const uint8_t *payload, uint8_t len)
{
    switch (msg_id) {
        case UART_MSG_STEER_CMD: {
            SbwSteerCmdMsg_t cmd;
            if (SbwProto_UnpackSteerCmd(payload, len, &cmd)) {
                float angle_deg = (float)cmd.steer_angle_x10 / 10.0f;
                agg_add_steer(angle_deg);
                s_stats.rx_frames++;
            }
            break;
        }

        case UART_MSG_TELEMETRY: {
            SbwTelemetryMsg_t tlm;
            if (SbwProto_UnpackTelemetry(payload, len, &tlm)) {
                agg_add_telemetry(&tlm);
                s_stats.rx_frames++;
            }
            break;
        }

        case UART_MSG_DRIVE_FB:
            s_stats.rx_frames++;
            break;

        default:
            break;
    }
}

void uart_link_init(void)
{
    SbwUart_ParserInit(&s_parser);
    uart_link_reset_window(false);
    memset(&s_stats, 0, sizeof(s_stats));

    Serial2.setRxBufferSize(ESP_UART_RX_BUF_SIZE);
    Serial2.begin(SBW_UART_BAUDRATE_BPS, SERIAL_8N1, ESP_UART_RX_PIN, ESP_UART_TX_PIN);
}

void uart_link_poll(void)
{
    uint8_t msg_id  = 0U;
    uint8_t msg_len = 0U;
    uint8_t payload[SBW_UART_MAX_PAYLOAD];

    while (Serial2.available() > 0) {
        uint8_t b = (uint8_t)Serial2.read();
        s_stats.rx_bytes++;

        if (SbwUart_FeedByte(&s_parser, b, &msg_id, payload, &msg_len)) {
            handle_frame(msg_id, payload, msg_len);
        }
    }
}

bool uart_link_build_summary(TelemetrySummary_t *out_summary)
{
    if (out_summary == NULL || s_agg.speed_samples == 0U) {
        return false;
    }

    uint32_t avg = (s_agg.speed_sum + (s_agg.speed_samples / 2U)) / s_agg.speed_samples;
    out_summary->avg_speed = (avg > 255U) ? 255U : (uint8_t)avg;
    out_summary->max_speed = s_agg.max_speed;
    out_summary->hard_brakes = (s_agg.hard_brakes > 255U) ? 255U : (uint8_t)s_agg.hard_brakes;
    out_summary->rapid_accel = (s_agg.rapid_accel > 255U) ? 255U : (uint8_t)s_agg.rapid_accel;

    uint32_t follow_pct = (s_agg.follow_violation_cnt * 100U) / s_agg.speed_samples;
    out_summary->following_violation = (follow_pct > 100U) ? 100U : (uint8_t)follow_pct;

    double var = 0.0;
    if (s_agg.steer_samples > 1U) {
        var = s_agg.steer_m2 / (double)(s_agg.steer_samples - 1U);
    }
    if (var < 0.0)   { var = 0.0; }
    if (var > 255.0) { var = 255.0; }
    out_summary->steering_variance = (uint8_t)(var + 0.5);

    return true;
}

void uart_link_reset_window(bool flush_rx)
{
    memset(&s_agg, 0, sizeof(s_agg));
    if (flush_rx) {
        while (Serial2.available() > 0) {
            (void)Serial2.read();
        }
        SbwUart_ParserInit(&s_parser);
    }
}

void uart_link_send_ai_feedback(const AIDecision_t *decision, bool is_paused)
{
    if (decision == NULL) {
        return;
    }

    uint8_t cap = 100U;
    switch (decision->profile) {
        case Profile_Defensive:    cap = 70U;  break;
        case Profile_FatiguedSafe: cap = 60U;  break;
        case Profile_EcoSmooth:    cap = 80U;  break;
        case Profile_Normal:
        default:                   cap = 100U; break;
    }

    uint8_t warn_bits = 0U;
    if (decision->warn_driver) { warn_bits |= AI_WARN_BIT_DRIVER; }
    if (is_paused)             { warn_bits |= AI_WARN_BIT_PAUSED; }
    if (decision->is_valid)    { warn_bits |= AI_WARN_BIT_VALID;  }

    SbwAiFeedbackMsg_t fb = {0};
    fb.ai_profile       = (uint8_t)decision->profile;
    fb.throttle_cap_pct = cap;
    fb.ai_warning       = warn_bits;
    fb.alive_counter    = s_tx_alive++;

    uint8_t payload[SBW_STD_PAYLOAD_LEN];
    uint8_t frame[SBW_UART_MAX_FRAME_LEN];
    SbwProto_PackAiFeedback(&fb, payload);
    uint8_t frame_len = SbwUart_PackFrame(UART_MSG_AI_FEEDBACK, payload, SBW_STD_PAYLOAD_LEN, frame);
    if (frame_len > 0U) {
        Serial2.write(frame, frame_len);
        s_stats.tx_frames++;
    }
}

void uart_link_get_stats(UartLinkStats_t *out_stats)
{
    if (out_stats != NULL) {
        *out_stats = s_stats;
    }
}