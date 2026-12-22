/**
 * @file    uart_protocol.h
 * @brief   Steer-by-Wire ortak UART protokol tanimlari (C99, donanimdan bagimsiz).
 *
 * Ortak Hat Ayarlari:
 *   - Baudrate : 115200 bps, 8N1
 *   - Topoloji : Kit 2 (Hub) <-> Kit 1 (USART3), Kit 2 <-> Kit 4 (UART5)
 *                (Kit 3 -> Kit 2 USART1 mevcut 4 byte yapisiyla korunur)
 *
 * Cerceve (Frame) Formati:
 *   [ 0xAA ] [ 0x55 ] [ MSG_ID ] [ LEN ] [ PAYLOAD (0..8 byte) ] [ FRAME_CS ]
 *   - FRAME_CS = MSG_ID ^ LEN ^ PAYLOAD[0] ^ ... ^ PAYLOAD[LEN-1]
 *   - Standart 8 byte payload icin toplam cerceve boyutu: 13 byte.
 *
 * Mesaj ID'leri:
 *   - 0x10 : Acil durum / sistem hata bayraklari (Kit 2 -> Kit 4 / Kit 1)
 *   - 0x20 : Direksiyon ve gaz komutu            (Kit 1 -> Kit 2)
 *   - 0x21 : Motor/tekerlek geri bildirimi       (Kit 2 -> Kit 4 / Kit 1)
 *   - 0x30 : Ek telemetri verileri               (Kit 2 -> Kit 4)
 *   - 0x40 : AI geri bildirimi (ilerisi icin)    (Kit 4 -> Kit 2)
 */
#ifndef ORTAK_UART_PROTOCOL_H
#define ORTAK_UART_PROTOCOL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ */
/* Ortak Sabitler                                                     */
/* ------------------------------------------------------------------ */
#define SBW_UART_BAUDRATE_BPS       115200U
#define SBW_UART_SYNC1              0xAAU
#define SBW_UART_SYNC2              0x55U

#define SBW_STD_PAYLOAD_LEN         8U
#define SBW_UART_MAX_PAYLOAD        8U
#define SBW_UART_OVERHEAD_LEN       5U  /* SYNC1 + SYNC2 + ID + LEN + FRAME_CS */
#define SBW_UART_MAX_FRAME_LEN      (SBW_UART_OVERHEAD_LEN + SBW_UART_MAX_PAYLOAD)

/* Dugum Kimlikleri */
#define SBW_NODE_KIT1_STEERING      1U
#define SBW_NODE_KIT2_DRIVE         2U
#define SBW_NODE_KIT3_SENSOR        3U
#define SBW_NODE_KIT4_DISPLAY       4U

/* UART Mesaj ID Tanimlari */
#define UART_MSG_SAFETY             0x10U  /* eski CAN 0x010 */
#define UART_MSG_STEER_CMD          0x20U  /* eski CAN 0x100 */
#define UART_MSG_DRIVE_FB           0x21U  /* eski CAN 0x110 */
#define UART_MSG_TELEMETRY          0x30U  /* eski CAN 0x300 */
#define UART_MSG_AI_FEEDBACK        0x40U  /* Kit 4 -> Kit 2 (ileride) */

/* ------------------------------------------------------------------ */
/* Bayrak ve Enum Tanimlari (can_protocol.h ile birebir uyumlu)       */
/* ------------------------------------------------------------------ */
typedef enum
{
    SBW_DIR_STOP    = 0U,
    SBW_DIR_FORWARD = 1U,
    SBW_DIR_REVERSE = 2U,
    SBW_DIR_BRAKE   = 3U
} SbwDirection_t;

typedef enum
{
    SBW_SYS_NORMAL   = 0U,
    SBW_SYS_ESTOP    = 1U,
    SBW_SYS_FAILSAFE = 2U
} SbwSysStatus_t;

/* UART_MSG_SAFETY (0x10) fault_flags bitleri */
#define SBW_FAULT_SENSOR_TIMEOUT    (1U << 0)
#define SBW_FAULT_COMM_TIMEOUT      (1U << 1)
#define SBW_FAULT_STEER_SENSOR      (1U << 2)
#define SBW_FAULT_ACTUATOR          (1U << 3)
#define SBW_FAULT_BUS_WARN          (1U << 4)

/* UART_MSG_STEER_CMD (0x20) flags bitleri */
#define SBW_CMD_FLAG_BTN_ZERO       (1U << 0)
#define SBW_CMD_FLAG_STEER_LIMIT    (1U << 1)
#define SBW_CMD_FLAG_SENSOR_FAULT   (1U << 2)

/* UART_MSG_TELEMETRY (0x30) status_flags bitleri */
#define SBW_TLM_FLAG_ESTOP          (1U << 0)
#define SBW_TLM_FLAG_FAILSAFE       (1U << 1)
#define SBW_TLM_FLAG_FOLLOW_WARN    (1U << 2)
#define SBW_TLM_FLAG_AI_ACTIVE      (1U << 3)

/* ------------------------------------------------------------------ */
/* Veri Yapilari                                                      */
/* ------------------------------------------------------------------ */

/* 0x10: Acil Durum ve Sistem Hata Paketi (8 byte payload) */
typedef struct
{
    uint8_t emergency_stop;     /* 0: Normal, 1: Acil Fren              */
    uint8_t fault_flags;        /* SBW_FAULT_* bit maskesi              */
    uint8_t obstacle_dist_cm;   /* 0..255 cm                            */
    uint8_t source_node;        /* SBW_NODE_KIT*                        */
    uint8_t alive_counter;      /* 0..255 artan sayac                   */
} SbwSafetyMsg_t;

/* 0x20: Direksiyon ve Gaz Komut Paketi (8 byte payload) */
typedef struct
{
    int16_t  steer_angle_x10;   /* 0.1 deg/bit, -1800..+1800 (+ = sag)  */
    uint16_t throttle_permille; /* 0..1000 (%0.0 - %100.0)              */
    uint8_t  direction;         /* SbwDirection_t (0..2)                */
    uint8_t  flags;             /* SBW_CMD_FLAG_* bit maskesi           */
    uint8_t  alive_counter;     /* 0..255 artan sayac                   */
} SbwSteerCmdMsg_t;

/* 0x21: Motor ve Tekerlek Geri Bildirim Paketi (8 byte payload) */
typedef struct
{
    int16_t wheel_angle_x10;    /* 0.1 deg/bit, -450..+450 (+ = sag)    */
    uint8_t applied_speed_pct;  /* 0..50 % uygulanan motor PWM          */
    uint8_t left_servo_deg;     /* 0..180 deg                           */
    uint8_t right_servo_deg;    /* 0..180 deg                           */
    uint8_t sys_status;         /* SbwSysStatus_t                       */
    uint8_t alive_counter;      /* 0..255 artan sayac                   */
} SbwDriveFbMsg_t;

/* 0x30: Ek Telemetri Paketi (8 byte payload) */
typedef struct
{
    uint8_t speed_kmh;          /* 0..160 km/h olceklenmis hiz          */
    uint8_t obstacle_dist_cm;   /* 0..255 cm                            */
    uint8_t motor_direction;    /* SbwDirection_t                       */
    uint8_t status_flags;       /* SBW_TLM_FLAG_* bit maskesi           */
    uint8_t alive_counter;      /* 0..255 artan sayac                   */
} SbwTelemetryMsg_t;

/* 0x40: AI Geri Bildirim Paketi (8 byte payload, ilerisi icin) */
typedef struct
{
    uint8_t ai_profile;         /* 0: Normal, 1: Defensive, 2: Fatigued, 3: Eco */
    uint8_t throttle_cap_pct;   /* 0..100 izin verilen maks gaz yuzdesi */
    uint8_t ai_warning;         /* Uyari kodu                           */
    uint8_t alive_counter;      /* 0..255 artan sayac                   */
} SbwAiFeedbackMsg_t;

/* ------------------------------------------------------------------ */
/* Yardimci Fonksiyonlar (Payload Checksum & Hiz Olcekleme)           */
/* ------------------------------------------------------------------ */

static inline uint8_t SbwProto_CalcChecksum(const uint8_t data[8])
{
    uint8_t cs = 0U;
    for (uint8_t i = 0U; i < 7U; i++) {
        cs ^= data[i];
    }
    return cs;
}

static inline uint8_t SbwProto_SpeedPctToKmh(uint8_t applied_speed_pct)
{
    if (applied_speed_pct >= 50U) {
        return 160U;
    }
    return (uint8_t)(((uint16_t)applied_speed_pct * 160U + 25U) / 50U);
}

/* ------------------------------------------------------------------ */
/* Payload Serialize / Deserialize (Little-Endian, 8 byte)            */
/* ------------------------------------------------------------------ */

static inline void SbwProto_PackSafety(const SbwSafetyMsg_t *msg, uint8_t out[8])
{
    out[0] = msg->emergency_stop;
    out[1] = msg->fault_flags;
    out[2] = msg->obstacle_dist_cm;
    out[3] = msg->source_node;
    out[4] = 0U;
    out[5] = 0U;
    out[6] = msg->alive_counter;
    out[7] = SbwProto_CalcChecksum(out);
}

static inline uint8_t SbwProto_UnpackSafety(const uint8_t in[8], uint8_t len, SbwSafetyMsg_t *msg)
{
    if (len != SBW_STD_PAYLOAD_LEN)         { return 0U; }
    if (SbwProto_CalcChecksum(in) != in[7]) { return 0U; }

    msg->emergency_stop   = in[0];
    msg->fault_flags      = in[1];
    msg->obstacle_dist_cm = in[2];
    msg->source_node      = in[3];
    msg->alive_counter    = in[6];
    return 1U;
}

static inline void SbwProto_PackSteerCmd(const SbwSteerCmdMsg_t *msg, uint8_t out[8])
{
    uint16_t raw_angle = (uint16_t)msg->steer_angle_x10;
    out[0] = (uint8_t)(raw_angle & 0xFFU);
    out[1] = (uint8_t)((raw_angle >> 8) & 0xFFU);
    out[2] = (uint8_t)(msg->throttle_permille & 0xFFU);
    out[3] = (uint8_t)((msg->throttle_permille >> 8) & 0xFFU);
    out[4] = msg->direction;
    out[5] = msg->flags;
    out[6] = msg->alive_counter;
    out[7] = SbwProto_CalcChecksum(out);
}

static inline uint8_t SbwProto_UnpackSteerCmd(const uint8_t in[8], uint8_t len, SbwSteerCmdMsg_t *msg)
{
    if (len != SBW_STD_PAYLOAD_LEN)         { return 0U; }
    if (SbwProto_CalcChecksum(in) != in[7]) { return 0U; }

    msg->steer_angle_x10   = (int16_t)((uint16_t)in[0] | ((uint16_t)in[1] << 8));
    msg->throttle_permille = (uint16_t)((uint16_t)in[2] | ((uint16_t)in[3] << 8));
    msg->direction         = in[4];
    msg->flags             = in[5];
    msg->alive_counter     = in[6];
    return 1U;
}

static inline void SbwProto_PackDriveFb(const SbwDriveFbMsg_t *msg, uint8_t out[8])
{
    uint16_t raw_wheel = (uint16_t)msg->wheel_angle_x10;
    out[0] = (uint8_t)(raw_wheel & 0xFFU);
    out[1] = (uint8_t)((raw_wheel >> 8) & 0xFFU);
    out[2] = msg->applied_speed_pct;
    out[3] = msg->left_servo_deg;
    out[4] = msg->right_servo_deg;
    out[5] = msg->sys_status;
    out[6] = msg->alive_counter;
    out[7] = SbwProto_CalcChecksum(out);
}

static inline uint8_t SbwProto_UnpackDriveFb(const uint8_t in[8], uint8_t len, SbwDriveFbMsg_t *msg)
{
    if (len != SBW_STD_PAYLOAD_LEN)         { return 0U; }
    if (SbwProto_CalcChecksum(in) != in[7]) { return 0U; }

    msg->wheel_angle_x10   = (int16_t)((uint16_t)in[0] | ((uint16_t)in[1] << 8));
    msg->applied_speed_pct = in[2];
    msg->left_servo_deg    = in[3];
    msg->right_servo_deg   = in[4];
    msg->sys_status        = in[5];
    msg->alive_counter     = in[6];
    return 1U;
}

static inline void SbwProto_PackTelemetry(const SbwTelemetryMsg_t *msg, uint8_t out[8])
{
    out[0] = msg->speed_kmh;
    out[1] = msg->obstacle_dist_cm;
    out[2] = msg->motor_direction;
    out[3] = msg->status_flags;
    out[4] = 0U;
    out[5] = 0U;
    out[6] = msg->alive_counter;
    out[7] = SbwProto_CalcChecksum(out);
}

static inline uint8_t SbwProto_UnpackTelemetry(const uint8_t in[8], uint8_t len, SbwTelemetryMsg_t *msg)
{
    if (len != SBW_STD_PAYLOAD_LEN)         { return 0U; }
    if (SbwProto_CalcChecksum(in) != in[7]) { return 0U; }

    msg->speed_kmh        = in[0];
    msg->obstacle_dist_cm = in[1];
    msg->motor_direction  = in[2];
    msg->status_flags     = in[3];
    msg->alive_counter    = in[6];
    return 1U;
}

static inline void SbwProto_PackAiFeedback(const SbwAiFeedbackMsg_t *msg, uint8_t out[8])
{
    out[0] = msg->ai_profile;
    out[1] = msg->throttle_cap_pct;
    out[2] = msg->ai_warning;
    out[3] = 0U;
    out[4] = 0U;
    out[5] = 0U;
    out[6] = msg->alive_counter;
    out[7] = SbwProto_CalcChecksum(out);
}

static inline uint8_t SbwProto_UnpackAiFeedback(const uint8_t in[8], uint8_t len, SbwAiFeedbackMsg_t *msg)
{
    if (len != SBW_STD_PAYLOAD_LEN)         { return 0U; }
    if (SbwProto_CalcChecksum(in) != in[7]) { return 0U; }

    msg->ai_profile       = in[0];
    msg->throttle_cap_pct = in[1];
    msg->ai_warning       = in[2];
    msg->alive_counter    = in[6];
    return 1U;
}

/* ------------------------------------------------------------------ */
/* UART Cerceveleme (Frame Pack) ve Non-Blocking Parser State Machine */
/* ------------------------------------------------------------------ */

typedef enum
{
    SBW_UART_WAIT_SYNC1 = 0U,
    SBW_UART_WAIT_SYNC2,
    SBW_UART_READ_ID,
    SBW_UART_READ_LEN,
    SBW_UART_READ_PAYLOAD,
    SBW_UART_READ_CHECKSUM
} SbwUartParserState_t;

typedef struct
{
    SbwUartParserState_t state;
    uint8_t msg_id;
    uint8_t len;
    uint8_t idx;
    uint8_t checksum;
    uint8_t buf[SBW_UART_MAX_PAYLOAD];
} SbwUartParser_t;

static inline void SbwUart_ParserInit(SbwUartParser_t *p)
{
    p->state    = SBW_UART_WAIT_SYNC1;
    p->msg_id   = 0U;
    p->len      = 0U;
    p->idx      = 0U;
    p->checksum = 0U;
}

/**
 * @brief Payload'i UART cercevesine sarar.
 * @return Toplam cerceve uzunlugu (hata halinde 0).
 */
static inline uint8_t SbwUart_PackFrame(uint8_t msg_id,
                                        const uint8_t *payload,
                                        uint8_t len,
                                        uint8_t *out_frame)
{
    if (len > SBW_UART_MAX_PAYLOAD) {
        return 0U;
    }

    uint8_t cs = (uint8_t)(msg_id ^ len);
    out_frame[0] = SBW_UART_SYNC1;
    out_frame[1] = SBW_UART_SYNC2;
    out_frame[2] = msg_id;
    out_frame[3] = len;

    for (uint8_t i = 0U; i < len; i++) {
        out_frame[4U + i] = payload[i];
        cs ^= payload[i];
    }

    out_frame[4U + len] = cs;
    return (uint8_t)(SBW_UART_OVERHEAD_LEN + len);
}

/**
 * @brief Byte-byte gelen UART verisini ayristirir (RX interrupt icinde cagrilabilir).
 * @return Gecerli ve checksum'i dogru paket tamamlandiginda 1, aksi halde 0.
 */
static inline uint8_t SbwUart_FeedByte(SbwUartParser_t *p,
                                       uint8_t byte,
                                       uint8_t *out_id,
                                       uint8_t *out_payload,
                                       uint8_t *out_len)
{
    switch (p->state) {
        case SBW_UART_WAIT_SYNC1:
            if (byte == SBW_UART_SYNC1) {
                p->state = SBW_UART_WAIT_SYNC2;
            }
            break;

        case SBW_UART_WAIT_SYNC2:
            if (byte == SBW_UART_SYNC2) {
                p->state = SBW_UART_READ_ID;
            } else if (byte != SBW_UART_SYNC1) {
                p->state = SBW_UART_WAIT_SYNC1;
            }
            break;

        case SBW_UART_READ_ID:
            p->msg_id   = byte;
            p->checksum = byte;
            p->state    = SBW_UART_READ_LEN;
            break;

        case SBW_UART_READ_LEN:
            if (byte > SBW_UART_MAX_PAYLOAD) {
                p->state = SBW_UART_WAIT_SYNC1;
            } else {
                p->len       = byte;
                p->idx       = 0U;
                p->checksum ^= byte;
                p->state     = (byte == 0U) ? SBW_UART_READ_CHECKSUM : SBW_UART_READ_PAYLOAD;
            }
            break;

        case SBW_UART_READ_PAYLOAD:
            p->buf[p->idx++] = byte;
            p->checksum ^= byte;
            if (p->idx >= p->len) {
                p->state = SBW_UART_READ_CHECKSUM;
            }
            break;

        case SBW_UART_READ_CHECKSUM:
            p->state = SBW_UART_WAIT_SYNC1;
            if (byte == p->checksum) {
                *out_id  = p->msg_id;
                *out_len = p->len;
                for (uint8_t i = 0U; i < p->len; i++) {
                    out_payload[i] = p->buf[i];
                }
                return 1U;
            }
            break;

        default:
            p->state = SBW_UART_WAIT_SYNC1;
            break;
    }

    return 0U;
}

#ifdef __cplusplus
}
#endif

#endif /* ORTAK_UART_PROTOCOL_H */