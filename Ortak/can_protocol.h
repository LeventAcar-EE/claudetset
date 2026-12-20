/**
 * @file    can_protocol.h
 * @brief   [REVIEW] YENI DOSYA - Steer-by-Wire ORTAK CAN protokolu (Kit1, Kit2, Kit4).
 *
 *  Bu dosya repoda yoktu ama Kit1, Kit2 ve Kit4 kodlari bunu include ediyordu.
 *  Kitlerin kullandigi tum isimler (struct alanlari, ID'ler, fonksiyonlar) koddan cikarilarak
 *  yeniden olusturuldu. Tek bir dosya oldugu icin butun kitler AYNI bayt duzenini kullanir.
 *
 *  Include yollari (degistirmeyin):
 *    Kit1, Kit2 : #include "../../../Ortak/can_protocol.h"
 *    Kit4       : #include "can_protocol.h"  (CMakeLists.txt -> ../../Ortak)
 *
 *  Hat: 500 kbit/s, 11-bit standart ID, tum mesajlar DLC = 8, cok baytli alanlar little-endian.
 *  Her mesajda:  Byte 6 = alive counter (0..255, her gonderimde +1, donmus/kayip paketi yakalar)
 *                Byte 7 = checksum = Byte 0..6 XOR
 *
 *  NOT: Ortak PDF'teki eski ID tablosu (0x010 / 0x020 / 0x030) gecerli degil; kod bu dosyayi kullanir.
 *
 *  +-------+-------------------+-------------------+---------+
 *  |  ID   | Mesaj             | Gonderen -> Alici | Periyot |
 *  +-------+-------------------+-------------------+---------+
 *  | 0x010 | SAFETY_EMERGENCY  | Kit2 (Kit3 koprusu) -> Kit1, Kit4 | ~40 ms (Kit3 UART geldikce) |
 *  | 0x100 | STEER_CMD         | Kit1 -> Kit2, Kit4               | 10 ms  |
 *  | 0x110 | DRIVE_FB          | Kit2 -> Kit1, Kit4               | 50 ms  |
 *  | 0x300 | TELEMETRY_EXT     | Kit2 -> Kit4                     | 100 ms |
 *  +-------+-------------------+-------------------+---------+
 *  Dusuk ID = yuksek oncelik: acil fren mesaji hatta her zaman once gecer.
 */
#ifndef SBW_CAN_PROTOCOL_H
#define SBW_CAN_PROTOCOL_H

#include <stdint.h>

/* =============================== Genel =============================== */
#define CAN_ID_SAFETY_EMERGENCY   0x010U
#define CAN_ID_STEER_CMD          0x100U
#define CAN_ID_DRIVE_FB           0x110U
#define CAN_ID_TELEMETRY_EXT      0x300U

#define SBW_CAN_DLC_STD           8U

/* Dugum numaralari (SAFETY.source_node) */
#define SBW_NODE_KIT1_STEER       1U
#define SBW_NODE_KIT2_ACTUATOR    2U
#define SBW_NODE_KIT3_SENSOR      3U
#define SBW_NODE_KIT4_DISPLAY     4U

/* Motor yonu (Kit2'deki MotorState_t ile ayni degerler) */
#define SBW_DIR_STOP              0U
#define SBW_DIR_FORWARD           1U
#define SBW_DIR_REVERSE           2U

/* Kit2 sistem durumu (DRIVE_FB.sys_status) */
#define SBW_SYS_NORMAL            0U
#define SBW_SYS_ESTOP             1U
#define SBW_SYS_FAILSAFE          2U

/* STEER_CMD.flags */
#define SBW_CMD_FLAG_BTN_ZERO     (1U << 0)   /* enkoder butonu basili (merkezleme) */
#define SBW_CMD_FLAG_STEER_LIMIT  (1U << 1)   /* simit acisi sinirda kirpildi      */
#define SBW_CMD_FLAG_SENSOR_FAULT (1U << 2)   /* Kit1 sensor init hatasi           */

/* SAFETY.fault_flags */
#define SBW_FAULT_SENSOR          (1U << 0)   /* mesafe sensoru hatasi             */
#define SBW_FAULT_ACTUATOR        (1U << 1)   /* acil fren aktuatore uygulandi     */
#define SBW_FAULT_COMM            (1U << 2)   /* haberlesme zaman asimi            */

/* TELEMETRY_EXT.status_flags */
#define SBW_TLM_FLAG_ESTOP        (1U << 0)
#define SBW_TLM_FLAG_FAILSAFE     (1U << 1)

/* Hiz donusumu: Kit2 motora 0..%50 guc uygular (applied_speed_pct). Gercek olcek araca gore AYARLANIR. */
#define SBW_SPEED_KMH_AT_50PCT    10U         /* %50 uygulanan guc ~ 10 km/h (model arac) */

/* ============================ Mesaj yapilari ============================ */

/* 0x100 STEER_CMD (Kit1 -> Kit2, Kit4)
 *  B0-1 steer_angle_x10 int16 (0.1 derece, + = sag) | B2-3 throttle_permille uint16 (0..1000)
 *  B4 direction | B5 flags | B6 counter | B7 checksum */
typedef struct {
    int16_t  steer_angle_x10;
    uint16_t throttle_permille;
    uint8_t  direction;
    uint8_t  flags;
    uint8_t  alive_counter;
} SbwSteerCmdMsg_t;

/* 0x010 SAFETY_EMERGENCY (Kit3 verisi, Kit2 kopruler)
 *  B0 emergency_stop (0/1) | B1 obstacle_dist_cm | B2 fault_flags | B3 source_node
 *  B4-5 rezerve (0) | B6 counter | B7 checksum */
typedef struct {
    uint8_t emergency_stop;
    uint8_t obstacle_dist_cm;
    uint8_t fault_flags;
    uint8_t source_node;
    uint8_t alive_counter;
} SbwSafetyMsg_t;

/* 0x110 DRIVE_FB (Kit2 -> Kit1, Kit4)
 *  B0-1 wheel_angle_x10 int16 | B2 applied_speed_pct (0..50) | B3 left_servo_deg (0..180, 90 = merkez)
 *  B4 right_servo_deg | B5 sys_status | B6 counter | B7 checksum */
typedef struct {
    int16_t wheel_angle_x10;
    uint8_t applied_speed_pct;
    uint8_t left_servo_deg;
    uint8_t right_servo_deg;
    uint8_t sys_status;
    uint8_t alive_counter;
} SbwDriveFbMsg_t;

/* 0x300 TELEMETRY_EXT (Kit2 -> Kit4)
 *  B0 speed_kmh | B1 obstacle_dist_cm | B2 motor_direction | B3 status_flags
 *  B4-5 rezerve (0) | B6 counter | B7 checksum */
typedef struct {
    uint8_t speed_kmh;
    uint8_t obstacle_dist_cm;
    uint8_t motor_direction;
    uint8_t status_flags;
    uint8_t alive_counter;
} SbwTelemetryMsg_t;

/* ============================ Yardimcilar ============================ */

static inline uint8_t SbwProto_Checksum(const uint8_t *d)
{
    uint8_t cs = 0U;
    for (uint8_t i = 0U; i < 7U; i++) { cs ^= d[i]; }
    return cs;
}

/* DLC ve checksum dogru ise 1 */
static inline uint8_t SbwProto_IsValid(const uint8_t *d, uint8_t dlc)
{
    return (uint8_t)((dlc == SBW_CAN_DLC_STD) && (SbwProto_Checksum(d) == d[7]));
}

static inline uint8_t SbwProto_SpeedPctToKmh(uint8_t applied_speed_pct)
{
    return (uint8_t)(((uint16_t)applied_speed_pct * SBW_SPEED_KMH_AT_50PCT) / 50U);
}

/* ---------------------------- STEER_CMD ---------------------------- */
static inline void SbwProto_PackSteerCmd(const SbwSteerCmdMsg_t *m, uint8_t *d)
{
    uint16_t a = (uint16_t)m->steer_angle_x10;
    d[0] = (uint8_t)(a & 0xFFU);
    d[1] = (uint8_t)(a >> 8);
    d[2] = (uint8_t)(m->throttle_permille & 0xFFU);
    d[3] = (uint8_t)(m->throttle_permille >> 8);
    d[4] = m->direction;
    d[5] = m->flags;
    d[6] = m->alive_counter;
    d[7] = SbwProto_Checksum(d);
}

static inline uint8_t SbwProto_UnpackSteerCmd(const uint8_t *d, uint8_t dlc, SbwSteerCmdMsg_t *m)
{
    if (!SbwProto_IsValid(d, dlc)) { return 0U; }
    m->steer_angle_x10   = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8));
    m->throttle_permille = (uint16_t)((uint16_t)d[2] | ((uint16_t)d[3] << 8));
    m->direction         = d[4];
    m->flags             = d[5];
    m->alive_counter     = d[6];
    return 1U;
}

/* ---------------------------- SAFETY ---------------------------- */
static inline void SbwProto_PackSafety(const SbwSafetyMsg_t *m, uint8_t *d)
{
    d[0] = m->emergency_stop;
    d[1] = m->obstacle_dist_cm;
    d[2] = m->fault_flags;
    d[3] = m->source_node;
    d[4] = 0U;
    d[5] = 0U;
    d[6] = m->alive_counter;
    d[7] = SbwProto_Checksum(d);
}

static inline uint8_t SbwProto_UnpackSafety(const uint8_t *d, uint8_t dlc, SbwSafetyMsg_t *m)
{
    if (!SbwProto_IsValid(d, dlc)) { return 0U; }
    m->emergency_stop   = d[0];
    m->obstacle_dist_cm = d[1];
    m->fault_flags      = d[2];
    m->source_node      = d[3];
    m->alive_counter    = d[6];
    return 1U;
}

/* ---------------------------- DRIVE_FB ---------------------------- */
static inline void SbwProto_PackDriveFb(const SbwDriveFbMsg_t *m, uint8_t *d)
{
    uint16_t a = (uint16_t)m->wheel_angle_x10;
    d[0] = (uint8_t)(a & 0xFFU);
    d[1] = (uint8_t)(a >> 8);
    d[2] = m->applied_speed_pct;
    d[3] = m->left_servo_deg;
    d[4] = m->right_servo_deg;
    d[5] = m->sys_status;
    d[6] = m->alive_counter;
    d[7] = SbwProto_Checksum(d);
}

static inline uint8_t SbwProto_UnpackDriveFb(const uint8_t *d, uint8_t dlc, SbwDriveFbMsg_t *m)
{
    if (!SbwProto_IsValid(d, dlc)) { return 0U; }
    m->wheel_angle_x10   = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8));
    m->applied_speed_pct = d[2];
    m->left_servo_deg    = d[3];
    m->right_servo_deg   = d[4];
    m->sys_status        = d[5];
    m->alive_counter     = d[6];
    return 1U;
}

/* -------------------------- TELEMETRY_EXT -------------------------- */
static inline void SbwProto_PackTelemetry(const SbwTelemetryMsg_t *m, uint8_t *d)
{
    d[0] = m->speed_kmh;
    d[1] = m->obstacle_dist_cm;
    d[2] = m->motor_direction;
    d[3] = m->status_flags;
    d[4] = 0U;
    d[5] = 0U;
    d[6] = m->alive_counter;
    d[7] = SbwProto_Checksum(d);
}

static inline uint8_t SbwProto_UnpackTelemetry(const uint8_t *d, uint8_t dlc, SbwTelemetryMsg_t *m)
{
    if (!SbwProto_IsValid(d, dlc)) { return 0U; }
    m->speed_kmh        = d[0];
    m->obstacle_dist_cm = d[1];
    m->motor_direction  = d[2];
    m->status_flags     = d[3];
    m->alive_counter    = d[6];
    return 1U;
}

#endif /* SBW_CAN_PROTOCOL_H */
