/**
 * @file    can_protocol.h
 * @brief   SHARED CAN message definitions for the steer-by-wire project.
 *          Copy this SAME file into every kit's project (Kit1..Kit4).
 *          Hardware-independent: no HAL, only <stdint.h>.
 *
 * Bus: 500 kbit/s, 11-bit standard IDs, little-endian payloads.
 *
 * ID plan (lower ID = higher priority on the bus):
 *   0x100 - 0x1FF : Kit1 (driver inputs)
 *   0x200 - 0x2FF : Kit2
 *   0x300 - 0x3FF : Kit3 (routed through Kit2, Kit3 has no CAN)
 *   0x400 - 0x4FF : Kit4 (display)
 */
#ifndef CAN_PROTOCOL_H
#define CAN_PROTOCOL_H

#include <stdint.h>

/* ================================================================== */
/* 0x101  DRIVER_INPUT   Kit1 -> all   period 10 ms   DLC 8             */
/* ------------------------------------------------------------------ */
/* Byte 0-1 : steering angle, int16,  0.1 deg/bit, + = right           */
/* Byte 2-3 : throttle,       uint16, 0..1000 (0.1 %/bit)              */
/* Byte 4   : flags (DI_FLAG_x)                                        */
/* Byte 5   : reserved (0)                                             */
/* Byte 6   : rolling counter 0..255 (detects lost / frozen frames)    */
/* Byte 7   : checksum = XOR of bytes 0..6                             */
/* ================================================================== */
#define CAN_ID_DRIVER_INPUT     0x101U
#define CAN_DLC_DRIVER_INPUT    8U

#define DI_FLAG_BUTTON          (1U << 0)   /* encoder button held      */
#define DI_FLAG_STEER_LIMIT     (1U << 1)   /* angle clamped at limit   */
#define DI_FLAG_SENSOR_FAULT    (1U << 2)   /* Kit1 input init failed   */

typedef struct
{
    int16_t  steer_angle_x10;     /* 0.1 deg, + = right */
    uint16_t throttle_permille;   /* 0..1000            */
    uint8_t  flags;
    uint8_t  counter;
} DriverInput_t;

static inline uint8_t CanProto_Checksum(const uint8_t *d, uint8_t len)
{
    uint8_t cs = 0U;
    for (uint8_t i = 0U; i < len; i++) { cs ^= d[i]; }
    return cs;
}

/** Struct -> 8 byte payload (used by Kit1). */
static inline void DriverInput_Pack(const DriverInput_t *m, uint8_t d[8])
{
    uint16_t a = (uint16_t)m->steer_angle_x10;
    d[0] = (uint8_t)(a & 0xFFU);
    d[1] = (uint8_t)(a >> 8);
    d[2] = (uint8_t)(m->throttle_permille & 0xFFU);
    d[3] = (uint8_t)(m->throttle_permille >> 8);
    d[4] = m->flags;
    d[5] = 0U;
    d[6] = m->counter;
    d[7] = CanProto_Checksum(d, 7U);
}

/** 8 byte payload -> struct (used by receivers). Returns 1 if valid, 0 if corrupt. */
static inline uint8_t DriverInput_Unpack(const uint8_t d[8], uint8_t dlc, DriverInput_t *m)
{
    if (dlc != CAN_DLC_DRIVER_INPUT)          { return 0U; }
    if (CanProto_Checksum(d, 7U) != d[7])     { return 0U; }
    m->steer_angle_x10   = (int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8));
    m->throttle_permille = (uint16_t)((uint16_t)d[2] | ((uint16_t)d[3] << 8));
    m->flags             = d[4];
    m->counter           = d[6];
    return 1U;
}

#endif /* CAN_PROTOCOL_H */
