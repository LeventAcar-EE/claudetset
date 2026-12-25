//
// Created by Muhammed Enes Deger on 4.12.2026.
//

#ifndef SMT32F4_DISPLAY_LCD_DASHBOARD_H
#define SMT32F4_DISPLAY_LCD_DASHBOARD_H

#include <stdint.h>

#define DASH_FAULT_STEERING     (1U << 0)  /* Bit 0 (0x01): Direksiyon / Kit 1 */
#define DASH_FAULT_THROTTLE     (1U << 1)  /* Bit 1 (0x02): Gaz / Hiz          */
#define DASH_FAULT_DISTANCE     (1U << 2)  /* Bit 2 (0x04): Mesafe / Kit 3     */
#define DASH_FAULT_SERVO        (1U << 3)  /* Bit 3 (0x08): Servo / Aktuator   */

void dashboard_Init(void);
void dashboard_SetSpeed(uint16_t speed);
void dashboard_SetSteeringAngle(int16_t angle);
void dashboard_SetWheelAngles(int16_t left_angle, int16_t right_angle);
void dashboard_SetFaultFlags(uint8_t fault_flags);
void dashboard_SetCanDebug(uint32_t rx_count, uint8_t bus_off, uint8_t err_warn, uint8_t rec);
void dashboard_UpdateDisplay(void);

#endif // SMT32F4_DISPLAY_LCD_DASHBOARD_H