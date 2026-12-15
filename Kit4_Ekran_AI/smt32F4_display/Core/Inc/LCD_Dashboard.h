//
// Created by Muhammed Enes Deger on 4.12.2026.
//

#ifndef SMT32F4_DISPLAY_LCD_DASHBOARD_H
#define SMT32F4_DISPLAY_LCD_DASHBOARD_H

#include <stdint.h>

void dashboard_Init(void);
void dashboard_SetSpeed(uint16_t speed);
void dashboard_SetSteeringAngle(int16_t angle);
void dashboard_SetWheelAngles(int16_t left_angle, int16_t right_angle);
void dashboard_SetCanDebug(uint32_t rx_count, uint8_t bus_off, uint8_t err_warn, uint8_t rec);
void dashboard_UpdateDisplay(void);

#endif // SMT32F4_DISPLAY_LCD_DASHBOARD_H