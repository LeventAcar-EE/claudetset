//
// Created by Muhammed Enes Deger on 4.12.2026.
//

#ifndef SMT32F4_DISPLAY_LCD_DASHBOARD_H
#define SMT32F4_DISPLAY_LCD_DASHBOARD_H
#include <stdint.h>


void dashboard_Init(void);
void dashboard_SpeedLine();
void dashboard_SetSpeed(uint16_t speed);
void dashboard_UpdateDisplay(void);


#endif //SMT32F4_DISPLAY_LCD_DASHBOARD_H
