//
// Created by Muhammed Enes Deger on 25.11.2026.
//

#ifndef SMT32F4_DISPLAY_ST7735_H
#define SMT32F4_DISPLAY_ST7735_H

#include "main.h"
#include <stdint.h>
#include "font5x7.h"

#define ST7735_WIDTH  160
#define ST7735_HEIGHT 128

#define ST7735_SW_RESET  0x01 //Software reset
#define ST7735_SLP_OUT   0x11 //Exit sleeping mode
#define ST7735_DISP_ON   0x29 //Open display
#define ST7735_CA_SET    0x2A //Set Column /X spacing
#define ST7735_RA_SET    0x2B //Set Row / Y spacing
#define ST7735_WR_RAM    0x2C //Write pixel into disp RAM
#define ST7735_MAD_CTL   0x36 //Screen Orientation and RGB/BGR Order
#define ST7735_COLOR_MOD 0x3A //Color Depth Format

#define ST7735_BLACK   0x0000
#define ST7735_WHITE   0xFFFF
#define ST7735_RED     0xF800
#define ST7735_GREEN   0x07E0
#define ST7735_BLUE    0x001F
#define ST7735_YELLOW  0xFFE0
#define ST7735_MAGENTA 0xF81F


void ST7735_Init(void);

void ST7735_Draw_Rect(uint16_t color, uint16_t x0, uint16_t x1, uint16_t y0, uint16_t y1);
void ST7735_DrawLine(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color);
void ST7735_DrawArc(uint16_t xc, uint16_t yc, uint16_t rx, uint16_t ry, int16_t start_angle, int16_t end_angle, uint16_t color);
void ST7735_DrawChar(uint16_t x, uint16_t y, char ch, uint16_t color, uint16_t bg_color, uint8_t scale);
void ST7735_DrawSpeedLines(uint16_t V_max, uint16_t rx, uint16_t ry,int16_t start_angle, int16_t end_angle,uint16_t xc, uint16_t yc,uint16_t color, uint16_t bg_color);
void ST7735_DrawString(uint16_t x, uint16_t y, const char *str,uint16_t color, uint16_t bg_color, uint8_t scale);

#endif //SMT32F4_DISPLAY_ST7735_H
