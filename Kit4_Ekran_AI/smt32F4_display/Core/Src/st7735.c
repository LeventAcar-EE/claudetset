//
// Created by Muhammed Enes Deger on 25.11.2026.
//

#include "st7735.h"

#include <stdlib.h>
#include <math.h>

#include "spi.h"

#define ST7735_SPI_TIMEOUT_LOOPS 100000U

static void ST7735_Reset(void) //Clean start
{
	TFT_RST_GPIO_Port->BSRR = ((uint32_t)TFT_RST_Pin << 16U) ;
	HAL_Delay(20);
	TFT_RST_GPIO_Port->BSRR = (uint32_t)TFT_RST_Pin;
	HAL_Delay(120);
}

static void ST7735_WriteCommand(uint8_t cmd)
{
	TFT_CS_GPIO_Port->BSRR = ((uint32_t)TFT_CS_Pin << 16U) ;
	TFT_DC_GPIO_Port->BSRR = ((uint32_t)TFT_DC_Pin << 16U) ;

	if (!(SPI1->CR1 & SPI_CR1_SPE))  SPI1->CR1 |= SPI_CR1_SPE;
	uint32_t guard = ST7735_SPI_TIMEOUT_LOOPS;
	while (!(SPI1->SR & SPI_SR_TXE) && (--guard > 0U));
	*(volatile uint8_t *)&SPI1->DR = cmd;
	guard = ST7735_SPI_TIMEOUT_LOOPS;
	while (!(SPI1->SR & SPI_SR_TXE) && (--guard > 0U));
	guard = ST7735_SPI_TIMEOUT_LOOPS;
	while ((SPI1->SR & SPI_SR_BSY) && (--guard > 0U));
	(void)SPI1->DR;
	(void)SPI1->SR;

	TFT_CS_GPIO_Port->BSRR = (uint32_t)TFT_CS_Pin ;
}

static void ST7735_WriteData(uint8_t *buff, uint16_t buff_size)
{
	TFT_CS_GPIO_Port->BSRR = ((uint32_t)TFT_CS_Pin << 16U) ;
	TFT_DC_GPIO_Port->BSRR = (uint32_t)TFT_DC_Pin ;
	if (!(SPI1->CR1 & SPI_CR1_SPE))  SPI1->CR1 |= SPI_CR1_SPE;

	for (uint16_t i = 0; i < buff_size; i++)
	{
		uint32_t guard = ST7735_SPI_TIMEOUT_LOOPS;
		while (!(SPI1->SR & SPI_SR_TXE) && (--guard > 0U));
		*(volatile uint8_t *)&SPI1->DR = buff[i];
	}
	uint32_t guard = ST7735_SPI_TIMEOUT_LOOPS;
	while (!(SPI1->SR & SPI_SR_TXE) && (--guard > 0U));
	guard = ST7735_SPI_TIMEOUT_LOOPS;
	while ((SPI1->SR & SPI_SR_BSY) && (--guard > 0U));
	(void)SPI1->DR;
	(void)SPI1->SR;

	TFT_CS_GPIO_Port->BSRR = (uint32_t)TFT_CS_Pin ;
}

void ST7735_Init(void)
{
	uint8_t color_mode = 0x05;
	uint8_t mad_mode = 0xE0;

	ST7735_Reset();
	ST7735_WriteCommand(ST7735_SW_RESET);
	HAL_Delay(150);
	ST7735_WriteCommand(ST7735_SLP_OUT);
	HAL_Delay(120);
	ST7735_WriteCommand(ST7735_COLOR_MOD);
	ST7735_WriteData(&color_mode, 1);
	ST7735_WriteCommand(ST7735_MAD_CTL);
	ST7735_WriteData(&mad_mode, 1);
	ST7735_WriteCommand(ST7735_DISP_ON);

	ST7735_Draw_Rect(ST7735_BLACK, 0, ST7735_WIDTH - 1, 0, ST7735_HEIGHT - 1);

}

void ST7735_Draw_Rect(uint16_t color , uint16_t x0, uint16_t x1, uint16_t y0, uint16_t y1)
{
	//fills a rectangle by its start and finish values by axes

	uint32_t my_WIDTH = x1 - x0 +1;
	uint32_t my_HEIGHT = y1 - y0 +1;
	uint8_t x_window[4] = {x0>>8u, x0&0xFF, x1>>8u, x1&0xFF };
	uint8_t y_window[4] = {y0>>8u, y0&0xFF, y1>>8u, y1&0xFF };

	ST7735_WriteCommand(ST7735_CA_SET);
	ST7735_WriteData(x_window, 4);

	ST7735_WriteCommand(ST7735_RA_SET);
	ST7735_WriteData(y_window, 4);

	ST7735_WriteCommand(ST7735_WR_RAM);
	uint8_t pixel[2];
	pixel[0] = color >> 8;
	pixel[1] = color & 0xFF;

	for (uint32_t i = 0; i < my_WIDTH * my_HEIGHT; i++)
	{
		ST7735_WriteData(pixel, 2);
	}
}

static void ST7735_DrawPixel(uint16_t x, uint16_t y, uint16_t color)
{
	//draws a pixel
	if (x>= ST7735_WIDTH || y>= ST7735_HEIGHT) return;

	uint8_t x_window[4] = {x>>8u, x&0xFF, x>>8u, x&0xFF };
	uint8_t y_window[4] = {y>>8u, y&0xFF, y>>8u, y&0xFF };

	ST7735_WriteCommand(ST7735_CA_SET);
	ST7735_WriteData(x_window, 4);
	ST7735_WriteCommand(ST7735_RA_SET);
	ST7735_WriteData(y_window, 4);

	ST7735_WriteCommand(ST7735_WR_RAM);
	uint8_t pixel[2];
	pixel[0] = color >> 8;
	pixel[1] = color & 0xFF;
	ST7735_WriteData(pixel, 2);

}

void ST7735_DrawLine(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color)
{
	//draws a straight line with high accuracy
	int16_t dx = abs((int)x1 - (int)x0);
	int16_t dy = -abs((int)y1 - (int)y0);

	int16_t sx = x0 < x1 ? 1 : -1;
	int16_t sy = y0 < y1 ? 1 : -1;

	int16_t err = dx + dy;
	int16_t e2;

	while (x0 != x1 || y0 != y1)
	{
		ST7735_DrawPixel(x0, y0, color);
		e2 = err * 2;
		if (e2 >= dy)
		{
			err += dy;
			x0 += sx;
		}
		if (e2 <= dx)
		{
			err += dx;
			y0 += sy;
		}
	}
	ST7735_DrawPixel(x1, y1, color);
}

void ST7735_DrawArc(uint16_t xc, uint16_t yc, uint16_t rx, uint16_t ry, int16_t start_angle, int16_t end_angle, uint16_t color)
{

	float rad_start = start_angle * 3.14159265f/180.0f;
	uint16_t x0 = xc + (int16_t)(rx * cosf(rad_start));
	uint16_t y0 = yc - (int16_t)(ry * sinf(rad_start));

	uint8_t step = 8;
	int16_t deg = start_angle- step;

	while (deg >= end_angle)
	{
		float rad = deg * 3.14159265f/180.0f;

		uint16_t x1 = xc + (int16_t)(rx * cosf(rad));
		uint16_t y1 = yc - (int16_t)(ry * sinf(rad));
		ST7735_DrawLine(x0, y0, x1, y1, color);
		ST7735_DrawLine(x0+1, y0, x1+1, y1, color);
		ST7735_DrawLine(x0, y0+1, x1, y1+1, color);
		x0 = x1;
		y0 = y1;

		deg -= step;
	}
	float rad = end_angle * 3.14159265f/180.0f;
	uint16_t x1 = xc + (int16_t)(rx * cosf(rad));
	uint16_t y1 = yc - (int16_t)(ry * sinf(rad));
	ST7735_DrawLine(x0, y0, x1, y1, color);
	ST7735_DrawLine(x0+1, y0, x1+1, y1, color);
	ST7735_DrawLine(x0, y0+1, x1, y1+1, color);
}


void ST7735_DrawChar(uint16_t x, uint16_t y, char ch, uint16_t color, uint16_t bg_color, uint8_t scale)
{
	if (x >= ST7735_WIDTH || y >= ST7735_HEIGHT || ch < 0x20 || ch > 0x7F || scale == 0 || scale > 4) return;

	uint16_t xFinal = x + (5*scale)-1;
	uint16_t yFinal = y + (7*scale)-1;
	if (xFinal >= ST7735_WIDTH || yFinal >= ST7735_HEIGHT) return;

	uint8_t x_window[4] = {x>>8u, x&0xFF, xFinal>>8u, xFinal&0xFF };
	uint8_t y_window[4] = {y>>8u, y&0xFF, yFinal>>8u, yFinal&0xFF };

	ST7735_WriteCommand(ST7735_CA_SET);
	ST7735_WriteData(x_window, 4);

	ST7735_WriteCommand(ST7735_RA_SET);
	ST7735_WriteData(y_window, 4);

	ST7735_WriteCommand(ST7735_WR_RAM);

	static uint8_t char_buf[1120];
	uint16_t offset = (uint16_t)(ch - 0x20) * 5;
	uint16_t idx =0;


	for (uint16_t py = 0; py < (7 * scale); py++)
	{
		uint8_t row = 6 - (py / scale);


		for (uint16_t px = 0; px < (5 * scale); px++)
		{
			uint8_t col = px / scale;
			uint16_t pixel_color = bg_color;
			if ((Font5x7[offset + col] >> row) & 0x01)
			{
				pixel_color = color;
			}
			char_buf[idx++] = pixel_color >>8;
			char_buf[idx++] = pixel_color & 0xFF;
		}
	}
	ST7735_WriteData(char_buf, idx);
}

void ST7735_DrawString(uint16_t x, uint16_t y, const char *str, uint16_t color, uint16_t bg_color, uint8_t scale)
{
	if (str == NULL || scale == 0) return;

	uint16_t step_x = (5 + 1) * scale;
	uint16_t char_w = 5 * scale;
	uint16_t char_h = 7 * scale;

	while (*str != '\0')
	{
		if ((x + char_w) > 160 || (y + char_h) > 128) {
			break;
		}

		ST7735_DrawChar(x, y, *str, color, bg_color, scale);

		x += step_x;
		str++;
	}
}



void ST7735_DrawSpeedLines(uint16_t V_max, uint16_t rx, uint16_t ry,int16_t start_angle, int16_t end_angle,uint16_t xc, uint16_t yc,uint16_t color, uint16_t bg_color)
{
    float rad_start = start_angle * 3.14159265f / 180.0f;
    float rad_end   = end_angle   * 3.14159265f / 180.0f;

    for (uint16_t v = 0; v <= V_max; v += 10)
    {
        float rad = rad_start - ((float)v / V_max) * (rad_start - rad_end);
        float cos_theta = cosf(rad);
        float sin_theta = sinf(rad);


        uint8_t len = (v % 20 == 0) ? 6 : 3;

        int16_t x1 = xc + (int16_t)(rx * cos_theta);
        int16_t y1 = yc - (int16_t)(ry * sin_theta);
        int16_t x2 = xc + (int16_t)((rx - len) * cos_theta);
        int16_t y2 = yc - (int16_t)((ry - len) * sin_theta);

        if (x1 < 0) x1 = 0;
        if (y1 < 0) y1 = 0;
        if (x2 < 0) x2 = 0;
        if (y2 < 0) y2 = 0;

        ST7735_DrawLine((uint16_t)x1, (uint16_t)y1, (uint16_t)x2, (uint16_t)y2, color);

        if (v % 40 == 0)
        {
            char str[4];
            uint8_t digits;

            if (v >= 100) {
                digits = 3;
                str[0] = (v / 100) + '0';
                str[1] = ((v / 10) % 10) + '0';
                str[2] = (v % 10) + '0';
                str[3] = '\0';
            } else if (v >= 10) {
                digits = 2;
                str[0] = (v / 10) + '0';
                str[1] = (v % 10) + '0';
                str[2] = '\0';
            } else {
                digits = 1;
                str[0] = v + '0';
                str[1] = '\0';
            }

            int16_t w = digits * 6 - 1;
            int16_t h = 7;

            int16_t x_mid = xc + (int16_t)((rx + 10) * cos_theta);
            int16_t y_mid = yc - (int16_t)((ry + 10) * sin_theta);

            int16_t x_draw = x_mid - (w / 2);
            int16_t y_draw = y_mid - (h / 2);

            if (x_draw < 0) x_draw = 0;
            if (y_draw < 0) y_draw = 0;

            ST7735_DrawString((uint16_t)x_draw, (uint16_t)y_draw, str, color, bg_color, 1);
        }
    }
}


/*
void ST7735_DrawSpeedLines(uint16_t V_max, uint16_t rx, uint16_t ry, int16_t start_angle, int16_t end_angle, uint16_t xc, uint16_t yc ,uint16_t color)
{
	//this function may be replace into display function
	float rad_start = start_angle * 3.14159265f/180.0f;
	float rad_end = end_angle * 3.14159265f/180.0f;

	for (uint16_t v = 0; v <= V_max; v += 10)
	{
		float rad = rad_start - ((float)v/V_max)*(rad_start - rad_end);

		float cos_theta = cosf(rad);
		float sin_theta = sinf(rad);



		uint8_t len = (v % 20 == 0) ? 9 : 5;

		uint16_t x1 = xc + (int16_t)(rx * cos_theta);
		uint16_t y1 = yc - (int16_t)(ry * sin_theta);
		uint16_t x2 = xc + (int16_t)((rx-len) * cos_theta);
		uint16_t y2 = yc - (int16_t)((ry-len) * sin_theta);

		ST7735_DrawLine(x1, y1, x2, y2, color);
	}
} */
