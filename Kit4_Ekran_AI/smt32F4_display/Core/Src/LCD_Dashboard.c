//
// Created by Muhammed Enes Deger on 4.12.2026.
//

#include "LCD_Dashboard.h"
#include "ST7735.h"
#include "math.h"

typedef struct
{
	float displayed_speed;
	uint32_t last_anim_tick; //setting time for animation, ill look it up
	volatile uint16_t target_speed;
	uint16_t prev_needle_x;
	uint16_t prev_needle_y;
	char prev_digits[3];
	volatile uint8_t speed_flag;

}dashboard_State;

	static dashboard_State dash = {0};


void dashboard_Init(void)
{
	ST7735_Init();

	//ST7735_Draw_Rect(ST7735_BLUE , 32, 88, 33, 64);
	//this is the boundary of speedmeter line, will be removed, and not final boundaries
	//ST7735_DrawArc(60, 40, 30, 23, 30, -210, ST7735_WHITE); //deneme
	//boundaries in terms of arch
	dash.prev_needle_x =35;
	dash.prev_needle_y = 25;

	ST7735_DrawArc(60, 40, 47, 39, 30, -210, ST7735_WHITE);
	ST7735_DrawLine(60,40, 35, 25, ST7735_WHITE);
	ST7735_DrawChar(62, 5, '0', ST7735_WHITE, ST7735_BLACK, 2);
	ST7735_DrawChar(75, 5, 'k', ST7735_WHITE, ST7735_BLACK, 1);
	ST7735_DrawChar(80, 5, 'm', ST7735_WHITE, ST7735_BLACK, 1);
	ST7735_DrawChar(85, 5, '/', ST7735_WHITE, ST7735_BLACK, 1);
	ST7735_DrawChar(90, 5, 'h', ST7735_WHITE, ST7735_BLACK, 1);
	ST7735_DrawSpeedLines(160, 47, 39, -210, 30, 60, 40 ,ST7735_WHITE, ST7735_BLACK);
}



static void dashboard_UpdateSpeed()
{
	dash.speed_flag = 0;
	uint16_t target = dash.target_speed;
	if (dash.displayed_speed != (float)target || dash.speed_flag == 1)
	{
		float diff = (float)target - dash.displayed_speed;
		//for softer animation
		if (diff > -0.1f && diff < 0.1f)
		{
			dash.displayed_speed = (float)target;
		}
		else
		{
			dash.displayed_speed += diff * 0.2f;
		}
		//consts from init function if there is a change, change here
		float rad_start = (-210.0f+(dash.displayed_speed)/160.0f *240.0f) *3.14159265f/180.0f;
		uint16_t x0 = 60 + (int16_t)(30 * cosf(rad_start));
		uint16_t y0 = 40 - (int16_t)(23 * sinf(rad_start));
		if (x0 != dash.prev_needle_x || y0 != dash.prev_needle_y)
		{
			//line
			ST7735_DrawLine(dash.prev_needle_x, dash.prev_needle_y, 60, 40, ST7735_BLACK);
			ST7735_DrawLine(x0, y0, 60, 40, ST7735_WHITE);
			dash.prev_needle_x = x0;
			dash.prev_needle_y = y0;
		}

		//numbers
		uint16_t int_speed = (uint16_t)(dash.displayed_speed + 0.5f);
		char current_digits[3];
		//hundred
		if (int_speed >=100)
		{
			current_digits[0] =(int_speed / 100) + '0';
		}
		else current_digits[0] = ' ';
		//ten
		if (int_speed >= 10)
		{
			current_digits[1] =((int_speed / 10) %10) + '0';
		}
		else current_digits[1] = ' ';
		//one
		current_digits[2] =(int_speed % 10) + '0';

		for (uint8_t i = 0; i < 3; i++)
		{
			if (current_digits[i] != dash.prev_digits[i])
			{
				ST7735_DrawChar(38+ i*12, 5, current_digits[i], ST7735_WHITE, ST7735_BLACK, 2);
				dash.prev_digits[i] = current_digits[i];
			}
		}
	}
}

void dashboard_SetSpeed(const uint16_t speed)
{
	if (dash.target_speed != speed)
	{

		if (speed <= 160)
		{
			dash.speed_flag = 1;
			dash.target_speed = speed;
		}
		else
		{
			dash.target_speed = 160;
		}
	}
}

void dashboard_UpdateDisplay(void)
{
	uint32_t current_tick = HAL_GetTick();
	if (current_tick - dash.last_anim_tick >= 20U)
	{
		dash.last_anim_tick = current_tick;
		//every 20ms, we do these jobs:
		dashboard_UpdateSpeed();
	}
}