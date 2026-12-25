//
// Created by Muhammed Enes Deger on 4.12.2026.
//

#include "LCD_Dashboard.h"
#include "st7735.h"
#include <math.h>
#include <stdio.h>

/* [REVIEW] Hiz kadrani olcegi (m/dk). Arac 0..8 km/h = 0..133 m/dk; eskiden 160 (km/h olcegi). */
#define DASH_SPEED_MAX_MPM  140U

#define DEG_TO_RAD          0.0174532925f

// Direksiyon sinir kutusu: x0=100, x1=160, y0=80, y1=128
// Merkez 5 px saga (135) ve yukari (98) alindi -> sekil y: 79..117, yazi y: 119..126
#define YOKE_CX             135
#define YOKE_CY             98
#define YOKE_MAX_ANGLE      144

#define YOKE_OUTER_CNT      12
#define YOKE_HOLE_CNT       4
#define YOKE_HUB_CNT        4

// Tekerlek sinir kutusu: x0=120, x1=160, y0=0, y1=40
// Merkez y=15 alindi -> sekil y: 6..24, yazi y: 30..37
#define WHEEL_L_CX          130
#define WHEEL_R_CX          150
#define WHEEL_CY            15
#define WHEEL_MAX_ANGLE     35
#define WHEEL_POLY_CNT      8

typedef struct
{
    int16_t x;
    int16_t y;
} Point2D_t;

typedef struct
{
    // --- Hiz Kadrani ---
    float displayed_speed;
    volatile uint16_t target_speed;
    uint16_t prev_needle_x;
    uint16_t prev_needle_y;
    char prev_digits[3];
    volatile uint8_t speed_flag;

    // --- Direksiyon Acisi ---
    float displayed_angle;
    volatile int16_t target_angle;
    volatile uint8_t angle_flag;
    uint8_t yoke_initialized;
    char prev_steer_str[4];

    Point2D_t prev_outer[YOKE_OUTER_CNT];
    Point2D_t prev_hole_r[YOKE_HOLE_CNT];
    Point2D_t prev_hole_l[YOKE_HOLE_CNT];
    Point2D_t prev_hub[YOKE_HUB_CNT];

    // --- Tekerlek Acilari (Sol & Sag) ---
    float displayed_wheel_l;
    float displayed_wheel_r;
    volatile int16_t target_wheel_l;
    volatile int16_t target_wheel_r;
    volatile uint8_t wheel_flag;
    uint8_t wheels_initialized;
    char prev_wheel_l_str[3];
    char prev_wheel_r_str[3];

    Point2D_t prev_wheel_l[WHEEL_POLY_CNT];
    Point2D_t prev_wheel_r[WHEEL_POLY_CNT];

    // --- CAN Teshis Satiri ---
    uint32_t dbg_rx_count;
    uint8_t  dbg_bus_off;
    uint8_t  dbg_err_warn;
    uint8_t  dbg_rec;
    uint32_t prev_dbg_rx;
    uint8_t  prev_dbg_flags;
    uint8_t  prev_dbg_rec;
    uint32_t last_dbg_tick;

    // --- Ariza Renklendirme (fault_flags) ---
    uint8_t  fault_flags;
    uint16_t prev_speed_color;
    uint16_t prev_steer_color;
    uint16_t prev_wheel_color;

    uint32_t last_anim_tick;
} dashboard_State;

static dashboard_State dash = {0};

static const Point2D_t yoke_outer_sym[YOKE_OUTER_CNT] = {
    { -8, -5}, {  8, -5},
    { 11, -8}, { 17, -8},
    { 17,  8}, { 11,  8},
    {  8,  5}, { -8,  5},
    {-11,  8}, {-17,  8},
    {-17, -8}, {-11, -8}
};

static const Point2D_t yoke_hole_r_model[YOKE_HOLE_CNT] = {
    { 10, -2}, { 14, -5},
    { 14,  5}, { 10,  2}
};

static const Point2D_t yoke_hole_l_model[YOKE_HOLE_CNT] = {
    {-10, -2}, {-14, -5},
    {-14,  5}, {-10,  2}
};

static const Point2D_t yoke_hub_model[YOKE_HUB_CNT] = {
    {  0, -3}, {  3,  0},
    {  0,  3}, { -3,  0}
};

static const Point2D_t wheel_model[WHEEL_POLY_CNT] = {
    { -2, -8}, {  2, -8},
    {  4, -6}, {  4,  6},
    {  2,  8}, { -2,  8},
    { -4,  6}, { -4, -6}
};

static void TransformPolygon(const Point2D_t *src, Point2D_t *dst, uint8_t count,
                             int16_t cx, int16_t cy, float sin_a, float cos_a)
{
    for (uint8_t i = 0; i < count; i++)
    {
        float fx = (float)src[i].x;
        float fy = (float)src[i].y;

        dst[i].x = cx + (int16_t)roundf(fx * cos_a - fy * sin_a);
        dst[i].y = cy + (int16_t)roundf(fx * sin_a + fy * cos_a);
    }
}

static uint8_t IsPolygonChanged(const Point2D_t *a, const Point2D_t *b, uint8_t count)
{
    for (uint8_t i = 0; i < count; i++)
    {
        if (a[i].x != b[i].x || a[i].y != b[i].y)
        {
            return 1;
        }
    }
    return 0;
}

static void UpdatePolygonDiff(const Point2D_t *prev, const Point2D_t *curr, uint8_t count,
                              uint8_t erase_prev, uint16_t color, uint8_t force_redraw)
{
    if (erase_prev)
    {
        for (uint8_t i = 0; i < count; i++)
        {
            uint8_t next = (uint8_t)((i + 1U) % count);
            if (prev[i].x != curr[i].x || prev[i].y != curr[i].y ||
                prev[next].x != curr[next].x || prev[next].y != curr[next].y)
            {
                ST7735_DrawLine((uint16_t)prev[i].x, (uint16_t)prev[i].y,
                                (uint16_t)prev[next].x, (uint16_t)prev[next].y, ST7735_BLACK);
            }
        }
    }

    for (uint8_t i = 0; i < count; i++)
    {
        uint8_t next = (uint8_t)((i + 1U) % count);
        if (!erase_prev || force_redraw ||
            prev[i].x != curr[i].x || prev[i].y != curr[i].y ||
            prev[next].x != curr[next].x || prev[next].y != curr[next].y)
        {
            ST7735_DrawLine((uint16_t)curr[i].x, (uint16_t)curr[i].y,
                            (uint16_t)curr[next].x, (uint16_t)curr[next].y, color);
        }
    }
}

// Son rakamin sag ustune 3x3 piksellik ici bos derece isareti cizer
static void DrawDegreeSymbol(uint16_t x, uint16_t y, uint16_t color)
{
    ST7735_DrawLine(x + 1U, y,      x + 1U, y,      color);
    ST7735_DrawLine(x,      y + 1U, x,      y + 1U, color);
    ST7735_DrawLine(x + 2U, y + 1U, x + 2U, y + 1U, color);
    ST7735_DrawLine(x + 1U, y + 2U, x + 1U, y + 2U, color);
}

// 3 basamakli isaretli aci metni: "+180", " -45", "   0"
static void UpdateSigned3DigitText(int16_t angle, uint16_t x0, uint16_t y0, char prev_buf[4],
                                   uint16_t color, uint8_t force_redraw)
{
    char buf[4];
    uint16_t abs_val = (angle < 0) ? (uint16_t)(-angle) : (uint16_t)angle;
    char sign_char = (angle > 0) ? '+' : ((angle < 0) ? '-' : ' ');

    if (abs_val >= 100U)
    {
        buf[0] = sign_char;
        buf[1] = (char)((abs_val / 100U) + '0');
        buf[2] = (char)(((abs_val / 10U) % 10U) + '0');
        buf[3] = (char)((abs_val % 10U) + '0');
    }
    else if (abs_val >= 10U)
    {
        buf[0] = ' ';
        buf[1] = sign_char;
        buf[2] = (char)((abs_val / 10U) + '0');
        buf[3] = (char)((abs_val % 10U) + '0');
    }
    else
    {
        buf[0] = ' ';
        buf[1] = ' ';
        buf[2] = sign_char;
        buf[3] = (char)(abs_val + '0');
    }

    for (uint8_t i = 0; i < 4; i++)
    {
        if (force_redraw || buf[i] != prev_buf[i])
        {
            ST7735_DrawChar(x0 + (uint16_t)i * 6U, y0, buf[i], color, ST7735_BLACK, 1);
            prev_buf[i] = buf[i];
        }
    }
}

// 2 basamakli isaretli aci metni: "+35", "-30", "  0"
static void UpdateSigned2DigitText(int16_t angle, uint16_t x0, uint16_t y0, char prev_buf[3],
                                   uint16_t color, uint8_t force_redraw)
{
    char buf[3];
    uint16_t abs_val = (angle < 0) ? (uint16_t)(-angle) : (uint16_t)angle;
    char sign_char = (angle > 0) ? '+' : ((angle < 0) ? '-' : ' ');

    if (abs_val >= 10U)
    {
        buf[0] = sign_char;
        buf[1] = (char)((abs_val / 10U) + '0');
        buf[2] = (char)((abs_val % 10U) + '0');
    }
    else
    {
        buf[0] = ' ';
        buf[1] = sign_char;
        buf[2] = (char)(abs_val + '0');
    }

    for (uint8_t i = 0; i < 3; i++)
    {
        if (force_redraw || buf[i] != prev_buf[i])
        {
            ST7735_DrawChar(x0 + (uint16_t)i * 6U, y0, buf[i], color, ST7735_BLACK, 1);
            prev_buf[i] = buf[i];
        }
    }
}

static void DrawSpeedometerStatic(uint16_t color)
{
    ST7735_DrawArc(60, 40, 47, 39, 30, -210, color);
    ST7735_DrawChar(75, 5, 'm', color, ST7735_BLACK, 1);
    ST7735_DrawChar(80, 5, '/', color, ST7735_BLACK, 1);
    ST7735_DrawChar(85, 5, 'd', color, ST7735_BLACK, 1);
    ST7735_DrawChar(90, 5, 'k', color, ST7735_BLACK, 1);
    ST7735_DrawSpeedLines(DASH_SPEED_MAX_MPM, 47, 39, -210, 30, 60, 40, color, ST7735_BLACK); /* [REVIEW] 160 -> 140 m/dk */
}

static void RenderSteeringYoke(float angle_deg, uint8_t erase_prev, uint16_t color, uint8_t force_redraw)
{
    Point2D_t curr_outer[YOKE_OUTER_CNT];
    Point2D_t curr_hole_r[YOKE_HOLE_CNT];
    Point2D_t curr_hole_l[YOKE_HOLE_CNT];
    Point2D_t curr_hub[YOKE_HUB_CNT];

    // Ekran MAD_CTL=0xE0 yonu nedeniyle yalnizca poligon cizimi ters aci ile doner; metin gercek isaretini korur
    float rad = -angle_deg * DEG_TO_RAD;
    float s = sinf(rad);
    float c = cosf(rad);

    TransformPolygon(yoke_outer_sym,    curr_outer,  YOKE_OUTER_CNT, YOKE_CX, YOKE_CY, s, c);
    TransformPolygon(yoke_hole_r_model, curr_hole_r, YOKE_HOLE_CNT,  YOKE_CX, YOKE_CY, s, c);
    TransformPolygon(yoke_hole_l_model, curr_hole_l, YOKE_HOLE_CNT,  YOKE_CX, YOKE_CY, s, c);
    TransformPolygon(yoke_hub_model,    curr_hub,    YOKE_HUB_CNT,   YOKE_CX, YOKE_CY, s, c);

    // Direksiyon altindaki aci yazisi (x=122..145) + derece isareti (sag ust: y=123)
    UpdateSigned3DigitText((int16_t)roundf(angle_deg), 122, 119, dash.prev_steer_str, color, force_redraw);
    if (!erase_prev || force_redraw)
    {
        DrawDegreeSymbol(146, 123, color);
    }

    if (erase_prev && !force_redraw &&
        !IsPolygonChanged(dash.prev_outer,  curr_outer,  YOKE_OUTER_CNT) &&
        !IsPolygonChanged(dash.prev_hole_r, curr_hole_r, YOKE_HOLE_CNT) &&
        !IsPolygonChanged(dash.prev_hole_l, curr_hole_l, YOKE_HOLE_CNT) &&
        !IsPolygonChanged(dash.prev_hub,    curr_hub,    YOKE_HUB_CNT))
    {
        return;
    }

    UpdatePolygonDiff(dash.prev_outer,  curr_outer,  YOKE_OUTER_CNT, erase_prev, color, force_redraw);
    UpdatePolygonDiff(dash.prev_hole_r, curr_hole_r, YOKE_HOLE_CNT,  erase_prev, color, force_redraw);
    UpdatePolygonDiff(dash.prev_hole_l, curr_hole_l, YOKE_HOLE_CNT,  erase_prev, color, force_redraw);
    UpdatePolygonDiff(dash.prev_hub,    curr_hub,    YOKE_HUB_CNT,   erase_prev, color, force_redraw);

    for (uint8_t i = 0; i < YOKE_OUTER_CNT; i++) dash.prev_outer[i]  = curr_outer[i];
    for (uint8_t i = 0; i < YOKE_HOLE_CNT;  i++) dash.prev_hole_r[i] = curr_hole_r[i];
    for (uint8_t i = 0; i < YOKE_HOLE_CNT;  i++) dash.prev_hole_l[i] = curr_hole_l[i];
    for (uint8_t i = 0; i < YOKE_HUB_CNT;   i++) dash.prev_hub[i]    = curr_hub[i];

    dash.yoke_initialized = 1;
}

static void RenderWheels(float left_deg, float right_deg, uint8_t erase_prev, uint16_t color, uint8_t force_redraw)
{
    Point2D_t curr_l[WHEEL_POLY_CNT];
    Point2D_t curr_r[WHEEL_POLY_CNT];

    // Ekran MAD_CTL=0xE0 yonu nedeniyle yalnizca poligon cizimi ters aci ile doner; metin gercek isaretini korur
    float rad_l = -left_deg * DEG_TO_RAD;
    float rad_r = -right_deg * DEG_TO_RAD;

    TransformPolygon(wheel_model, curr_l, WHEEL_POLY_CNT, WHEEL_L_CX, WHEEL_CY, sinf(rad_l), cosf(rad_l));
    TransformPolygon(wheel_model, curr_r, WHEEL_POLY_CNT, WHEEL_R_CX, WHEEL_CY, sinf(rad_r), cosf(rad_r));

    // Tekerleklerin altindaki aci yazilari ve sag ust derece isaretleri (sag ust: y=34)
    UpdateSigned2DigitText((int16_t)roundf(left_deg),  120, 30, dash.prev_wheel_l_str, color, force_redraw);
    UpdateSigned2DigitText((int16_t)roundf(right_deg), 140, 30, dash.prev_wheel_r_str, color, force_redraw);
    if (!erase_prev || force_redraw)
    {
        DrawDegreeSymbol(137, 34, color);
        DrawDegreeSymbol(157, 34, color);
    }

    uint8_t changed_l = !erase_prev || force_redraw || IsPolygonChanged(dash.prev_wheel_l, curr_l, WHEEL_POLY_CNT);
    uint8_t changed_r = !erase_prev || force_redraw || IsPolygonChanged(dash.prev_wheel_r, curr_r, WHEEL_POLY_CNT);

    if (!changed_l && !changed_r)
    {
        return;
    }

    if (changed_l)
    {
        UpdatePolygonDiff(dash.prev_wheel_l, curr_l, WHEEL_POLY_CNT, erase_prev, color, force_redraw);
        for (uint8_t i = 0; i < WHEEL_POLY_CNT; i++) dash.prev_wheel_l[i] = curr_l[i];
    }

    if (changed_r)
    {
        UpdatePolygonDiff(dash.prev_wheel_r, curr_r, WHEEL_POLY_CNT, erase_prev, color, force_redraw);
        for (uint8_t i = 0; i < WHEEL_POLY_CNT; i++) dash.prev_wheel_r[i] = curr_r[i];
    }

    if (!erase_prev || force_redraw)
    {
        ST7735_DrawLine(137, WHEEL_CY, 143, WHEEL_CY, color);
    }

    dash.wheels_initialized = 1;
}

void dashboard_Init(void)
{
    ST7735_Init();

    dash.prev_needle_x    = 35;
    dash.prev_needle_y    = 25;
    dash.fault_flags      = 0U;
    dash.prev_speed_color = ST7735_WHITE;
    dash.prev_steer_color = ST7735_WHITE;
    dash.prev_wheel_color = ST7735_WHITE;

    // Hiz kadrani (m/dk)
    DrawSpeedometerStatic(ST7735_WHITE);
    ST7735_DrawLine(60, 40, 35, 25, ST7735_WHITE);
    ST7735_DrawChar(62, 5, '0', ST7735_WHITE, ST7735_BLACK, 2);

    // Direksiyon ve Tekerlek baslangic cizimleri (0 derece)
    RenderSteeringYoke(0.0f, 0, ST7735_WHITE, 1U);
    RenderWheels(0.0f, 0.0f, 0, ST7735_WHITE, 1U);

    dash.prev_dbg_rx    = 0xFFFFFFFFU;
    dash.prev_dbg_flags = 0xFFU;
    dash.prev_dbg_rec   = 0xFFU;
}

static void dashboard_UpdateSpeed(void)
{
    uint16_t target        = dash.target_speed;
    uint16_t color         = ((dash.fault_flags & DASH_FAULT_THROTTLE) != 0U) ? ST7735_YELLOW : ST7735_WHITE;
    uint8_t  color_changed = (color != dash.prev_speed_color) ? 1U : 0U;

    if (color_changed)
    {
        DrawSpeedometerStatic(color);
        dash.prev_speed_color = color;
    }

    if (dash.displayed_speed != (float)target || dash.speed_flag == 1 || color_changed)
    {
        dash.speed_flag = 0;
        float diff = (float)target - dash.displayed_speed;

        if (diff > -0.1f && diff < 0.1f)
        {
            dash.displayed_speed = (float)target;
        }
        else
        {
            dash.displayed_speed += diff * 0.2f;
        }

        float rad_start = (-210.0f + (dash.displayed_speed) / (float)DASH_SPEED_MAX_MPM * 240.0f) /* [REVIEW] 160 -> DASH_SPEED_MAX_MPM */ * DEG_TO_RAD;
        uint16_t x0 = 60 + (int16_t)(30 * cosf(rad_start));
        uint16_t y0 = 40 - (int16_t)(23 * sinf(rad_start));

        if (x0 != dash.prev_needle_x || y0 != dash.prev_needle_y)
        {
            ST7735_DrawLine(dash.prev_needle_x, dash.prev_needle_y, 60, 40, ST7735_BLACK);
            ST7735_DrawLine(x0, y0, 60, 40, color);
            dash.prev_needle_x = x0;
            dash.prev_needle_y = y0;
        }
        else if (color_changed)
        {
            ST7735_DrawLine(x0, y0, 60, 40, color);
        }

        uint16_t int_speed = (uint16_t)(dash.displayed_speed + 0.5f);
        char current_digits[3];

        current_digits[0] = (int_speed >= 100) ? ((int_speed / 100) + '0') : ' ';
        current_digits[1] = (int_speed >= 10)  ? (((int_speed / 10) % 10) + '0') : ' ';
        current_digits[2] = (int_speed % 10) + '0';

        for (uint8_t i = 0; i < 3; i++)
        {
            if (color_changed || current_digits[i] != dash.prev_digits[i])
            {
                ST7735_DrawChar(38 + i * 12, 5, current_digits[i], color, ST7735_BLACK, 2);
                dash.prev_digits[i] = current_digits[i];
            }
        }
    }
}

static void dashboard_UpdateSteering(void)
{
    int16_t  target        = dash.target_angle;
    uint16_t color         = ((dash.fault_flags & DASH_FAULT_STEERING) != 0U) ? ST7735_YELLOW : ST7735_WHITE;
    uint8_t  color_changed = (color != dash.prev_steer_color) ? 1U : 0U;

    if (dash.displayed_angle != (float)target || dash.angle_flag == 1 || color_changed)
    {
        dash.angle_flag = 0;
        float diff = (float)target - dash.displayed_angle;

        if (diff > -0.5f && diff < 0.5f)
        {
            dash.displayed_angle = (float)target;
        }
        else
        {
            dash.displayed_angle += diff * 0.25f;
        }

        RenderSteeringYoke(dash.displayed_angle, dash.yoke_initialized, color, color_changed);
        dash.prev_steer_color = color;
    }
}

static void dashboard_UpdateWheels(void)
{
    int16_t  target_l      = dash.target_wheel_l;
    int16_t  target_r      = dash.target_wheel_r;
    uint16_t color         = ((dash.fault_flags & DASH_FAULT_SERVO) != 0U) ? ST7735_YELLOW : ST7735_WHITE;
    uint8_t  color_changed = (color != dash.prev_wheel_color) ? 1U : 0U;

    if (dash.displayed_wheel_l != (float)target_l ||
        dash.displayed_wheel_r != (float)target_r ||
        dash.wheel_flag == 1 ||
        color_changed)
    {
        dash.wheel_flag = 0;

        float diff_l = (float)target_l - dash.displayed_wheel_l;
        if (diff_l > -0.5f && diff_l < 0.5f) dash.displayed_wheel_l = (float)target_l;
        else                                 dash.displayed_wheel_l += diff_l * 0.25f;

        float diff_r = (float)target_r - dash.displayed_wheel_r;
        if (diff_r > -0.5f && diff_r < 0.5f) dash.displayed_wheel_r = (float)target_r;
        else                                 dash.displayed_wheel_r += diff_r * 0.25f;

        RenderWheels(dash.displayed_wheel_l, dash.displayed_wheel_r, dash.wheels_initialized, color, color_changed);
        dash.prev_wheel_color = color;
    }
}

void dashboard_SetSpeed(const uint16_t speed)
{
    uint16_t clamped = (speed <= DASH_SPEED_MAX_MPM) ? speed : DASH_SPEED_MAX_MPM; /* [REVIEW] 160 -> 140 m/dk */
    if (dash.target_speed != clamped)
    {
        dash.target_speed = clamped;
        dash.speed_flag = 1;
    }
}

void dashboard_SetSteeringAngle(int16_t angle)
{
    if (angle > YOKE_MAX_ANGLE)       angle = YOKE_MAX_ANGLE;
    else if (angle < -YOKE_MAX_ANGLE) angle = -YOKE_MAX_ANGLE;

    if (dash.target_angle != angle)
    {
        dash.target_angle = angle;
        dash.angle_flag = 1;
    }
}

void dashboard_SetWheelAngles(int16_t left_angle, int16_t right_angle)
{
    if (left_angle > WHEEL_MAX_ANGLE)       left_angle = WHEEL_MAX_ANGLE;
    else if (left_angle < -WHEEL_MAX_ANGLE) left_angle = -WHEEL_MAX_ANGLE;

    if (right_angle > WHEEL_MAX_ANGLE)       right_angle = WHEEL_MAX_ANGLE;
    else if (right_angle < -WHEEL_MAX_ANGLE) right_angle = -WHEEL_MAX_ANGLE;

    if (dash.target_wheel_l != left_angle || dash.target_wheel_r != right_angle)
    {
        dash.target_wheel_l = left_angle;
        dash.target_wheel_r = right_angle;
        dash.wheel_flag = 1;
    }
}

void dashboard_SetFaultFlags(uint8_t fault_flags)
{
    dash.fault_flags = fault_flags;
}

void dashboard_SetCanDebug(uint32_t rx_count, uint8_t bus_off, uint8_t err_warn, uint8_t rec)
{
    dash.dbg_rx_count = rx_count;
    dash.dbg_bus_off  = bus_off;
    dash.dbg_err_warn = err_warn;
    dash.dbg_rec      = rec;
}

static void dashboard_UpdateCanDebug(uint32_t now)
{
    if ((now - dash.last_dbg_tick) < 200U) {
        return;
    }
    dash.last_dbg_tick = now;

    uint8_t flags = (uint8_t)((dash.dbg_bus_off ? 2U : 0U) | (dash.dbg_err_warn ? 1U : 0U));
    if (dash.dbg_rx_count == dash.prev_dbg_rx &&
        flags == dash.prev_dbg_flags &&
        dash.dbg_rec == dash.prev_dbg_rec)
    {
        return;
    }

    dash.prev_dbg_rx    = dash.dbg_rx_count;
    dash.prev_dbg_flags = flags;
    dash.prev_dbg_rec   = dash.dbg_rec;

    char buf[16];
    uint16_t color = ST7735_GREEN;
    if (dash.dbg_bus_off) {
        color = ST7735_RED;
        snprintf(buf, sizeof(buf), "CAN BOFF R:%3u", (unsigned)dash.dbg_rec);
    } else if (dash.dbg_err_warn) {
        color = ST7735_YELLOW;
        snprintf(buf, sizeof(buf), "RX:%4lu E:%3u", (unsigned long)(dash.dbg_rx_count % 10000U), (unsigned)dash.dbg_rec);
    } else {
        snprintf(buf, sizeof(buf), "RX:%4lu R:%3u ", (unsigned long)(dash.dbg_rx_count % 10000U), (unsigned)dash.dbg_rec);
    }
    ST7735_DrawString(4, 118, buf, color, ST7735_BLACK, 1);
}

void dashboard_UpdateDisplay(void)
{
    uint32_t current_tick = HAL_GetTick();
    if (current_tick - dash.last_anim_tick >= 25U)
    {
        dash.last_anim_tick = current_tick;
        dashboard_UpdateSpeed();
        dashboard_UpdateSteering();
        dashboard_UpdateWheels();
    }
    dashboard_UpdateCanDebug(current_tick);
}