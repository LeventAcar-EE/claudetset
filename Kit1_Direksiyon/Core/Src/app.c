/**
 * @file    app.c
 * @brief   Kit1 application: read wheel + pedal every 10 ms, publish on USART3 (Kit 2).
 *
 *  Flow (cooperative, non-blocking super-loop):
 *    every 10 ms  : button debounce -> steering -> throttle -> UART STEER_CMD (0x20, 20 ms)
 *    every 100 ms : UART2 debug line (interrupt-driven, never blocks)
 *    always       : drain USART3 RX queue, drive status LED
 */
#include "app.h"
#include "app_config.h"
#include "steering.h"
#include "throttle.h"
#include "uart_comm.h"
#include "../../../Ortak/uart_protocol.h"

#include <stdio.h>

#define LED_PERIOD_OK_MS     500U   /* slow blink = everything fine */
#define LED_PERIOD_ERR_MS    100U   /* fast blink = init failed     */

/* ---------------- private state ---------------- */
static AppHandles_t   s_h;
static uint8_t        s_sensor_ok = 0U;
static uint8_t        s_comm_ok   = 0U;

static SteeringData_t s_steer;
static ThrottleData_t s_thr;
static uint8_t        s_btn_pressed = 0U;
static uint8_t        s_btn_cnt     = 0U;
static uint8_t        s_tx_counter  = 0U;
static uint8_t        s_tx_div      = 0U;
static uint32_t       s_rx_frames   = 0U;
static SbwSafetyMsg_t s_rx_safety   = {0};
static SbwDriveFbMsg_t s_rx_drive_fb = {0};

static uint32_t       s_t_task, s_t_debug, s_t_led;

/* ---------------- private functions ---------------- */
static void Task_10ms(void);
static void Button_Update(void);
static void Uart_PublishDriverInput(void);
static void Uart_ProcessRx(void);
static void Led_Update(uint32_t now);
static void Debug_Print(void);

/* ================================================================== */
void App_Init(const AppHandles_t *handles)
{
    s_h = *handles;

    uint8_t enc_ok = (Steering_Init(s_h.htim_encoder) == HAL_OK);
    uint8_t thr_ok = (Throttle_Init(s_h.hadc_throttle, s_h.htim_adc_trig) == HAL_OK);
    s_sensor_ok = (uint8_t)(enc_ok && thr_ok);
    s_comm_ok   = (UartComm_Init(s_h.huart_kit2) == HAL_OK);

    uint32_t now = HAL_GetTick();
    s_t_task = s_t_debug = s_t_led = now;
}

void App_Run(void)
{
    uint32_t now = HAL_GetTick();

    if ((now - s_t_task) >= APP_TASK_PERIOD_MS)
    {
        s_t_task += APP_TASK_PERIOD_MS;        /* fixed rate, no drift */
        Task_10ms();
    }

#if APP_DEBUG_UART_ENABLE
    if ((now - s_t_debug) >= APP_DEBUG_PERIOD_MS)
    {
        s_t_debug += APP_DEBUG_PERIOD_MS;
        Debug_Print();
    }
#endif

    Uart_ProcessRx();
    Led_Update(now);
}

/* ================================================================== */
static void Task_10ms(void)
{
    Button_Update();
    Steering_Read(&s_steer);
    Throttle_Read(&s_thr);

    if (s_comm_ok)
    {
        s_tx_div++;
        if (s_tx_div >= 2U) /* 2 x 10 ms = 20 ms periyot (0x20) */
        {
            s_tx_div = 0U;
            Uart_PublishDriverInput();
        }
    }
}

/* Encoder push button (active low). Press -> current wheel position becomes 0 deg. */
static void Button_Update(void)
{
    uint8_t level_pressed = (HAL_GPIO_ReadPin(ENC_SW_GPIO_Port, ENC_SW_Pin) == GPIO_PIN_RESET);

    if (level_pressed != s_btn_pressed)
    {
        if (++s_btn_cnt >= BTN_DEBOUNCE_TICKS)
        {
            s_btn_pressed = level_pressed;
            s_btn_cnt = 0U;
            if (s_btn_pressed)
            {
                Steering_Zero();               /* re-centre on press */
            }
        }
    }
    else
    {
        s_btn_cnt = 0U;
    }
}

static void Uart_PublishDriverInput(void)
{
    SbwSteerCmdMsg_t msg;
    uint8_t payload[SBW_STD_PAYLOAD_LEN];

    msg.steer_angle_x10   = s_steer.angle_x10;
    msg.throttle_permille = s_sensor_ok ? s_thr.permille : 0U;   /* fail-safe: no throttle */
    msg.direction         = (msg.throttle_permille > 20U) ? SBW_DIR_FORWARD : SBW_DIR_STOP;
    msg.flags             = 0U;
    msg.alive_counter     = s_tx_counter++;

    if (s_btn_pressed)     { msg.flags |= SBW_CMD_FLAG_BTN_ZERO; }
    if (s_steer.at_limit)  { msg.flags |= SBW_CMD_FLAG_STEER_LIMIT; }
    if (!s_sensor_ok)      { msg.flags |= SBW_CMD_FLAG_SENSOR_FAULT; }

    SbwProto_PackSteerCmd(&msg, payload);
    (void)UartComm_SendFrame(UART_MSG_STEER_CMD, payload, SBW_STD_PAYLOAD_LEN);
}

/* Messages coming FROM Kit 2 are handled here. */
static void Uart_ProcessRx(void)
{
    UartRxFrame_t f;
    while (UartComm_Receive(&f))
    {
        s_rx_frames++;
        switch (f.id)
        {
            case UART_MSG_SAFETY:
                (void)SbwProto_UnpackSafety(f.data, f.len, &s_rx_safety);
                break;

            case UART_MSG_DRIVE_FB:
                (void)SbwProto_UnpackDriveFb(f.data, f.len, &s_rx_drive_fb);
                break;

            default:
                break;
        }
    }
}

static void Led_Update(uint32_t now)
{
    uint8_t  healthy = (uint8_t)(s_sensor_ok && s_comm_ok);
    uint32_t period  = healthy ? LED_PERIOD_OK_MS : LED_PERIOD_ERR_MS;

    if ((now - s_t_led) >= period)
    {
        s_t_led = now;
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    }
}

/* One line per 100 ms on the ST-Link virtual COM port (115200 8N1). */
static void Debug_Print(void)
{
    static char buf[128];

    if (s_h.huart_debug->gState != HAL_UART_STATE_READY)
    {
        return;                                /* previous line still sending: skip */
    }

    int16_t a  = s_steer.angle_x10;
    char    sg = (a < 0) ? '-' : '+';
    int16_t aa = (a < 0) ? (int16_t)-a : a;

    int n = snprintf(buf, sizeof(buf),
                     "STR cnt=%ld ang=%c%d.%d cmd=%u | THR raw=%u %u.%u%% | UART3 txfail=%lu rx=%lu%s\r\n",
                     (long)s_steer.raw_counts, sg, aa / 10, aa % 10, (unsigned)s_steer.servo_cmd_deg,
                     s_thr.raw, s_thr.permille / 10U, s_thr.permille % 10U,
                     (unsigned long)UartComm_TxFailCount(), (unsigned long)s_rx_frames,
                     s_sensor_ok ? "" : " SENSOR_FAULT");

    if (n > 0)
    {
        if (n >= (int)sizeof(buf)) { n = (int)sizeof(buf) - 1; }
        (void)HAL_UART_Transmit_IT(s_h.huart_debug, (uint8_t *)buf, (uint16_t)n);
    }
}
