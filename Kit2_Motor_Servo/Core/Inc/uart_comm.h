/**
 * @file    uart_comm.h
 * @brief   Kit 2 (STM32F303RE) merkezi UART haberlesme modulu (115200 bps, 8N1).
 *          - USART3 (PB10/PB11) : Kit 1 <-> Kit 2 (uart_protocol.h cercevesi)
 *          - UART4  (PC10/PC11) : Kit 3 -> Kit 2  (mevcut 4 byte paket)
 *          - UART5  (PC12/PD2)  : Kit 2 <-> Kit 4 (uart_protocol.h cercevesi)
 */
#ifndef UART_COMM_H
#define UART_COMM_H

#include "main.h"
#include "../../../Ortak/uart_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef HOME_TEST_MODE
#define HOME_TEST_MODE          1U
#endif

#ifndef Servo_Period_ms
#define Servo_Period_ms         5U
#endif

#ifndef FailSafe_Timeout_ms
#define FailSafe_Timeout_ms     200U
#endif

#ifndef Telemetry_Period_ms
#define Telemetry_Period_ms     50U
#endif

#ifndef UART_HEADER_BYTE
#define UART_HEADER_BYTE        0xAAU
#endif

typedef struct
{
    uint8_t  steering_angle;
    uint8_t  gas;
    uint8_t  direction;
    uint8_t  emergency_stop;
    uint8_t  distance_cm;
    uint32_t last_rx_kit1_tick;
    uint32_t last_rx_kit3_tick;
} DrivingState_t;

extern volatile DrivingState_t myCar;

#if HOME_TEST_MODE
extern volatile uint8_t test_angle;
extern volatile uint8_t test_gas;
extern volatile uint8_t test_dir;
extern volatile uint8_t test_estop;
extern volatile uint8_t test_dist;
#endif

void    UartComm_Init(void);
void    UartComm_GetState(DrivingState_t *out_state);
void    UartComm_BridgeKit3_Process(void);
void    UartComm_SendTelemetry(uint8_t applied_speed_pct,
                               uint8_t measured_kmh,
                               uint8_t servo_angle,
                               uint8_t sys_status);
void    UartComm_SendTestPacket(void);
uint8_t UartComm_GetAiFeedback(SbwAiFeedbackMsg_t *out_ai, uint32_t *out_tick);

#ifdef __cplusplus
}
#endif

#endif /* UART_COMM_H */
