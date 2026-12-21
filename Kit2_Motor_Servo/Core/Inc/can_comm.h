#ifndef INC_CAN_COMM_H_
#define INC_CAN_COMM_H_

#include <stdint.h>

/* Evde test icin 1, fiziksel hat icin 0 */
#define HOME_TEST_MODE      1U  /* [TEST] Test_Kit2_Kit4 dalinda 1: Kit1/Kit3 yokken PC/Live Expressions ile surulur */

/* CAN haberlesme ve guvenlik sureleri */
#define Telemetry_Period_ms 50U   // kit 4 e 0x030 paketi gönderme frekansı
#define FailSafe_Timeout_ms 200U  // 200 ms boyunca 0x020 veya Kit 3 UART gelmezse kablo koptu sayip dur

/* Kit 3 -> Kit 2 UART paket baslangic bayti (4 byte: 0xAA, estop, dist_cm, checksum) */
#define UART_HEADER_BYTE    0xAAU

typedef struct {
  uint8_t  steering_angle;    // 0 -  180 derece dönebilen servo, ama 45-135 kullanılacak (Kit 1 -> 0x020 Byte 0)
  uint8_t  gas;               // 0-100% hız (Kit 1 -> 0x020 Byte 1)
  uint8_t  direction;         // motorstate_t (Kit 1 -> 0x020 Byte 2)
  uint8_t  emergency_stop;    // 0-1 acil fren inaktif/aktif (Kit 3 -> UART Byte 1)
  uint8_t  distance_cm;       // 0-255 cm engel mesafesi (Kit 3 -> UART Byte 2)
  uint32_t last_rx_kit1_tick; // Son 0x020 (Kit 1) paketinin gelis zamani.
  uint32_t last_rx_kit3_tick; // Son UART (Kit 3) paketinin gelis zamani.
  int16_t  steer_angle_x10;   // [REVIEW] YENI: Kit 1'in ham simit acisi (0.1 derece, + = sag). Degisken oran icin gerekli.
} DrivingState_t;

// CAN bus acil durum uyarısı olacagı icin volatile.
extern volatile DrivingState_t myCar;

#if HOME_TEST_MODE //evde test ederken değiştirilecek değerler
extern volatile int16_t  test_steer_deg;          /* [TEST] simit acisi, derece (-140..+140, + = sag)      */
extern volatile int8_t   test_speed;              /* [TEST] gaz %, + ileri / - geri / 0 dur (-100..+100)   */
extern volatile uint8_t  test_force_fixed_ratio;  /* [TEST] 1: hizdan bagimsiz sabit 3.1:1 oran            */
extern volatile uint8_t  test_estop;
extern volatile uint8_t  test_dist;
extern volatile uint32_t dbg_rx_kit1_count;       /* [TEST] Kit2'nin aldigi gecerli 0x100 sayisi           */
#endif

/* CAN ve UART modulunun disariya actigi fonksiyonlar */
void CAN_Comm_Init(void);
void UART_Comm_Init(void);
void CAN_Comm_GetState(DrivingState_t *out_state);
void CAN_Bridge_Kit3_Process(void);
void CAN_SendTelemetry(uint8_t applied_speed, uint8_t servo_angle, uint8_t sys_status);
void CAN_SendTestPacket(void);

#endif /* INC_CAN_COMM_H_ */
