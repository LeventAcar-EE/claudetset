/**
 * @file    test_console.h
 * @brief   [TEST] YENI DOSYA - Kit2 masa testi: PC'den hiz/aci girisi + Live Expressions degiskenleri.
 *
 *  Sadece HOME_TEST_MODE = 1 iken derlenir (can_comm.h).
 *  PC baglantisi: Nucleo USB (ST-Link sanal COM, USART2 PA2/PA3), 115200 8N1.
 *  Terminal (CubeIDE Console > Command Shell Console, PuTTY, Tera Term...) komutlari, Enter ile:
 *     v <-100..100>  hiz (gaz %): + ileri, - geri, 0 dur      ornek: v 40
 *     a <-140..140>  simit acisi (derece, + = sag)            ornek: a -140
 *     f <0|1>        1: sabit 3.1:1 oran, 0: hiza bagli oran
 *     e <0|1>        sahte Kit3 acil fren
 *     d <0..255>     sahte Kit3 engel mesafesi (cm)
 *     s              hepsini sifirla (hiz 0, aci 0)
 *  Her 200 ms bir durum satiri basar.
 */
#ifndef INC_TEST_CONSOLE_H_
#define INC_TEST_CONSOLE_H_

#include <stdint.h>
#include "can_comm.h"

#if HOME_TEST_MODE

/* ---- Live Expressions'ta izlenecek degiskenler (sadece okunur) ---- */
extern volatile int16_t  dbg_steer_deg_x10;      /* Kit2'nin CAN'dan aldigi simit acisi (0.1 derece)     */
extern volatile uint16_t dbg_speed_permille;     /* hiz kaynagi cikisi 0..1000 (FC-33 veya gaz tahmini)  */
extern volatile uint16_t dbg_ratio_x10;          /* uygulanan direksiyon orani x10 (31 = 3.1:1)          */
extern volatile int16_t  dbg_target_tire_x10;    /* hedef tekerlek acisi (0.1 derece, +/-450)            */
extern volatile uint16_t dbg_servo_us;           /* servoya giden darbe genisligi (TIM3 CCR1, 1250..1750) */
extern volatile int16_t  dbg_tire_deg_x10;       /* darbe genisliginden tekerlek acisi (0.1 derece)      */
extern volatile uint16_t dbg_motor_ccr;          /* L298N ENA/ENB PWM (TIM2 CCR1, 0..500, fren 999)      */
extern volatile uint8_t  dbg_motor_dir;          /* 0 dur, 1 ileri, 2 geri                               */
extern volatile uint8_t  dbg_applied_speed;      /* motora uygulanan guc % (0..50)                        */
extern volatile uint8_t  dbg_sys_status;         /* 0 normal, 1 acil fren, 2 fail-safe                    */

void TestConsole_Init(void);
/* Ana donguden her turda cagrilir (bloklamaz) */
void TestConsole_Process(uint32_t now_ms);
/* 5 ms servo dongusunun sonunda cagrilir: dbg_ degiskenlerini doldurur */
void TestConsole_UpdateDebug(int16_t steer_x10, uint16_t speed_permille, uint16_t ratio_x10,
                             uint8_t servo_cmd, uint8_t motor_dir, uint8_t applied_speed,
                             uint8_t sys_status);

#endif /* HOME_TEST_MODE */
#endif /* INC_TEST_CONSOLE_H_ */
