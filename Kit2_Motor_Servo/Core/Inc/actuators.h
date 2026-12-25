#ifndef INC_ACTUATORS_H_
#define INC_ACTUATORS_H_

#include <stdint.h>

/* SERVO (MG996R): 500-2500 us tam 180 derece donanim araligi (TIM3 PA6, PA7) */
#define Servo_HW_Min_us     500U  // 0 derece donanim alt siniri
#define Servo_Center_us     1500U // 90 derece orta (duz)
#define Servo_HW_Max_us     2500U // 180 derece donanim ust siniri

/* Tekerlek mekanik aci siniri: +/-35 derece (1500 +/- 389 us) */
#define Servo_Wheel_Max_Deg         35U
#define Servo_Wheel_Min_us          1111U // Tam sol siniri (-35 derece -> 55 deg)
#define Servo_Wheel_Max_us          1889U // Tam sag siniri (+35 derece -> 125 deg)

/* Hiz-duyarli lineer direksiyon hassasiyeti (m/dk, float yok) [REVIEW] 0..8 km/h araligina gore guncellendi:
 * 0..17 m/dk   (0..1 km/h)  -> %100 (+/-35 deg -> +/-389 us)
 * 17..133 m/dk (1..8 km/h)  -> lineer %100 -> %29
 * 133+ m/dk    (8 km/h)     -> %29 (~+/-10 deg -> +/-113 us) */
#define STEER_START_MPM     17U   // 1 km/h: bu hiza kadar %100 hassasiyet (eskiden 15)
#define STEER_FULL_MPM      133U  // 8 km/h: azami hizda sabit alt sinir (eskiden 90 = 5.4 km/h)
#define STEER_SENS_MIN_PCT  29U   // +/-10 deg / +/-35 deg ~= %29

#define Servo_Step_us       10U   // Slew-rate adim miktari (us)
#define Servo_Period_ms     5U    // Slew-rate periyodu (ms)

/* TT MOTOR: 0 ile 999 arası değer, maximum 500 alabilecek şekilde*/
#define Motor_max           500U

/* Live Expressions teshisi icin hedef ve anlik servo PWM degerleri (us) */
extern volatile uint16_t g_servo_target_us;
extern volatile uint16_t g_servo_current_us;

/*******************STRUCTURE TANIMLARI*************************/

/* motor durumlarına numara atar, tasarruflu bir kullanım*/
typedef enum {
  Motor_stop    = 0U, // 00: Serbest durus (motor enerjisiz suzulerek durur)
  Motor_forward = 1U, // 10: Ileri yon
  Motor_reverse = 2U, // 01: Geri yon
  Motor_brake   = 3U  // 11: Ani aktif fren (acil durumda motor uclari kisa devre frenlenir)
} MotorState_t;

/* diger dosyalardan (main.c ve uart_comm.c) cagrilacak fonksiyon bildirimleri (prototipler) */
void    Actuators_Init(void);
uint8_t Actuators_IsServoHealthy(void);
uint8_t Smooth_Servo(uint8_t target_cmd, uint8_t speed_mpm);
void    Motor_Set(MotorState_t dir, uint8_t speed_pct);

#endif /* INC_ACTUATORS_H_ */