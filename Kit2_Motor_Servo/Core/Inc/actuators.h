#ifndef INC_ACTUATORS_H_
#define INC_ACTUATORS_H_

#include <stdint.h>

/* SERVO: 1000 ile 2000 arası değer alabiliyor*/
/* TIM3 PA6 (CH1, sol), PA4 (CH2, sag) pinleriyle kontrol ediliyor  */ /* [REVIEW] yorum duzeltildi: PA7 -> PA4 */
#define Servo_Min_us        1000U //0 derece
#define Servo_Center_us     1500U //90 derece orta
#define Servo_Max_us        2000U //180 derece
#define Servo_Wheel_Min_us  1306U // Tekerlek sasiye carpmasin diye tam sol siniri (-35 derece -> 1306 us) [REVIEW] 1250 (-45) -> 1306 (-35): 1500 - 35*250/45
#define Servo_Wheel_Max_us  1694U // Tekerlek sasiye carpmasin diye tam sag siniri (+35 derece -> 1694 us) [REVIEW] 1750 (+45) -> 1694 (+35)
#define Servo_Step_us       10U   //Slewrate adım miktarı
#define Servo_Period_ms     5U    //Slew

/* TT MOTOR: 0 ile 999 arası değer, maximum 500 alabilecek şekilde*/
#define Motor_max           500U

/*******************STRUCTURE TANIMLARI*************************/

/* motor durumlarına numara atar, tasarruflu bir kullanım*/
typedef enum {
  Motor_stop    = 0U, // 00: Serbest durus (motor enerjisiz suzulerek durur)
  Motor_forward = 1U, // 10: Ileri yon
  Motor_reverse = 2U, // 01: Geri yon
  Motor_brake   = 3U  // 11: Ani aktif fren (acil durumda motor uclari kisa devre frenlenir)
} MotorState_t;

/* diger dosyalardan (main.c ve can_comm.c) cagrilacak fonksiyon bildirimleri (prototipler) */
void    Actuators_Init(void);
uint8_t Smooth_Servo(uint8_t target_angle);
void    Motor_Set(MotorState_t dir, uint8_t speed_pct);

#endif /* INC_ACTUATORS_H_ */