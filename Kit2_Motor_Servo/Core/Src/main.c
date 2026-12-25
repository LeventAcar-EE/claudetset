/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "actuators.h" // Servo ve TT motor surucu modulu
#include "uart_comm.h" // UART haberlesme (USART3 Kit1, UART4 Kit3, UART5 Kit4)
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ---------------- Hiz olcumu (FC-33 / LM393, PC0 EXTI) [REVIEW] yeniden yazildi ----------------
 * Aracin hiz araligi 0..8 km/h  =  0..133 m/dk  (1 km/h = 16.67 m/dk).
 * Teker: 65 mm cap -> cevre = pi * 65 = 204.2 mm. Disk: 20 yarik.
 *   m/dk = darbe * 60000 * 0.2042 / (20 * gecen_ms) = darbe * 12252 / (20 * gecen_ms)
 * 8 km/h = 133 m/dk = 653 rpm = 218 darbe/s (darbeler arasi 4.6 ms) -> 500 ms'de ~109 darbe. */
#define SPEED_DISK_SLOTS          20U    /* Enkoder diskindeki delik/yarik sayisi */
#define WHEEL_CIRCUM_MM_X10       2042U  /* pi * 65 mm * 10 = 204.2 mm (tam sayi hesap) */
#define SPEED_CALC_PERIOD_MS      500U   /* 500 ms'de bir RPM ve m/dk hesabi */
#define SPEED_DEBOUNCE_MS         2U     /* [REVIEW] 4 -> 2 ms: 8 km/h'de darbeler 4.6 ms arali, 4 ms sinira cok yakindi */
#define SPEED_MAX_MPM             133U   /* 8 km/h: aracin azami hizi (m/dk) */
#define AEB_MIN_SPEED_MPM         20U    /* Acil fren yalnizca hiz >= 20 m/dk (1.2 km/h) iken sert fren */
#define SPEED_SENSOR_STALL_TICKS  3U     /* 3 x 500 ms = 1.5 sn motor aktifken 0 darbe -> hiz arizasi */
/* Hiz sensoru arizaliyken hiz uygulanan gucten tahmin edilir: applied_speed 50 (tam gaz) = 8 km/h */
#define SPEED_EST_MPM_AT_FULL     SPEED_MAX_MPM

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

static volatile uint32_t g_speed_pulse_count  = 0U;
static volatile uint32_t g_last_pulse_tick    = 0U;
static volatile uint32_t g_measured_rpm       = 0U;
static volatile uint8_t  g_measured_m_per_min = 0U;
static uint8_t           s_speed_sensor_fault = 0U; /* [REVIEW] main() icinden buraya tasindi */
static uint8_t           s_speed_stall_cnt    = 0U;
volatile uint8_t         g_fault_flags        = 0U;
volatile uint8_t         g_test_fault_mask    = 0U; /* Live Expressions ile ariza bit testi (normalde 0) */
volatile uint8_t         g_effective_mpm      = 0U; /* [REVIEW] YENI: direksiyon/fren icin kullanilan hiz (Live Expressions) */
#if HOME_TEST_MODE
volatile uint8_t         test_speed_mpm       = 0U; /* [REVIEW] YENI: masada hassasiyet testi; 0 = sensor, >0 = bu hiz kullanilir */
#endif

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* [REVIEW] YENI: 500 ms'de bir darbe sayisindan RPM ve m/dk hesaplar (float yok), hiz sensoru arizasini izler.
 * applied_speed: motora uygulanan guc (0..50). */
static void Speed_Process(uint32_t now, uint8_t applied_speed)
{
  static uint32_t last_speed_tick = 0U;
  uint32_t elapsed_ms = now - last_speed_tick;
  if (elapsed_ms < SPEED_CALC_PERIOD_MS) {
    return;
  }
  last_speed_tick = now;

  /* Darbe sayacini kesmeye karsi korumali oku ve sifirla */
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint32_t pulses = g_speed_pulse_count;
  g_speed_pulse_count = 0U;
  __set_PRIMASK(primask);

  uint32_t denom = SPEED_DISK_SLOTS * elapsed_ms;
  /* RPM = darbe * 60000 / (yarik * gecen_ms) */
  g_measured_rpm = (pulses * 60000U) / denom;
  /* m/dk = darbe * 6 * 2042 / (yarik * gecen_ms), yuvarlamali */
  uint32_t m_per_min = ((pulses * 6U * WHEEL_CIRCUM_MM_X10) + (denom / 2U)) / denom;
  if (m_per_min > 255U) {
    m_per_min = 255U;
  }
  g_measured_m_per_min = (uint8_t)m_per_min;

  /* Motor surulurken 1.5 sn boyunca 0 darbe -> hiz sensoru kopuk/arizali */
  if ((applied_speed >= 10U) && (pulses == 0U)) {
    if (s_speed_stall_cnt < SPEED_SENSOR_STALL_TICKS) {
      s_speed_stall_cnt++;
    }
    if (s_speed_stall_cnt >= SPEED_SENSOR_STALL_TICKS) {
      s_speed_sensor_fault = 1U;
    }
  } else {
    s_speed_stall_cnt    = 0U;
    s_speed_sensor_fault = 0U;
  }
}
/* [REVIEW] YENI: direksiyon hassasiyeti ve acil fren icin hiz. Sensor arizaliysa hizi uygulanan gucten tahmin eder
   (eskiden ariza = 0 m/dk -> yuksek hizda tam hassasiyet ve acil fren hic devreye girmiyordu). */
static uint8_t Kit2_EffectiveSpeed(uint8_t measured_mpm, uint8_t sensor_fault, uint8_t applied_speed)
{
  uint8_t mpm = measured_mpm;
  if (sensor_fault != 0U) {
    uint32_t est = ((uint32_t)applied_speed * SPEED_EST_MPM_AT_FULL) / 50U;
    mpm = (uint8_t)((est > 255U) ? 255U : est);
  }
#if HOME_TEST_MODE
  if (test_speed_mpm != 0U) {
    mpm = test_speed_mpm;
  }
#endif
  g_effective_mpm = mpm;
  return mpm;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART3_UART_Init();
  MX_UART4_Init();
  MX_UART5_Init();
  /* USER CODE BEGIN 2 */

  Actuators_Init(); // PWM kanallarini baslat, servolari 90 dereceye al, motorlari durdur
  UartComm_Init();  // USART3 (Kit 1), UART4 (Kit 3) ve UART5 (Kit 4) kesmelerini baslat

  // 5 ms periyot takibi icin ilk zaman damgasi
  uint32_t last_servo_tick = HAL_GetTick();
  // 50 ms telemetri takibi icin ilk zaman damgasi
  uint32_t last_tx_tick    = HAL_GetTick();

  // Kit 4'e gonderilecek anlik durum degiskenleri
  uint8_t  current_angle      = 90U;
  uint8_t  applied_speed      = 0U;
  uint8_t  sys_status         = SBW_SYS_FAILSAFE;
  uint8_t  fault_flags        = 0U;


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
    {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

      uint32_t now = HAL_GetTick();

      // Kit 3'ten UART4 ile yeni veri geldiyse vakit kaybetmeden UART5 (0x10 -> Kit 4) hattina bas
      UartComm_BridgeKit3_Process(fault_flags);

      // Acil fren yalnizca hiz >= 20 m/dk iken 5 ms beklemeden aninda devreye girer
      // [REVIEW] DEGISTI: g_measured_m_per_min yerine etkin hiz (sensor arizasinda tahmin)
      if ((myCar.emergency_stop != 0U) &&
          (Kit2_EffectiveSpeed(g_measured_m_per_min, s_speed_sensor_fault, applied_speed) >= AEB_MIN_SPEED_MPM)) {
        Motor_Set(Motor_brake, 0U);
        applied_speed = 0U;
        sys_status    = SBW_SYS_ESTOP;
      }

      // 1) Her 5 ms'de bir servo + motor + Fail-Safe + ariza bitmask kontrolu
      if ((now - last_servo_tick) >= Servo_Period_ms) {
        last_servo_tick = now;

        // Kritik bolge korumali kopya: myCar verisini guvenle local_car'a al
        DrivingState_t local_car;
        UartComm_GetState(&local_car);

        // Zamani kopyadan sonra oku: araya giren yeni paket (now - tick) farkini eksiye dusurup sahte Fail-Safe yapmasin
        now = HAL_GetTick();

        uint8_t speed_mpm    = Kit2_EffectiveSpeed(g_measured_m_per_min, s_speed_sensor_fault, applied_speed); // [REVIEW] DEGISTI: etkin hiz
        uint8_t kit1_timeout = (local_car.kit1_rx_valid == 0U) ||
                               ((now - local_car.last_rx_kit1_tick) >= FailSafe_Timeout_ms);
        uint8_t kit3_timeout = (local_car.kit3_rx_valid == 0U) ||
                               ((now - local_car.last_rx_kit3_tick) >= FailSafe_Timeout_ms);

        // Hiz-duyarli lineer direksiyon hassasiyeti ile servoyu hedef aciya yumusakca yaklastir
        current_angle = Smooth_Servo(local_car.steering_angle, speed_mpm);

        // Acil fren yalnizca speed >= 20 m/dk iken aktif, 200 ms paket gelmediyse Fail-Safe'e gec, degilse sur
        if ((local_car.emergency_stop != 0U) && (speed_mpm >= AEB_MIN_SPEED_MPM)) {
          Motor_Set(Motor_brake, 0U);
          applied_speed = 0U;
          sys_status    = SBW_SYS_ESTOP;
        } else if ((local_car.emergency_stop != 0U) && (local_car.direction == Motor_forward)) {
          // [REVIEW] YENI: 20 m/dk altinda engel varken ileri surus engellenir (motor durur, geri vitese izin var).
          // Eskiden bu durumda motor normal suruluyordu: yavas giden arac engele carpabiliyordu.
          Motor_Set(Motor_stop, 0U);
          applied_speed = 0U;
          sys_status    = SBW_SYS_ESTOP;
        } else if (kit1_timeout || kit3_timeout) {
          Motor_Set(Motor_stop, 0U);
          applied_speed = 0U;
          sys_status    = SBW_SYS_FAILSAFE;
        } else {
          Motor_Set((MotorState_t)local_car.direction, local_car.gas);
          if ((local_car.direction == Motor_forward) || (local_car.direction == Motor_reverse)) {
            // Motor_max %50 sinirli oldugu icin gercek uygulanan guc gazin yarisidir
            applied_speed = (uint8_t)(local_car.gas / 2U);
          } else {
            applied_speed = 0U;
          }
          sys_status = SBW_SYS_NORMAL;
        }

        // Kit 4 LCD sari ariza bitmaski (Bit 0: Direksiyon, Bit 1: Gaz/Hiz, Bit 3: Servo)
        uint8_t new_faults = 0U;
        if (kit1_timeout || ((local_car.kit1_flags & SBW_CMD_FLAG_SENSOR_FAULT) != 0U)) {
          new_faults |= (uint8_t)(KIT2_FAULT_BIT_STEERING | KIT2_FAULT_BIT_THROTTLE);
        }
        if (s_speed_sensor_fault != 0U) {
          new_faults |= KIT2_FAULT_BIT_THROTTLE;
        }
        if (!Actuators_IsServoHealthy()) {
          new_faults |= KIT2_FAULT_BIT_SERVO;
        }
        if (kit3_timeout) {
          new_faults |= KIT2_FAULT_BIT_DISTANCE;
        }
        fault_flags   = (uint8_t)(new_faults | g_test_fault_mask);
        g_fault_flags = fault_flags;
      }

      // 2) Her 500 ms'de bir hiz (RPM, m/dk) hesabi ve hiz sensoru ariza kontrolu [REVIEW] fonksiyona tasindi
      Speed_Process(now, applied_speed);

      // 3) Her 50 ms'de bir UART5 telemetri yayini (0x20, 0x21 ve 100 ms'de bir 0x30 + 0x10)
      if ((now - last_tx_tick) >= Telemetry_Period_ms) {
        last_tx_tick = now;
        UartComm_SendTestPacket();
        UartComm_SendTelemetry(applied_speed, g_measured_m_per_min, current_angle, sys_status, fault_flags);
      }
    }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL8;
  RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART3|RCC_PERIPHCLK_UART4
                              |RCC_PERIPHCLK_UART5|RCC_PERIPHCLK_TIM2
                              |RCC_PERIPHCLK_TIM34;
  PeriphClkInit.Usart3ClockSelection = RCC_USART3CLKSOURCE_PCLK1;
  PeriphClkInit.Uart4ClockSelection = RCC_UART4CLKSOURCE_PCLK1;
  PeriphClkInit.Uart5ClockSelection = RCC_UART5CLKSOURCE_PCLK1;
  PeriphClkInit.Tim2ClockSelection = RCC_TIM2CLK_HCLK;
  PeriphClkInit.Tim34ClockSelection = RCC_TIM34CLK_HCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == SPEED_SENSOR_Pin) {
    uint32_t now = HAL_GetTick();
    if ((now - g_last_pulse_tick) >= SPEED_DEBOUNCE_MS) {
      g_last_pulse_tick = now;
      g_speed_pulse_count++;
    }
  }
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
