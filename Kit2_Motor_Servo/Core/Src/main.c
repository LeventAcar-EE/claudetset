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
#include "can.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "actuators.h" // Servo ve TT motor surucu modulu
#include "can_comm.h"  // CAN haberlesme ve kesme modulu
#include "speed_sensor.h" // [REVIEW] YENI: hiz kaynagi (FC-33 veya gazdan tahmin)
#include "steer_ratio.h"  // [REVIEW] YENI: hiza bagli degisken direksiyon orani
#include "test_console.h" // [TEST] YENI: PC'den hiz/aci girisi + Live Expressions degiskenleri
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_CAN_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  Actuators_Init(); // PWM kanallarini baslat, servolari 90 dereceye al, motorlari durdur
  CAN_Comm_Init();  // CAN filtresini ve RX0 kesmesini aktif et
  UART_Comm_Init(); // Kit 3'ten gelecek 4 byte UART paketleri icin USART1 kesmesini baslat
  SpeedSensor_Init(); // [REVIEW] YENI: FC-33 (PB6 EXTI) veya gazdan hiz tahmini baslat
#if HOME_TEST_MODE
  TestConsole_Init(); // [TEST] YENI: USART2 (ST-Link sanal COM) 115200 komut satiri
#endif

  // 5 ms periyot takibi icin ilk zaman damgasi
  uint32_t last_servo_tick = HAL_GetTick();
  // 50 ms telemetri takibi icin ilk zaman damgasi
  uint32_t last_tx_tick    = HAL_GetTick();

  // Kit 4'e (0x030) gonderilecek anlik durum degiskenleri
  uint8_t  current_angle   = 90U;
  uint8_t  applied_speed   = 0U;
  uint8_t  sys_status      = 0U;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    uint32_t now = HAL_GetTick();

    // Kit 3'ten UART ile yeni veri geldiyse vakit kaybetmeden CAN 0x010 (Kit 4) hattina bas
    CAN_Bridge_Kit3_Process();

#if HOME_TEST_MODE
    TestConsole_Process(now); // [TEST] YENI: PC komutlarini oku, 200 ms durum satiri bas
#endif

    // 1) Her 5 ms'de bir servo + motor + Fail-Safe kontrolu
    if ((now - last_servo_tick) >= Servo_Period_ms) {
      last_servo_tick = now;

      // Kritik bolge korumali kopya: myCar verisini guvenle local_car'a al
      DrivingState_t local_car;
      CAN_Comm_GetState(&local_car);

      // Direksiyon servosunu hedef aciya yumusakca yaklastir ve anlik aciyi kaydet
      // [REVIEW] DEGISTI: eskiden Smooth_Servo(local_car.steering_angle) -> sabit 4:1 oran.
      // Simdi hiz olculur/tahmin edilir, orana cevrilir ve servo komutu buna gore hesaplanir.
      SpeedSensor_Update(now, applied_speed);
      uint16_t steer_ratio_x10 = SteerRatio_GetX10(SpeedSensor_GetPermille());
#if HOME_TEST_MODE
      if (test_force_fixed_ratio != 0U) { steer_ratio_x10 = STEER_RATIO_FIXED_X10; } // [TEST] YENI: sabit 3.1:1
      uint8_t servo_cmd = SteerRatio_ToServoCmd(local_car.steer_angle_x10, steer_ratio_x10); // [TEST] komut ayri degiskene alindi
      current_angle = Smooth_Servo(servo_cmd);
#else
      current_angle = Smooth_Servo(SteerRatio_ToServoCmd(local_car.steer_angle_x10, steer_ratio_x10));
#endif

      // Acil fren aktifse motoru aninda durdur, 200 ms paket gelmediyse Fail-Safe'e gec, degilse sur
      if (local_car.emergency_stop != 0U) {
        Motor_Set(Motor_brake, 0U);
        applied_speed = 0U;
        sys_status    = 1U; // Acil Fren
      } else if (((now - local_car.last_rx_kit1_tick) >= FailSafe_Timeout_ms) ||
                 ((now - local_car.last_rx_kit3_tick) >= FailSafe_Timeout_ms)) {
        Motor_Set(Motor_stop, 0U);
        applied_speed = 0U;
        sys_status    = 2U; // Fail-Safe (200 ms paket gelmedi)
      } else {
        Motor_Set((MotorState_t)local_car.direction, local_car.gas);
        if (local_car.direction == Motor_stop) {
          applied_speed = 0U;
        } else {
          // Motor_max %50 sinirli oldugu icin gercek uygulanan guc gazin yarisidir
          applied_speed = (uint8_t)(local_car.gas / 2U);
        }
        sys_status = 0U; // Normal
      }

#if HOME_TEST_MODE
      // [TEST] YENI: Live Expressions / terminal icin dbg_ degiskenlerini guncelle
      uint8_t motor_dir = (sys_status == 1U) ? 3U : ((sys_status == 2U) ? 0U : local_car.direction);
      TestConsole_UpdateDebug(local_car.steer_angle_x10, SpeedSensor_GetPermille(), steer_ratio_x10,
                              servo_cmd, motor_dir, applied_speed, sys_status);
#endif
    }

    // Her 50 ms'de bir 0x030 telemetri yayini (evde test modunda sahte 0x020 ve 0x010 dahil)
    if ((now - last_tx_tick) >= Telemetry_Period_ms) {
      last_tx_tick = now;
      CAN_SendTestPacket();
      CAN_SendTelemetry(applied_speed, current_angle, sys_status);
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
  /* [REVIEW] HSI -> HSE BYPASS: ST-Link'in 8 MHz kristal saati (MCO) kullaniliyor.
     HSI +/-%1 sapabiliyor; CAN bit ayari dugum basina ~%0.3 tolere ediyor. Frekans degismedi (64 MHz). */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1|RCC_PERIPHCLK_TIM2
                              |RCC_PERIPHCLK_TIM34;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
  PeriphClkInit.Tim2ClockSelection = RCC_TIM2CLK_HCLK;
  PeriphClkInit.Tim34ClockSelection = RCC_TIM34CLK_HCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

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
