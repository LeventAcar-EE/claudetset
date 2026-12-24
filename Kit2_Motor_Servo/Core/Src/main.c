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
#define SPEED_DISK_SLOTS      20U     /* Enkoder diskindeki delik/yarık sayısı */
#define SPEED_CALC_PERIOD_MS  500U    /* 500 ms'de bir RPM / km/h hesabı */
#define SPEED_DEBOUNCE_MS     4U      /* Elektriksel gürültü filtresi */
#define WHEEL_DIAMETER_M      0.065f  /* Tekerlek çapı (metre, örn. 6.5 cm TT tekerlek) */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

static volatile uint32_t g_speed_pulse_count = 0U;
static volatile uint32_t g_last_pulse_tick   = 0U;
static volatile uint32_t g_measured_rpm      = 0U;
static volatile uint8_t  g_measured_kmh      = 0U;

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

  // Kit 4'e (0x030) gonderilecek anlik durum degiskenleri
  uint8_t  current_angle   = 90U;
  uint8_t  applied_speed   = 0U;
  uint8_t  sys_status      = 0U;

  uint32_t last_speed_tick = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
    {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

      uint32_t now = HAL_GetTick();

      // Kit 3'ten UART4 ile yeni veri geldiyse vakit kaybetmeden UART5 (0x10 -> Kit 4) hattina bas
      UartComm_BridgeKit3_Process();

      // Acil fren bayragi aktifse 5 ms beklemeden aninda frenle (Motor_Set sadece main icinde cagrilir, ISR yarisi yok)
      if (myCar.emergency_stop != 0U) {
        Motor_Set(Motor_brake, 0U);
        applied_speed = 0U;
        sys_status    = 1U; // SBW_SYS_ESTOP (Acil Fren)
      }

      // 1) Her 5 ms'de bir servo + motor + Fail-Safe kontrolu
      if ((now - last_servo_tick) >= Servo_Period_ms) {
        last_servo_tick = now;

        // Kritik bolge korumali kopya: myCar verisini guvenle local_car'a al
        DrivingState_t local_car;
        UartComm_GetState(&local_car);

        // Zamani kopyadan sonra oku: araya giren yeni paket (now - tick) farkini eksiye dusurup sahte Fail-Safe yapmasin
        now = HAL_GetTick();

        // Direksiyon servosunu hedef aciya yumusakca yaklastir ve anlik aciyi kaydet
        current_angle = Smooth_Servo(local_car.steering_angle);

        // Acil fren aktifse motoru aninda durdur, 200 ms paket gelmediyse Fail-Safe'e gec, degilse sur
        if (local_car.emergency_stop != 0U) {
          Motor_Set(Motor_brake, 0U);
          applied_speed = 0U;
          sys_status    = 1U; // SBW_SYS_ESTOP (Acil Fren)
        } else if (((now - local_car.last_rx_kit1_tick) >= FailSafe_Timeout_ms) ||
                   ((now - local_car.last_rx_kit3_tick) >= FailSafe_Timeout_ms)) {
          Motor_Set(Motor_stop, 0U);
          applied_speed = 0U;
          sys_status    = 2U; // SBW_SYS_FAILSAFE (200 ms paket gelmedi)
        } else {
          Motor_Set((MotorState_t)local_car.direction, local_car.gas);
          if (local_car.direction == Motor_stop) {
            applied_speed = 0U;
          } else {
            // Motor_max %50 sinirli oldugu icin gercek uygulanan guc gazin yarisidir
            applied_speed = (uint8_t)(local_car.gas / 2U);
          }
          sys_status = 0U; // SBW_SYS_NORMAL
        }
      }

      // 2) Her 500 ms'de bir LM393 darbe sayisindan RPM ve km/h hesapla
      if ((now - last_speed_tick) >= SPEED_CALC_PERIOD_MS) {
        uint32_t elapsed_ms = now - last_speed_tick;
        last_speed_tick = now;

        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        uint32_t pulses = g_speed_pulse_count;
        g_speed_pulse_count = 0U;
        __set_PRIMASK(primask);

        /* RPM = (darbe / delik_sayisi) * (60000 / gecen_sure_ms) */
        uint32_t rpm = (pulses * 60000U) / (SPEED_DISK_SLOTS * elapsed_ms);
        g_measured_rpm = rpm;

        /* km/h = RPM * (pi * cap_m) * (60 / 1000) */
        float kmh_f = (float)rpm * 3.1415926f * WHEEL_DIAMETER_M * 0.06f;
        if (kmh_f > 255.0f) {
          kmh_f = 255.0f;
        }
        g_measured_kmh = (uint8_t)(kmh_f + 0.5f);
      }

      // 3) Her 50 ms'de bir UART5 telemetri yayini (0x20, 0x21 ve 100 ms'de bir 0x30)
      if ((now - last_tx_tick) >= Telemetry_Period_ms) {
        last_tx_tick = now;
        UartComm_SendTestPacket();
        UartComm_SendTelemetry(applied_speed, (uint8_t)g_measured_kmh, current_angle, sys_status);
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
