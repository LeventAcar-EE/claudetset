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
#include <stdio.h>
#include <string.h>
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
/* ===================== TEST VE GUVENLIK AYARLARI ===================== */
#define HOME_TEST_MODE       1U  // 1: Evde test (USART2 PC log + Live Expressions), 0: Arac uzeri (Sadece Kit 2)
#define SIMULATE_SENSOR      0U  // 1: HC-SR04 takili degilken test_distance_cm ile simule et, 0: Gercek sensor

#define DANGER_DIST_CM       20U // 20 cm ve alti -> Acil Fren + Buzzer
#define FILTER_SAMPLES       5U  // Gurultu onleme icin hareketli ortalama pencere boyutu
#define FAST_ESTOP_HITS      2U  // Ardisik 2 ham tehlike olcumunde ortalamayi beklemeden E-stop
#define ECHO_TIMEOUT_LIMIT   5U  // Arka arkaya 5 tetikte echo gelmezse sensor arizasi -> E-stop
#define MEASURE_PERIOD_MS    40U // 40 ms'de bir olcum ve Kit 2'ye UART gonderimi (25 Hz)
#define UART_HEADER_BYTE     0xAAU

/* Kesme (ISR) ile main arasinda paylasilan degiskenler (ders slaytlarina uygun volatile) */
static volatile uint32_t ic_val1         = 0U;
static volatile uint32_t ic_val2         = 0U;
static volatile uint8_t  is_first_edge   = 1U;
static volatile uint16_t raw_echo_us     = 0U;
static volatile uint8_t  echo_ready_flag = 0U;

/* Live Expressions'tan canli izleyebilecegin global durum degiskenleri */
volatile uint8_t g_distance_cm    = 255U; // Filtrelenmis guncel mesafe (cm)
volatile uint8_t g_emergency_stop = 0U;   // 0: Normal, 1: Acil Fren
volatile uint8_t g_sensor_fault   = 0U;   // 0: Normal, 1: Echo yok (sensor kopuk/arizali)
volatile uint8_t g_uart_tx_buf[4] = {0};  // Kit 2'ye giden son 4 byte paket

#if (HOME_TEST_MODE && SIMULATE_SENSOR)
/* Sensor takili degilken Live Expressions'tan bu sayiyi degistirip Buzzer/UART test edebilirsin */
volatile uint8_t test_distance_cm = 50U;
#endif

/* TIM4 sayacini (1 MHz = 1 us) kullanarak kilitlenmeden 10 us TRIG darbesi uretir */
static void HCSR04_Trigger(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  is_first_edge   = 1U;
  echo_ready_flag = 0U;
  __set_PRIMASK(primask);

  /* BSRR ile hizli pin surme: TRIG = HIGH */
  TRIG_GPIO_Port->BSRR = (uint32_t)TRIG_Pin;

  uint16_t start_us = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
  while ((uint16_t)(__HAL_TIM_GET_COUNTER(&htim4) - start_us) < 10U) {
    /* 10 mikrosaniye bekle */
  }

  /* BSRR ust 16 bit ile TRIG = LOW */
  TRIG_GPIO_Port->BSRR = ((uint32_t)TRIG_Pin << 16U);
}

/* 5 olcumluk hareketli ortalama filtresi (sensordeki ani sicramalari temizler) */
static uint8_t Distance_FilterAvg(uint8_t new_sample)
{
  static uint8_t  buf[FILTER_SAMPLES] = {100U, 100U, 100U, 100U, 100U};
  static uint8_t  idx = 0U;
  static uint16_t sum = 500U;

  sum -= buf[idx];
  buf[idx] = new_sample;
  sum += new_sample;

  idx++;
  if (idx >= FILTER_SAMPLES) {
    idx = 0U;
  }

  return (uint8_t)(sum / FILTER_SAMPLES);
}

/* Buzzer (BC547) ve yesil LED (PA5) kontrolu */
static void Safety_SetOutputs(uint8_t emergency_active)
{
  if (emergency_active != 0U) {
    BUZZER_GPIO_Port->BSRR = (uint32_t)BUZZER_Pin; // BC547 iletime gecer -> 5V Buzzer oter
    LD2_GPIO_Port->BSRR    = (uint32_t)LD2_Pin;    // Yesil LED yanar
  } else {
    BUZZER_GPIO_Port->BSRR = ((uint32_t)BUZZER_Pin << 16U); // Buzzer susar
    LD2_GPIO_Port->BSRR    = ((uint32_t)LD2_Pin << 16U);    // LED soner
  }
}

/* Kit 2'ye USART1 uzerinden 4 byte paket gonderir */
static void UART_SendToKit2(uint8_t estop, uint8_t dist_cm)
{
  uint8_t frame[4];
  frame[0] = UART_HEADER_BYTE;
  frame[1] = estop;
  frame[2] = dist_cm;
  frame[3] = (uint8_t)(estop ^ dist_cm); // XOR Checksum

  /* Live Expressions izlemesi icin global tampona kopyala */
  g_uart_tx_buf[0] = frame[0];
  g_uart_tx_buf[1] = frame[1];
  g_uart_tx_buf[2] = frame[2];
  g_uart_tx_buf[3] = frame[3];

  HAL_UART_Transmit(&huart1, frame, 4U, 10U);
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
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
    /* Baslangic guvenligi: TRIG ve Buzzer kesinlikle LOW */
    TRIG_GPIO_Port->BSRR = ((uint32_t)TRIG_Pin << 16U);
    Safety_SetOutputs(0U);

    /* TIM4 Input Capture kesmesini baslat (HC-SR04 ECHO pini) */
    HAL_TIM_IC_Start_IT(&htim4, TIM_CHANNEL_1);

    uint32_t last_measure_tick = HAL_GetTick();
    uint8_t  missed_echo_cnt   = 0U;
    uint8_t  danger_hit_cnt    = 0U;
    uint8_t  echo_seen_cycle   = 0U;
    uint8_t  trigger_started   = 0U;
    /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  uint32_t now = HAL_GetTick();

	      /* 1) Yeni ECHO olcumu ISR tarafindan yakalandiysa mesafeyi hesapla ve filtrele */
	      if (echo_ready_flag != 0U) {
	        uint32_t primask = __get_PRIMASK();
	        __disable_irq();
	        uint16_t pulse_us = raw_echo_us;
	        echo_ready_flag   = 0U;
	        __set_PRIMASK(primask);

	        /* Ses hizi: mesafe (cm) = sure (us) / 58 */
	        uint16_t dist = pulse_us / 58U;
	        if (dist > 255U) {
	          dist = 255U;
	        }

	        echo_seen_cycle = 1U;
	        missed_echo_cnt = 0U;
	        g_sensor_fault  = 0U;

	        /* Ardisik 2 ham olcum <= DANGER_DIST_CM ise 5'li ortalamayi beklemeden acil fren */
	        if ((dist > 0U) && (dist <= DANGER_DIST_CM)) {
	          if (danger_hit_cnt < FAST_ESTOP_HITS) {
	            danger_hit_cnt++;
	          }
	        } else {
	          danger_hit_cnt = 0U;
	        }

	        uint8_t avg_dist = Distance_FilterAvg((uint8_t)dist);
	        g_distance_cm = (danger_hit_cnt >= FAST_ESTOP_HITS) ? (uint8_t)dist : avg_dist;
	      }

	      /* 2) Her 40 ms'de bir guvenlik karari ver, Kit 2'ye UART bas ve yeni olcumu tetikle */
	      if ((now - last_measure_tick) >= MEASURE_PERIOD_MS) {
	        last_measure_tick = now;

	  #if (HOME_TEST_MODE && SIMULATE_SENSOR)
	        /* Sensor olmadan evde yazilim testi */
	        g_distance_cm  = test_distance_cm;
	        g_sensor_fault = 0U;
	        danger_hit_cnt = 0U;
	  #else
	        /* Onceki tetikten beri echo gelmediyse timeout sayacini artir */
	        if (trigger_started != 0U) {
	          if (echo_seen_cycle == 0U) {
	            if (missed_echo_cnt < ECHO_TIMEOUT_LIMIT) {
	              missed_echo_cnt++;
	            }
	            if (missed_echo_cnt >= ECHO_TIMEOUT_LIMIT) {
	              g_sensor_fault = 1U;
	              g_distance_cm  = 0U;
	              danger_hit_cnt = 0U;
	            }
	          }
	        }
	        echo_seen_cycle = 0U;
	        trigger_started = 1U;

	        /* Gercek HC-SR04 sensorunu tetikle */
	        HCSR04_Trigger();
	  #endif

	        /* Sensor arizasi, ardisik 2 ham tehlike veya filtrelenmis <= 20 cm -> Acil Fren */
	        if ((g_sensor_fault != 0U) ||
	            (danger_hit_cnt >= FAST_ESTOP_HITS) ||
	            ((g_distance_cm > 0U) && (g_distance_cm <= DANGER_DIST_CM))) {
	          g_emergency_stop = 1U;
	        } else {
	          g_emergency_stop = 0U;
	        }

	        Safety_SetOutputs(g_emergency_stop);
	        UART_SendToKit2(g_emergency_stop, g_distance_cm);

	  #if HOME_TEST_MODE
	        /* Evde testte PC seri terminaline (USART2 - 115200 bps) okunabilir log bas */
	        char dbg_msg[64];
	        int len = snprintf(dbg_msg, sizeof(dbg_msg),
	                           "Mesafe: %3u cm | Acil Fren: %u | Paket: %02X %02X %02X %02X\r\n",
	                           g_distance_cm, g_emergency_stop,
	                           g_uart_tx_buf[0], g_uart_tx_buf[1], g_uart_tx_buf[2], g_uart_tx_buf[3]);
	        if (len > 0) {
	          HAL_UART_Transmit(&huart2, (uint8_t *)dbg_msg, (uint16_t)len, 10U);
	        }
	  #endif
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
}

/* USER CODE BEGIN 4 */
/* HC-SR04 ECHO pininde yukselen ve dusen kenar yakalandiginda otomatik calisir */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if ((htim->Instance == TIM4) && (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)) {
    if (is_first_edge != 0U) {
      /* Yukselen kenar (ECHO basladi): ilk zaman damgasini kaydet */
      ic_val1       = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
      is_first_edge = 0U;
    } else {
      /* Dusen kenar (ECHO bitti): 16-bit tasma (overflow) dahil farki hesapla */
      ic_val2         = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
      raw_echo_us     = (uint16_t)(ic_val2 - ic_val1);
      is_first_edge   = 1U;
      echo_ready_flag = 1U;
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
