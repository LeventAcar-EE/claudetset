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
#define HOME_TEST_MODE      0
#define SIMULATE_SENSOR     0

#define DANGER_DIST_CM      20
#define FILTER_SAMPLES      5
#define FAST_ESTOP_HITS     2
#define ECHO_TIMEOUT_LIMIT  5
#define MEASURE_PERIOD_MS   40
#define UART_HEADER_BYTE    0xAA

/* TIM4 input capture ISR degiskenleri */
static volatile uint32_t ic_val1 = 0;
static volatile uint32_t ic_val2 = 0;
static volatile uint8_t is_first_edge = 1;
static volatile uint16_t raw_echo_us = 0;
static volatile uint8_t echo_ready_flag = 0;

volatile uint8_t g_distance_cm = 255;
volatile uint8_t g_emergency_stop = 0;
volatile uint8_t g_sensor_fault = 0;
volatile uint8_t g_uart_tx_buf[4] = {0};

#if (HOME_TEST_MODE && SIMULATE_SENSOR)
volatile uint8_t test_distance_cm = 50;
#endif

/* 10 us HC-SR04 trigger darbesi (TIM4 = 1 MHz) */
static void HCSR04_Trigger(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  is_first_edge = 1;
  echo_ready_flag = 0;
  __set_PRIMASK(primask);

  TRIG_GPIO_Port->BSRR = (uint32_t)TRIG_Pin;

  uint16_t start_us = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
  while ((uint16_t)(__HAL_TIM_GET_COUNTER(&htim4) - start_us) < 10) {
  }

  TRIG_GPIO_Port->BSRR = ((uint32_t)TRIG_Pin << 16);
}

/* 5 orneklik hareketli ortalama */
static uint8_t Distance_FilterAvg(uint8_t new_sample)
{
  static uint8_t buf[FILTER_SAMPLES] = {100, 100, 100, 100, 100};
  static uint8_t idx = 0;
  static uint16_t sum = 500;

  sum -= buf[idx];
  buf[idx] = new_sample;
  sum += new_sample;

  idx++;
  if (idx >= FILTER_SAMPLES) {
    idx = 0;
  }

  return (uint8_t)(sum / FILTER_SAMPLES);
}

static void Safety_SetOutputs(uint8_t emergency_active)
{
  if (emergency_active) {
    BUZZER_GPIO_Port->BSRR = (uint32_t)BUZZER_Pin;
    LD2_GPIO_Port->BSRR = (uint32_t)LD2_Pin;
  } else {
    BUZZER_GPIO_Port->BSRR = ((uint32_t)BUZZER_Pin << 16);
    LD2_GPIO_Port->BSRR = ((uint32_t)LD2_Pin << 16);
  }
}

/* Kit 2 paketi: [0xAA, estop, dist_cm, checksum] */
static void UART_SendToKit2(uint8_t estop, uint8_t dist_cm)
{
  uint8_t frame[4];
  frame[0] = UART_HEADER_BYTE;
  frame[1] = estop;
  frame[2] = dist_cm;
  frame[3] = (uint8_t)(estop ^ dist_cm);

  g_uart_tx_buf[0] = frame[0];
  g_uart_tx_buf[1] = frame[1];
  g_uart_tx_buf[2] = frame[2];
  g_uart_tx_buf[3] = frame[3];

  HAL_UART_Transmit(&huart1, frame, 4, 10);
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
  TRIG_GPIO_Port->BSRR = ((uint32_t)TRIG_Pin << 16);
  Safety_SetOutputs(0);

  HAL_TIM_IC_Start_IT(&htim4, TIM_CHANNEL_1);

  uint32_t last_measure_tick = HAL_GetTick();
  uint8_t missed_echo_cnt = 0;
  uint8_t danger_hit_cnt = 0;
  uint8_t echo_seen_cycle = 0;
  uint8_t trigger_started = 0;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();

    if (echo_ready_flag) {
      uint32_t primask = __get_PRIMASK();
      __disable_irq();
      uint16_t pulse_us = raw_echo_us;
      echo_ready_flag = 0;
      __set_PRIMASK(primask);

      /* mesafe (cm) = sure (us) / 58 */
      uint16_t dist = pulse_us / 58;
      if (dist > 255) {
        dist = 255;
      }

      echo_seen_cycle = 1;
      missed_echo_cnt = 0;
      g_sensor_fault = 0;

      if (dist <= DANGER_DIST_CM) {
        if (danger_hit_cnt < FAST_ESTOP_HITS) {
          danger_hit_cnt++;
        }
      } else {
        danger_hit_cnt = 0;
      }

      uint8_t avg_dist = Distance_FilterAvg((uint8_t)dist);
      g_distance_cm = (danger_hit_cnt >= FAST_ESTOP_HITS) ? (uint8_t)dist : avg_dist;
    }

    if ((now - last_measure_tick) >= MEASURE_PERIOD_MS) {
      last_measure_tick = now;

#if (HOME_TEST_MODE && SIMULATE_SENSOR)
      g_distance_cm = test_distance_cm;
      g_sensor_fault = 0;
      danger_hit_cnt = 0;
#else
      if (trigger_started) {
        if (!echo_seen_cycle) {
          if (missed_echo_cnt < ECHO_TIMEOUT_LIMIT) {
            missed_echo_cnt++;
          }
          if (missed_echo_cnt >= ECHO_TIMEOUT_LIMIT) {
            g_sensor_fault = 1;
            g_distance_cm = 0;
            danger_hit_cnt = 0;
          }
        }
      }
      echo_seen_cycle = 0;
      trigger_started = 1;

      HCSR04_Trigger();
#endif

      if (g_sensor_fault || (danger_hit_cnt >= FAST_ESTOP_HITS) || (g_distance_cm <= DANGER_DIST_CM)) {
        g_emergency_stop = 1;
      } else {
        g_emergency_stop = 0;
      }

      Safety_SetOutputs(g_emergency_stop);
      UART_SendToKit2(g_emergency_stop, g_distance_cm);

#if HOME_TEST_MODE
      char dbg_msg[64];
      int len = snprintf(dbg_msg, sizeof(dbg_msg),
                         "Mesafe: %3u cm | Acil Fren: %u | Paket: %02X %02X %02X %02X\r\n",
                         g_distance_cm, g_emergency_stop,
                         g_uart_tx_buf[0], g_uart_tx_buf[1], g_uart_tx_buf[2], g_uart_tx_buf[3]);
      if (len > 0) {
        HAL_UART_Transmit(&huart2, (uint8_t *)dbg_msg, (uint16_t)len, 10);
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
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if ((htim->Instance == TIM4) && (htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)) {
    if (is_first_edge) {
      ic_val1 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
      is_first_edge = 0;
    } else {
      ic_val2 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
      raw_echo_us = (uint16_t)(ic_val2 - ic_val1);
      is_first_edge = 1;
      echo_ready_flag = 1;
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
