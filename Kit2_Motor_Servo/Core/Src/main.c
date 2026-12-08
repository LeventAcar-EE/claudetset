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
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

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

/* SERVO: 1000 ile 2000 arası değer alabiliyor*/
/* TIM3 PA6, PA7 pinleriyle kontrol ediliyor  */
#define Servo_Min_us  1000U //0 derece 
#define Servo_Center_us  1500U //90 derece orta
#define Servo_Max_us  2000U //180 derece
#define Servo_Step_us  10U //Slewrate adım miktarı
#define Servo_Period_ms  5U //Slew
/* TT MOTOR: 0 ile 999 arası değer, maximum 500 alabilecek şekilde*/
#define Motor_max  500U 

/*******************STRUCTURE TANIMLARI*************************/

/* motor durumlarına numara atar, tasarruflu bir kullanım*/
typedef enum{
  Motor_stop = 0U,
  Motor_forward = 1U,
  Motor_reverse = 2U
} MotorState_t;

typedef struct {
  uint8_t steering_angle; // 0 -  180 derece
  uint8_t gas; // 0-100% hız
  uint8_t direction; // motorstate_t
  uint8_t emergency_stop;  // 0-1 acil fren inaktif/aktif
}DrivingState_t;

// CAN bus acil durum uyarısı olacagı icin volatile
volatile DrivingState_t myCar = {90U , 0U , Motor_stop, 0U};

/*Slew-rate teknigi*/
static void Smooth_Servo (uint8_t target_angle){ //target_angle: 0 - 180
  static uint16_t current_servo_us = Servo_Center_us;

  if (target_angle > 180U) {
    target_angle = 180U;
  }

  uint32_t target_angle_us = Servo_Min_us + (((uint32_t)target_angle * (Servo_Max_us - Servo_Min_us))/180U);
  // target_angle_us: target_angle'ın 1000-2000 e cevrilmiş hali

  /*********************** mevcut acıyı günceller******************** */
  if(current_servo_us < target_angle_us){
    uint32_t diff = target_angle_us - current_servo_us;
    if (diff > Servo_Step_us)
    current_servo_us += Servo_Step_us;
    else
    current_servo_us += diff;

  } else if (current_servo_us > target_angle_us){
    uint32_t diff = current_servo_us - target_angle_us;
    if(diff > Servo_Step_us)
    current_servo_us -= Servo_Step_us;
    else
    current_servo_us -= diff;
  }

  TIM3->CCR1 = current_servo_us; //PA6 Sol servo
  TIM3->CCR2 = current_servo_us; //PA7 Sağ
}

static void Motor_Set (MotorState_t dir, uint8_t speed_pct ){
  // dir: direction of motor               speed_pct: 0-100% speed

  if (speed_pct >100U){
    speed_pct =100U;
  }

  uint32_t gas_us = (((uint32_t)speed_pct * Motor_max) / 100U);

  // Bit set reset. 0-15 : set ,  16-31: reset
  /***************
      In1: PA8
      In2: PB10
      In3: PB4
      In4: PB5 

      In1-In2 (SAĞ TT MOTOR): ileri (10) | geri (01) | Serbest Dur (00) | Ani fren (11)
  ***************/
 if (dir == Motor_forward) {
    GPIOA->BSRR = (uint32_t)IN1_Pin; // IN1 = 1
    GPIOB->BSRR = (uint32_t)IN3_Pin | ((uint32_t)(IN2_Pin | IN4_Pin) << 16U); // IN3 = 1, IN2 & IN4 = 0
  } else if (dir == Motor_reverse) {
    GPIOA->BSRR = ((uint32_t)IN1_Pin << 16U); // IN1 = 0 (RESET)
    GPIOB->BSRR = (uint32_t)(IN2_Pin | IN4_Pin) | ((uint32_t)IN3_Pin << 16U); // IN2 & IN4 = 1, IN3 = 0
  } else { // Motor_stop veya gecersiz deger
    GPIOA->BSRR = ((uint32_t)IN1_Pin << 16U); // IN1 = 0
    GPIOB->BSRR = ((uint32_t)(IN2_Pin | IN3_Pin | IN4_Pin) << 16U); // IN2, IN3, IN4 = 0
    gas_us = 0U; // Dururken PWM hizini da kesin sifirla
  }

  TIM2->CCR1 = gas_us; // PA0 - L298N ENA (Sag Motor Hiz)
  TIM2->CCR2 = gas_us; // PA1 - L298N ENB (Sol Motor Hiz)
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
  MX_CAN_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

  //PWM kanallarini baslat
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1); // PA6 - Sol Servo
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2); // PA7 - Sag Servo
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1); // PA0 - L298N ENA
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2); // PA1 - L298N ENB

  //baslangic: servolar 90 derece merkezde, motorlar durmus
  TIM3->CCR1 = Servo_Center_us;
  TIM3->CCR2 = Servo_Center_us;
  Motor_Set(Motor_stop, 0U);
  /*
  // CAN filtresi (tum mesajlari kabul et), baslatma ve RX0 kesmesi
  CAN_FilterTypeDef can_filter = {0};
  can_filter.FilterBank           = 0;
  can_filter.FilterMode           = CAN_FILTERMODE_IDMASK;
  can_filter.FilterScale          = CAN_FILTERSCALE_32BIT;
  can_filter.FilterIdHigh         = 0x0000;
  can_filter.FilterIdLow          = 0x0000;
  can_filter.FilterMaskIdHigh     = 0x0000;
  can_filter.FilterMaskIdLow      = 0x0000;
  can_filter.FilterFIFOAssignment = CAN_RX_FIFO0;
  can_filter.FilterActivation     = ENABLE;

  if (HAL_CAN_ConfigFilter(&hcan, &can_filter) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_CAN_Start(&hcan) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
    Error_Handler();
  }
  */
  

  // 5 ms periyot takibi icin ilk zaman damgasi
  uint32_t last_servo_tick = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    uint32_t now = HAL_GetTick();

    if ((now - last_servo_tick) >= Servo_Period_ms) {
      last_servo_tick = now;

      // Kritik bolge: CAN kesmesi myCar'i yari yolda bozmasin diye kopyalarken kesmeleri kisa sure kapat
      DrivingState_t local_car;
      uint32_t primask = __get_PRIMASK();
      __disable_irq();
      local_car = myCar;
      __set_PRIMASK(primask);

      // Direksiyon servosunu hedef aciya yumusakca yaklastir
      Smooth_Servo(local_car.steering_angle);

      // Acil fren aktifse motoru aninda durdur, degilse gelen komutu uygula
      if (local_car.emergency_stop != 0U) {
        Motor_Set(Motor_stop, 0U);
      } else {
        Motor_Set((MotorState_t)local_car.direction, local_car.gas);
      }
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_TIM2|RCC_PERIPHCLK_TIM34;
  PeriphClkInit.Tim2ClockSelection = RCC_TIM2CLK_HCLK;
  PeriphClkInit.Tim34ClockSelection = RCC_TIM34CLK_HCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan_ptr)
{
  CAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[8];

  if (HAL_CAN_GetRxMessage(hcan_ptr, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK) {
    if (rx_header.DLC >= 4U) {
      myCar.steering_angle = rx_data[0]; // 0 - 180 derece
      myCar.gas            = rx_data[1]; // 0 - 100 %
      myCar.direction      = rx_data[2]; // 0: stop, 1: ileri, 2: geri
      myCar.emergency_stop = rx_data[3]; // 0: normal, 1: acil fren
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
