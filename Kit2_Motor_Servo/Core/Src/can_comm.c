#include "can_comm.h"
#include "actuators.h"
#include "main.h"
#include "can.h"
#include "usart.h"

// CAN bus acil durum uyarısı olacagı icin volatile
volatile DrivingState_t myCar = {90U, 0U, Motor_stop, 0U, 255U, 0U, 0U};

/* Kit 3 UART alici tamponu ve durum degiskenleri (1 byte kesme ile paket yakalama) */
static uint8_t          uart_rx_byte        = 0U;
static uint8_t          uart_rx_buf[4]      = {0};
static uint8_t          uart_rx_idx         = 0U;
static volatile uint8_t kit3_bridge_pending = 0U; // 1 oldugunda UART verisi CAN 0x010'a basilir

#if HOME_TEST_MODE //evde test ederken üzeirnde oynanacak test sayıları (home test mode: 1)
volatile uint8_t test_angle = 90U; // (0 - 180)
volatile uint8_t test_gas   = 0U;  // (0 - 100)%
volatile uint8_t test_dir   = 0U;  // 0: Serbest Dur, 1: Ileri, 2: Geri
volatile uint8_t test_estop = 0U;  // 0: Normal, 1: Acil Fren
volatile uint8_t test_dist  = 50U; // (0 - 255 cm)
#endif

/* CAN filtresini açar, hatti baslatir ve RX0 kesmesini aktif eder */
void CAN_Comm_Init(void)
{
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

  // CAN RX0 kesmesine yuksek oncelik ver
  HAL_NVIC_SetPriority(USB_LP_CAN_RX0_IRQn, 1, 0);
}

/* Kit 3'ten gelecek 4 byte UART paketlerini yakalamak icin USART1 RX kesmesini baslatir */
void UART_Comm_Init(void)
{
  uart_rx_idx = 0U;
  // Acil fren UART'tan gelecegi icin USART1 kesmesine en yuksek onceligi ver
  HAL_NVIC_SetPriority(USART1_IRQn, 0, 0);
  HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1U);
}

/* Kritik bolge: CAN veya UART kesmesi myCar'i yari yolda bozmasin diye verileri primaska kopyalıyoruz.
ve bunu yaparken kesmeleri kisa sureligine kapatıyoruz*/
void CAN_Comm_GetState(DrivingState_t *out_state)
{
  uint32_t primask = __get_PRIMASK(); // Mevcut kesme durumunu yedekle
  __disable_irq();                    // Kesmeleri gecici kapat
  *out_state = myCar;                 // Veriyi guvenli sekilde kopyala
  __set_PRIMASK(primask);             // Kesmeleri eski haline dondur
}

/* Kit 3'ten UART ile gelen acil fren ve mesafe bilgisini Kit 4 (ekran) icin 0x010 CAN ID ile hatta basar */
void CAN_Bridge_Kit3_Process(void)
{
  if (kit3_bridge_pending == 0U) {
    return;
  }

  if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0U) {
    return;
  }

  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint8_t estop       = myCar.emergency_stop;
  uint8_t dist        = myCar.distance_cm;
  kit3_bridge_pending = 0U;
  __set_PRIMASK(primask);

  CAN_TxHeaderTypeDef tx_header = {0};
  uint8_t tx_data[2];
  uint32_t tx_mailbox;

  tx_header.StdId = 0x010U;       // Kit 3 acil fren ve mesafe ID'si (1. oncelik)
  tx_header.IDE   = CAN_ID_STD;   // Standart 11-bit ID
  tx_header.RTR   = CAN_RTR_DATA; // Veri paketi
  tx_header.DLC   = 2U;           // Byte 0: Acil fren, Byte 1: Mesafe (cm)

  tx_data[0] = estop;
  tx_data[1] = dist;

  HAL_CAN_AddTxMessage(&hcan, &tx_header, tx_data, &tx_mailbox);
}

/* Kit 4 ekran icin 0x030 ID'li geri bildirim paketini hatta basar */
void CAN_SendTelemetry(uint8_t applied_speed, uint8_t servo_angle, uint8_t sys_status)
{
  // gonderim kutulari (mailbox) doluysa sistemi kilitlemeden cik
  if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0U) {
    return;
  }

  CAN_TxHeaderTypeDef tx_header = {0};
  uint8_t tx_data[4];
  uint32_t tx_mailbox;

  tx_header.StdId = 0x030U;       // Kit 2 telemetri ID'si
  tx_header.IDE   = CAN_ID_STD;   // Standart 11-bit ID
  tx_header.RTR   = CAN_RTR_DATA; // Veri paketi
  tx_header.DLC   = 4U;           // 4 byte veri gonderilecek

  tx_data[0] = applied_speed; // Uygulanan gercek hiz (%0 - 50)
  tx_data[1] = servo_angle;   // Sol servo anlik acisi (45 - 135)
  tx_data[2] = servo_angle;   // Sag servo anlik acisi (45 - 135)
  tx_data[3] = sys_status;    // 0: Normal, 1: Acil Fren, 2: Safe duruş

  HAL_CAN_AddTxMessage(&hcan, &tx_header, tx_data, &tx_mailbox);
}

/* HOME_TEST_MODE = 1 iken calisir. Kit 1 (0x020) ve Kit 3 (UART) varmis gibi sahte veri basar */
void CAN_SendTestPacket(void)
{
#if HOME_TEST_MODE
  CAN_TxHeaderTypeDef sim_hdr = {0};
  uint32_t sim_mb;

  // Sahte Kit 1 paketi (0x020 - Direksiyon, gaz, yon)
  if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) > 0U) {
    uint8_t sim_kit1[3] = {test_angle, test_gas, test_dir};
    sim_hdr.StdId = 0x020U;
    sim_hdr.IDE   = CAN_ID_STD;
    sim_hdr.RTR   = CAN_RTR_DATA;
    sim_hdr.DLC   = 3U;
    HAL_CAN_AddTxMessage(&hcan, &sim_hdr, sim_kit1, &sim_mb);
  }

  // Sahte Kit 3 UART verisi (Evde Kit 3 bagli degilken Fail-Safe'e dusmemesi icin)
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  myCar.emergency_stop    = test_estop;
  myCar.distance_cm       = test_dist;
  myCar.last_rx_kit3_tick = HAL_GetTick();
  kit3_bridge_pending     = 1U;
  __set_PRIMASK(primask);
#endif
}

/* CAN hattindan yeni paket geldiginde donanim tarafindan otomatik cagrilarak kesme (ISR) calistirir */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan_ptr)
{
  CAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[8];

  if (HAL_CAN_GetRxMessage(hcan_ptr, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK) {
    if (rx_header.StdId == 0x020U && rx_header.DLC >= 3U) {
      // Kit 1 (Direksiyon + Gaz + Yon): Surus komutu paketi
      myCar.steering_angle    = rx_data[0]; // 0 - 180 derece
      myCar.gas               = rx_data[1]; // 0 - 100 %
      myCar.direction         = rx_data[2]; // 0: stop, 1: ileri, 2: geri
      myCar.last_rx_kit1_tick = HAL_GetTick(); // Paket geldi, Fail-Safe sayacini tazele
    }
  }
}

/* USART1'den her 1 byte geldiginde otomatik calisir: [0xAA][estop][dist_cm][estop^dist_cm] */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1) {
    if (uart_rx_idx == 0U) {
      // Paket baslangic baytini (0xAA) yakala
      if (uart_rx_byte == UART_HEADER_BYTE) {
        uart_rx_buf[0] = uart_rx_byte;
        uart_rx_idx    = 1U;
      }
    } else {
      uart_rx_buf[uart_rx_idx] = uart_rx_byte;
      uart_rx_idx++;

      // 4 byte tamamlandiginda checksum dogrula
      if (uart_rx_idx >= 4U) {
        uart_rx_idx = 0U;

        uint8_t estop = uart_rx_buf[1];
        uint8_t dist  = uart_rx_buf[2];
        uint8_t csum  = uart_rx_buf[3];

        if (csum == (uint8_t)(estop ^ dist)) {
          myCar.emergency_stop    = estop; // 0: normal, 1: acil fren
          myCar.distance_cm       = dist;  // engel mesafesi (cm)
          myCar.last_rx_kit3_tick = HAL_GetTick(); // Kit 3 hayatta, Fail-Safe sayacini tazele
          kit3_bridge_pending     = 1U; // CAN 0x010 koprusunu tetikle

          if (estop != 0U) {
            Motor_Set(Motor_brake, 0U); // 5 ms ana donguyu beklemeden aninda aktif fren yap
          }
        }
      }
    }

    // Bir sonraki byte icin kesmeyi tekrar kur
    HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1U);
  }
}

/* Kablo gevsemesi veya gurultude UART hata (Overrun/Framing) verirse dinlemeyi otomatik kurtarir */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1) {
    uart_rx_idx = 0U;
    HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1U);
  }
}
