#include "can_comm.h"
#include "actuators.h"
#include "main.h"
#include "can.h"

// CAN bus acil durum uyarısı olacagı icin volatile
volatile DrivingState_t myCar = {90U, 0U, Motor_stop, 0U, 0U, 0U};

#if HOME_TEST_MODE //evde test ederken üzeirnde oynanacak test sayıları (home test mode: 1)
volatile uint8_t test_angle = 90U; // (0 - 180)
volatile uint8_t test_gas   = 0U;  // (0 - 100)%
volatile uint8_t test_dir   = 0U;  // 0: Serbest Dur, 1: Ileri, 2: Geri
volatile uint8_t test_estop = 0U;  // 0: Normal, 1: Acil Fren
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

  // Acil fren paketine yüksek öncelik (RX0)
  HAL_NVIC_SetPriority(USB_LP_CAN_RX0_IRQn, 1, 0);
}

/* Kritik bolge: CAN kesmesi myCar'i yari yolda bozmasin diye verileri primaska kopyalıyoruz.
ve bunu yaparken kesmeleri kisa sureligine kapatıyoruz*/
void CAN_Comm_GetState(DrivingState_t *out_state)
{
  uint32_t primask = __get_PRIMASK(); // Mevcut kesme durumunu yedekle
  __disable_irq();                    // Kesmeleri gecici kapat
  *out_state = myCar;                 // Veriyi guvenli sekilde kopyala
  __set_PRIMASK(primask);             // Kesmeleri eski haline dondur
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

/* HOME_TEST_MODE = 1 iken calisir. Kit 1 (0x020) ve Kit 3 (0x010) varmis gibi kendi kendine paket yollar */
void CAN_SendTestPacket(void)
{
#if HOME_TEST_MODE
  CAN_TxHeaderTypeDef sim_hdr = {0};
  uint32_t sim_mb;

  // Sahte Kit 1 paketi (0x020 - Sadece direksiyon)
  if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) > 0U) {
    uint8_t sim_kit1[1] = {test_angle};
    sim_hdr.StdId = 0x020U;
    sim_hdr.IDE   = CAN_ID_STD;
    sim_hdr.RTR   = CAN_RTR_DATA;
    sim_hdr.DLC   = 1U;
    HAL_CAN_AddTxMessage(&hcan, &sim_hdr, sim_kit1, &sim_mb);
  }

  // Sahte Kit 3 paketi (0x010 - Acil fren, gaz, yon)
  if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) > 0U) {
    uint8_t sim_kit3[3] = {test_estop, test_gas, test_dir};
    sim_hdr.StdId = 0x010U;
    sim_hdr.IDE   = CAN_ID_STD;
    sim_hdr.RTR   = CAN_RTR_DATA;
    sim_hdr.DLC   = 3U;
    HAL_CAN_AddTxMessage(&hcan, &sim_hdr, sim_kit3, &sim_mb);
  }
#endif
}

/* CAN hattindan yeni paket geldiginde donanim tarafindan otomatik cagrilarak kesme (ISR) calistirir */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan_ptr)
{
  CAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[8];

  if (HAL_CAN_GetRxMessage(hcan_ptr, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK) {
    if (rx_header.StdId == 0x010U && rx_header.DLC >= 3U) {
      // Kit 3 (mesafe sensörü + gaz/fren): Acil fren, gaz ve yon paketi
      myCar.emergency_stop    = rx_data[0]; // 0: normal, 1: acil fren
      myCar.gas               = rx_data[1]; // 0 - 100 %
      myCar.direction         = rx_data[2]; // 0: stop, 1: ileri, 2: geri
      myCar.last_rx_kit3_tick = HAL_GetTick(); // Paket geldi, Fail-Safe sayacini tazele
      if (rx_data[0] != 0U) {
        Motor_Set(Motor_brake, 0U); // 5 ms ana donguyu beklemeden aninda aktif fren yap
      }
    } else if (rx_header.StdId == 0x020U && rx_header.DLC >= 1U) {
      // Kit 1 direksiyon : Direksiyon acisi paketi
      myCar.steering_angle    = rx_data[0]; // 0 - 180 derece
      myCar.last_rx_kit1_tick = HAL_GetTick(); // Paket geldi, Fail-Safe sayacini tazele
    }
  }
}