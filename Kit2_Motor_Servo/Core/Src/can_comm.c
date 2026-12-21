#include "can_comm.h"
#include "../../../Ortak/can_protocol.h"
#include "actuators.h"
#include "main.h"
#include "can.h"
#include "usart.h"

// CAN bus acil durum uyarısı olacagı icin volatile
volatile DrivingState_t myCar = {90U, 0U, Motor_stop, 0U, 255U, 0U, 0U, 0}; // [REVIEW] sona steer_angle_x10 = 0 (merkez) eklendi

/* Kit 3 UART alici tamponu ve durum degiskenleri (1 byte kesme ile paket yakalama) */
static uint8_t          uart_rx_byte        = 0U;
static uint8_t          uart_rx_buf[4]      = {0};
static uint8_t          uart_rx_idx         = 0U;
static volatile uint8_t kit3_bridge_pending = 0U; // 1 oldugunda UART verisi CAN 0x010'a basilir
static uint8_t          s_cnt_safety  = 0U;
static uint8_t          s_cnt_drive   = 0U;
static uint8_t          s_cnt_tlm     = 0U;
static uint8_t          s_tlm_div     = 0U;

#if HOME_TEST_MODE //evde test ederken üzeirnde oynanacak test sayıları (home test mode: 1)
/* [TEST] DEGISTI: test_angle (0..180) / test_gas / test_dir yerine dogrudan derece ve isaretli hiz */
volatile int16_t  test_steer_deg         = 0;  // simit acisi derece (-140..+140, + = sag)
volatile int8_t   test_speed             = 0;  // gaz % (-100..+100): + ileri, - geri, 0 dur
volatile uint8_t  test_force_fixed_ratio = 0U; // 1: sabit 3.1:1 oran (hiz etkisiz)
volatile uint32_t dbg_rx_kit1_count      = 0U; // gecerli 0x100 sayaci (CAN yolu calisiyor mu?)
volatile uint8_t test_estop = 0U;  // 0: Normal, 1: Acil Fren
volatile uint8_t test_dist  = 50U; // (0 - 255 cm)
#endif

/* CAN filtresini açar, hatti baslatir ve RX0 kesmesini aktif eder */
void CAN_Comm_Init(void)
{
  // CAN filtresi: 16-bit ID-List ile yalnizca Kit 1 komutunu (0x100) kabul et
  CAN_FilterTypeDef can_filter = {0};
  can_filter.FilterBank           = 0;
  can_filter.FilterMode           = CAN_FILTERMODE_IDLIST;
  can_filter.FilterScale          = CAN_FILTERSCALE_16BIT;
  can_filter.FilterIdHigh         = (uint16_t)(CAN_ID_STEER_CMD << 5);
  can_filter.FilterIdLow          = (uint16_t)(CAN_ID_STEER_CMD << 5);
  can_filter.FilterMaskIdHigh     = (uint16_t)(CAN_ID_STEER_CMD << 5);
  can_filter.FilterMaskIdLow      = (uint16_t)(CAN_ID_STEER_CMD << 5);
  can_filter.FilterFIFOAssignment = CAN_RX_FIFO0;
  can_filter.FilterActivation     = ENABLE;

  if (HAL_CAN_ConfigFilter(&hcan, &can_filter) != HAL_OK) {
    Error_Handler();
  }
#if HOME_TEST_MODE
  /* [REVIEW] YENI: Normal modda kart kendi gonderdigi sahte paketi alamaz (bxCAN kendi cercevesini almaz)
     ve ACK veren baska dugum yoksa hata sayaci artar. Test modunda otomatik Loopback'e al.
     HAL_CAN_Init sonrasi CAN hala init modunda oldugu icin BTR burada yazilabilir. */
  hcan.Instance->BTR |= CAN_BTR_LBKM;
#endif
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
  uint8_t tx_data[SBW_CAN_DLC_STD];
  uint32_t tx_mailbox;

  SbwSafetyMsg_t safety = {0};
  safety.emergency_stop   = estop;
  safety.fault_flags      = (estop != 0U) ? SBW_FAULT_ACTUATOR : 0U;
  safety.obstacle_dist_cm = dist;
  safety.source_node      = SBW_NODE_KIT3_SENSOR;
  safety.alive_counter    = s_cnt_safety++;
  SbwProto_PackSafety(&safety, tx_data);

  tx_header.StdId = CAN_ID_SAFETY_EMERGENCY;
  tx_header.IDE   = CAN_ID_STD;
  tx_header.RTR   = CAN_RTR_DATA;
  tx_header.DLC   = SBW_CAN_DLC_STD;

  HAL_CAN_AddTxMessage(&hcan, &tx_header, tx_data, &tx_mailbox);
}

/* Kit 1 & Kit 4 icin 0x110 (50 ms) ve Kit 4 icin 0x300 (100 ms) telemetri paketlerini basar */
void CAN_SendTelemetry(uint8_t applied_speed, uint8_t servo_angle, uint8_t sys_status)
{
  if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0U) {
    return;
  }

  CAN_TxHeaderTypeDef tx_header = {0};
  uint8_t tx_data[SBW_CAN_DLC_STD];
  uint32_t tx_mailbox;

  SbwDriveFbMsg_t fb = {0};
  fb.wheel_angle_x10   = (int16_t)(((int16_t)servo_angle - 90) * 10);
  fb.applied_speed_pct = applied_speed;
  fb.left_servo_deg    = servo_angle;
  fb.right_servo_deg   = servo_angle;
  fb.sys_status        = sys_status;
  fb.alive_counter     = s_cnt_drive++;
  SbwProto_PackDriveFb(&fb, tx_data);

  tx_header.StdId = CAN_ID_DRIVE_FB;
  tx_header.IDE   = CAN_ID_STD;
  tx_header.RTR   = CAN_RTR_DATA;
  tx_header.DLC   = SBW_CAN_DLC_STD;
  HAL_CAN_AddTxMessage(&hcan, &tx_header, tx_data, &tx_mailbox);

  /* Her 2. cagrida (100 ms) 0x300 ek telemetri paketi yayinla */
  s_tlm_div++;
  if (s_tlm_div >= 2U && HAL_CAN_GetTxMailboxesFreeLevel(&hcan) > 0U) {
    s_tlm_div = 0U;

    SbwTelemetryMsg_t tlm = {0};
    tlm.speed_kmh        = SbwProto_SpeedPctToKmh(applied_speed);
    tlm.obstacle_dist_cm = myCar.distance_cm;
    tlm.motor_direction  = myCar.direction;
    tlm.status_flags     = 0U;
    if (myCar.emergency_stop != 0U) { tlm.status_flags |= SBW_TLM_FLAG_ESTOP; }
    if (sys_status == SBW_SYS_FAILSAFE) { tlm.status_flags |= SBW_TLM_FLAG_FAILSAFE; }
    tlm.alive_counter    = s_cnt_tlm++;
    SbwProto_PackTelemetry(&tlm, tx_data);

    tx_header.StdId = CAN_ID_TELEMETRY_EXT;
    HAL_CAN_AddTxMessage(&hcan, &tx_header, tx_data, &tx_mailbox);
  }
}

/* HOME_TEST_MODE = 1 iken calisir. Kit 1 (0x020) ve Kit 3 (UART) varmis gibi sahte veri basar */
void CAN_SendTestPacket(void)
{
#if HOME_TEST_MODE
  CAN_TxHeaderTypeDef sim_hdr = {0};
  uint32_t sim_mb;

  // Sahte Kit 1 paketi (0x100 STEER_CMD - Direksiyon, gaz, yon) [REVIEW] yorum 0x020 -> 0x100
  if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) > 0U) {
    /* [REVIEW] DEGISTI: eski format (0x020, 3 bayt) filtreye takiliyordu -> fail-safe.
       Simdi Kit 1 ile ayni STEER_CMD (0x100, 8 bayt, checksum) paketi gonderiliyor. */
    static uint8_t sim_cnt = 0U;
    SbwSteerCmdMsg_t sim = {0};
    /* [TEST] DEGISTI: simit acisi derece cinsinden, Kit1 yazilim siniri +/-140 ile kirpilir */
    int16_t steer_deg = test_steer_deg;
    if (steer_deg >  140) { steer_deg =  140; }
    if (steer_deg < -140) { steer_deg = -140; }
    int16_t spd = test_speed;
    if (spd >  100) { spd =  100; }
    if (spd < -100) { spd = -100; }
    sim.steer_angle_x10   = (int16_t)(steer_deg * 10);                       // derece -> 0.1 derece
    sim.throttle_permille = (uint16_t)((spd < 0) ? -spd : spd) * 10U;        // %  -> 0..1000
    sim.direction         = (spd > 0) ? 1U : ((spd < 0) ? 2U : 0U);          // 1 ileri, 2 geri, 0 dur
    sim.alive_counter     = sim_cnt++;
    uint8_t sim_kit1[SBW_CAN_DLC_STD];
    SbwProto_PackSteerCmd(&sim, sim_kit1);
    sim_hdr.StdId = CAN_ID_STEER_CMD;
    sim_hdr.IDE   = CAN_ID_STD;
    sim_hdr.RTR   = CAN_RTR_DATA;
    sim_hdr.DLC   = SBW_CAN_DLC_STD;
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

  while (HAL_CAN_GetRxFifoFillLevel(hcan_ptr, CAN_RX_FIFO0) > 0U) {
    if (HAL_CAN_GetRxMessage(hcan_ptr, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) {
      break;
    }

    if (rx_header.IDE == CAN_ID_STD && rx_header.StdId == CAN_ID_STEER_CMD) {
      SbwSteerCmdMsg_t cmd;
      if (SbwProto_UnpackSteerCmd(rx_data, (uint8_t)rx_header.DLC, &cmd)) {
        /* -1800..+1800 (0.1 deg) -> 0..180 servo derecesi (90 = merkez) */
        int16_t servo_deg = (int16_t)(90 + (cmd.steer_angle_x10 / 20));
        if (servo_deg < 0)   { servo_deg = 0; }
        if (servo_deg > 180) { servo_deg = 180; }

        myCar.steering_angle    = (uint8_t)servo_deg;
        myCar.steer_angle_x10   = cmd.steer_angle_x10; // [REVIEW] YENI: ham aci, oran main.c'de hiza gore uygulanir
        myCar.gas               = (uint8_t)(cmd.throttle_permille / 10U);
        myCar.direction         = cmd.direction;
        myCar.last_rx_kit1_tick = HAL_GetTick();
#if HOME_TEST_MODE
        dbg_rx_kit1_count++; // [TEST] YENI
#endif
      }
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

        // [REVIEW] DEGISTI: estop <= 1 kontrolu eklendi. Mesafe 170 cm (0xAA) iken baslik baytina yanlis
        // senkron olunca checksum tesaduen tutup estop = 0xAA (sahte acil fren) okunabiliyordu.
        if ((estop <= 1U) && (csum == (uint8_t)(estop ^ dist))) {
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
