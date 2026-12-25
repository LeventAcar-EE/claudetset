/**
 * @file    uart_comm.c
 * @brief   Kit 2 (STM32F303RE) USART3 (Kit 1), UART4 (Kit 3) ve UART5 (Kit 4) surucusu.
 */
#include "uart_comm.h"
#include "actuators.h"
#include "usart.h"

#define UART_TX_QUEUE_LEN       8U
#define UART_TX_QUEUE_MASK      (UART_TX_QUEUE_LEN - 1U)

/* Kit 3 paketi ~0.35 ms surer ve 40 ms'de bir gelir: daha uzun bosluk = yeni paket basi */
#define KIT3_BYTE_GAP_MS        5U

typedef struct
{
    uint8_t data[SBW_UART_MAX_FRAME_LEN];
    uint8_t len;
} UartTxItem_t;

/* Aracin anlik durumu */
volatile DrivingState_t myCar = {90U, 0U, Motor_stop, 0U, 255U, 0U, 0U, 0U, 0U, 0U};

/* Kit 1 (USART3) uart_protocol.h alici degiskenleri */
static uint8_t          s_kit1_rx_byte      = 0U;
static SbwUartParser_t  s_kit1_parser;

/* Kit 3 (UART4) mevcut 4 byte alici degiskenleri */
static uint8_t          s_kit3_rx_byte      = 0U;
static uint8_t          s_kit3_rx_buf[4]    = {0};
static uint8_t          s_kit3_rx_idx       = 0U;
static uint32_t         s_kit3_last_rx_tick = 0U;
static volatile uint8_t kit3_bridge_pending = 0U;

/* Kit 4 (UART5) parser ve non-blocking TX kuyrugu */
static uint8_t          s_kit4_rx_byte      = 0U;
static SbwUartParser_t  s_kit4_parser;

static UartTxItem_t     s_txq[UART_TX_QUEUE_LEN];
static uint8_t          s_tx_active[SBW_UART_MAX_FRAME_LEN];
static volatile uint8_t s_tx_head           = 0U;
static volatile uint8_t s_tx_tail           = 0U;
static volatile uint8_t s_tx_busy           = 0U;
static volatile uint32_t s_tx_drop_count    = 0U;

/* Son direksiyon komutu (Kit 4'e iletmek icin) */
static volatile SbwSteerCmdMsg_t s_last_steer_cmd = {0};

/* Ileride Kit 4'ten gelecek AI geri bildirimi (0x40) */
static volatile SbwAiFeedbackMsg_t s_ai_fb           = {0};
static volatile uint32_t           s_last_rx_ai_tick = 0U;
static volatile uint8_t            s_has_ai_fb       = 0U;

/* Canli sayaclar ve telemetri bolucu */
static uint8_t s_cnt_safety = 0U;
static uint8_t s_cnt_steer  = 0U;
static uint8_t s_cnt_drive  = 0U;
static uint8_t s_cnt_tlm    = 0U;
static uint8_t s_tlm_div    = 0U;

#if HOME_TEST_MODE
volatile uint8_t test_angle = 90U; /* 0 - 180 */
volatile uint8_t test_gas   = 0U;  /* 0 - 100 % */
volatile uint8_t test_dir   = 0U;  /* 0: Dur, 1: Ileri, 2: Geri */
volatile uint8_t test_estop = 0U;  /* 0: Normal, 1: Acil Fren */
volatile uint8_t test_dist  = 50U; /* 0 - 255 cm */
#endif

/* TX kuyrugundaki siradaki cerceveyi baslatir (IRQ kapali veya TX callback icinden cagrilir) */
static void Uart5_KickTx(void)
{
    if (s_tx_busy != 0U || s_tx_tail == s_tx_head) {
        return;
    }

    uint8_t len = s_txq[s_tx_tail].len;
    for (uint8_t i = 0U; i < len; i++) {
        s_tx_active[i] = s_txq[s_tx_tail].data[i];
    }
    s_tx_tail = (uint8_t)((s_tx_tail + 1U) & UART_TX_QUEUE_MASK);
    s_tx_busy = 1U;

    if (HAL_UART_Transmit_IT(&huart5, s_tx_active, len) != HAL_OK) {
        s_tx_busy = 0U;
    }
}

/* Payload'i uart_protocol.h cercevesine sarip UART5 TX kuyruguna ekler */
static uint8_t Uart5_QueueFrame(uint8_t msg_id, const uint8_t *payload, uint8_t len)
{
    uint8_t frame[SBW_UART_MAX_FRAME_LEN];
    uint8_t frame_len = SbwUart_PackFrame(msg_id, payload, len, frame);
    if (frame_len == 0U) {
        return 0U;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    uint8_t next = (uint8_t)((s_tx_head + 1U) & UART_TX_QUEUE_MASK);
    if (next == s_tx_tail) {
        s_tx_drop_count++;
        __set_PRIMASK(primask);
        return 0U;
    }

    for (uint8_t i = 0U; i < frame_len; i++) {
        s_txq[s_tx_head].data[i] = frame[i];
    }
    s_txq[s_tx_head].len = frame_len;
    s_tx_head = next;

    Uart5_KickTx();
    __set_PRIMASK(primask);
    return 1U;
}

void UartComm_Init(void)
{
    SbwUart_ParserInit(&s_kit1_parser);
    s_kit3_rx_idx = 0U;
    SbwUart_ParserInit(&s_kit4_parser);

    /* NVIC_PRIORITYGROUP_4: Acil fren UART4'ten geldigi icin en yuksek preemption onceligi */
    HAL_NVIC_SetPriority(UART4_IRQn, 1, 0);
    HAL_NVIC_SetPriority(USART3_IRQn, 2, 0);
    HAL_NVIC_SetPriority(UART5_IRQn, 3, 0);

    HAL_UART_Receive_IT(&huart3, &s_kit1_rx_byte, 1U);
    HAL_UART_Receive_IT(&huart4, &s_kit3_rx_byte, 1U);
    HAL_UART_Receive_IT(&huart5, &s_kit4_rx_byte, 1U);
}

void UartComm_GetState(DrivingState_t *out_state)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out_state = myCar;
    __set_PRIMASK(primask);
}

void UartComm_SendTestPacket(void)
{
#if HOME_TEST_MODE
    uint32_t now = HAL_GetTick();
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    myCar.steering_angle    = test_angle;
    myCar.gas               = test_gas;
    myCar.direction         = test_dir;
    myCar.kit1_flags        = 0U;
    myCar.kit1_rx_valid     = 1U;
    myCar.last_rx_kit1_tick = now;

    myCar.emergency_stop    = test_estop;
    myCar.distance_cm       = test_dist;
    myCar.kit3_rx_valid     = 1U;
    myCar.last_rx_kit3_tick = now;
    kit3_bridge_pending     = 1U;

    s_last_steer_cmd.steer_angle_x10   = (int16_t)(((int16_t)test_angle - 90) * 16);
    s_last_steer_cmd.throttle_permille = (uint16_t)((uint16_t)test_gas * 10U);
    s_last_steer_cmd.direction         = test_dir;
    s_last_steer_cmd.flags             = 0U;

    __set_PRIMASK(primask);
#endif
}

/* Kit 3'ten gelen acil fren ve mesafeyi + guncel fault_flags'i UART5 (0x10) ile Kit 4'e iletir */
void UartComm_BridgeKit3_Process(uint8_t fault_flags)
{
    if (kit3_bridge_pending == 0U) {
        return;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint8_t estop       = myCar.emergency_stop;
    uint8_t dist        = myCar.distance_cm;
    kit3_bridge_pending = 0U;
    __set_PRIMASK(primask);

    SbwSafetyMsg_t safety = {0};
    uint8_t payload[SBW_STD_PAYLOAD_LEN];

    safety.emergency_stop   = estop;
    safety.fault_flags      = fault_flags;
    safety.obstacle_dist_cm = dist;
    safety.source_node      = SBW_NODE_KIT3_SENSOR;
    safety.alive_counter    = s_cnt_safety++;

    SbwProto_PackSafety(&safety, payload);
    Uart5_QueueFrame(UART_MSG_SAFETY, payload, SBW_STD_PAYLOAD_LEN);
}

/* Kit 4'e 0x20 (direksiyon), 0x21 (motor/servo fb) ve 100 ms'de bir 0x30 (m/dk telemetri) + 0x10 (fault_flags) yollar */
void UartComm_SendTelemetry(uint8_t applied_speed_pct,
                            uint8_t measured_m_per_min,
                            uint8_t servo_angle,
                            uint8_t sys_status,
                            uint8_t fault_flags)
{
    uint8_t payload[SBW_STD_PAYLOAD_LEN];

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    SbwSteerCmdMsg_t steer_copy = s_last_steer_cmd;
    uint8_t dist_cm             = myCar.distance_cm;
    uint8_t motor_dir           = myCar.direction;
    uint8_t estop               = myCar.emergency_stop;
    uint8_t ai_active           = s_has_ai_fb;
    __set_PRIMASK(primask);

    /* 1) 0x20: Kit 4'teki direksiyon gostergesi icin */
    steer_copy.alive_counter = s_cnt_steer++;
    SbwProto_PackSteerCmd(&steer_copy, payload);
    Uart5_QueueFrame(UART_MSG_STEER_CMD, payload, SBW_STD_PAYLOAD_LEN);

    /* 2) 0x21: Motor gucu ve servo acilari */
    SbwDriveFbMsg_t fb = {0};
    fb.wheel_angle_x10   = (int16_t)(((int16_t)servo_angle - 90) * 10);
    fb.applied_speed_pct = applied_speed_pct;
    fb.left_servo_deg    = servo_angle;
    fb.right_servo_deg   = servo_angle;
    fb.sys_status        = sys_status;
    fb.alive_counter     = s_cnt_drive++;
    SbwProto_PackDriveFb(&fb, payload);
    Uart5_QueueFrame(UART_MSG_DRIVE_FB, payload, SBW_STD_PAYLOAD_LEN);

    /* 3) 0x30 + 0x10: Her 2. cagrida (100 ms) hiz (m/dk) ve ariza bitmaski */
    s_tlm_div++;
    if (s_tlm_div >= 2U) {
        s_tlm_div = 0U;

        SbwTelemetryMsg_t tlm = {0};
        tlm.speed_kmh        = measured_m_per_min; /* m/dk (uint8_t) */
        tlm.obstacle_dist_cm = dist_cm;
        tlm.motor_direction  = motor_dir;
        tlm.status_flags     = 0U;
        if (sys_status == SBW_SYS_ESTOP)    { tlm.status_flags |= SBW_TLM_FLAG_ESTOP; }
        if (sys_status == SBW_SYS_FAILSAFE) { tlm.status_flags |= SBW_TLM_FLAG_FAILSAFE; }
        if (ai_active != 0U)                { tlm.status_flags |= SBW_TLM_FLAG_AI_ACTIVE; }
        tlm.alive_counter    = s_cnt_tlm++;

        SbwProto_PackTelemetry(&tlm, payload);
        Uart5_QueueFrame(UART_MSG_TELEMETRY, payload, SBW_STD_PAYLOAD_LEN);

        /* Kit 3 bagli olmasa bile Kit 4 guncel fault_flags bitmaskini alsin */
        SbwSafetyMsg_t safety = {0};
        safety.emergency_stop   = (sys_status == SBW_SYS_ESTOP) ? 1U : estop;
        safety.fault_flags      = fault_flags;
        safety.obstacle_dist_cm = dist_cm;
        safety.source_node      = SBW_NODE_KIT2_DRIVE;
        safety.alive_counter    = s_cnt_safety++;

        SbwProto_PackSafety(&safety, payload);
        Uart5_QueueFrame(UART_MSG_SAFETY, payload, SBW_STD_PAYLOAD_LEN);
    }
}

uint8_t UartComm_GetAiFeedback(SbwAiFeedbackMsg_t *out_ai, uint32_t *out_tick)
{
    if (out_ai == NULL) {
        return 0U;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (s_has_ai_fb == 0U) {
        __set_PRIMASK(primask);
        return 0U;
    }
    *out_ai = s_ai_fb;
    if (out_tick != NULL) {
        *out_tick = s_last_rx_ai_tick;
    }
    __set_PRIMASK(primask);
    return 1U;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART5) {
        s_tx_busy = 0U;
        Uart5_KickTx();
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3) {
        /* Kit 1 -> Kit 2: uart_protocol.h cercevesi (0x20 direksiyon ve gaz komutu) */
        uint8_t msg_id  = 0U;
        uint8_t msg_len = 0U;
        uint8_t payload[SBW_UART_MAX_PAYLOAD];

        if (SbwUart_FeedByte(&s_kit1_parser, s_kit1_rx_byte, &msg_id, payload, &msg_len)) {
            if (msg_id == UART_MSG_STEER_CMD) {
                SbwSteerCmdMsg_t cmd = {0};
                if (SbwProto_UnpackSteerCmd(payload, msg_len, &cmd)) {
                    int32_t ang = cmd.steer_angle_x10;
                    if (ang < -1440) { ang = -1440; }
                    if (ang >  1440) { ang =  1440; }

                    /* -144.0..0..+144.0 deg (-1440..0..+1440) -> 0..90..180 servo komutu */
                    myCar.steering_angle = (uint8_t)((((ang + 1440) * 180) + 1440) / 2880);

                    /* 0..1000 binde gaz -> 0..100 yuzde gaz */
                    uint16_t gas_pct = (uint16_t)((cmd.throttle_permille + 5U) / 10U);
                    if (gas_pct > 100U) { gas_pct = 100U; }
                    myCar.gas               = (uint8_t)gas_pct;
                    myCar.direction         = cmd.direction;
                    myCar.kit1_flags        = cmd.flags;
                    myCar.kit1_rx_valid     = 1U;
                    myCar.last_rx_kit1_tick = HAL_GetTick();
                    s_last_steer_cmd        = cmd;
                }
            }
        }

        HAL_UART_Receive_IT(&huart3, &s_kit1_rx_byte, 1U);
    } else if (huart->Instance == UART4) {
        /* Kit 3 -> Kit 2: [0xAA][estop][dist_cm][estop^dist_cm] */
        /* 170 cm = 0xAA basliga benzer; baytlar arasi bosluk uzunsa paketi bastan say */
        uint32_t rx_tick = HAL_GetTick();
        if ((rx_tick - s_kit3_last_rx_tick) > KIT3_BYTE_GAP_MS) {
            s_kit3_rx_idx = 0U;
        }
        s_kit3_last_rx_tick = rx_tick;

        if (s_kit3_rx_idx == 0U) {
            if (s_kit3_rx_byte == UART_HEADER_BYTE) {
                s_kit3_rx_buf[0] = s_kit3_rx_byte;
                s_kit3_rx_idx    = 1U;
            }
        } else {
            s_kit3_rx_buf[s_kit3_rx_idx++] = s_kit3_rx_byte;
            if (s_kit3_rx_idx >= 4U) {
                s_kit3_rx_idx = 0U;

                uint8_t estop = s_kit3_rx_buf[1];
                uint8_t dist  = s_kit3_rx_buf[2];
                uint8_t csum  = s_kit3_rx_buf[3];

                if ((csum == (uint8_t)(estop ^ dist)) && (estop <= 1U)) {
                    myCar.emergency_stop    = estop;
                    myCar.distance_cm       = dist;
                    myCar.kit3_rx_valid     = 1U;
                    myCar.last_rx_kit3_tick = HAL_GetTick();
                    kit3_bridge_pending     = 1U;
                }
            }
        }

        HAL_UART_Receive_IT(&huart4, &s_kit3_rx_byte, 1U);
    } else if (huart->Instance == UART5) {
        /* Kit 4 -> Kit 2 (ileride AI geri bildirimi 0x40) */
        uint8_t msg_id  = 0U;
        uint8_t msg_len = 0U;
        uint8_t payload[SBW_UART_MAX_PAYLOAD];

        if (SbwUart_FeedByte(&s_kit4_parser, s_kit4_rx_byte, &msg_id, payload, &msg_len)) {
            if (msg_id == UART_MSG_AI_FEEDBACK) {
                SbwAiFeedbackMsg_t ai_tmp = {0};
                if (SbwProto_UnpackAiFeedback(payload, msg_len, &ai_tmp)) {
                    s_ai_fb           = ai_tmp;
                    s_last_rx_ai_tick = HAL_GetTick();
                    s_has_ai_fb       = 1U;
                }
            }
        }

        HAL_UART_Receive_IT(&huart5, &s_kit4_rx_byte, 1U);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);

    if (huart->Instance == USART3) {
        SbwUart_ParserInit(&s_kit1_parser);
        HAL_UART_Receive_IT(&huart3, &s_kit1_rx_byte, 1U);
    } else if (huart->Instance == UART4) {
        s_kit3_rx_idx = 0U;
        HAL_UART_Receive_IT(&huart4, &s_kit3_rx_byte, 1U);
    } else if (huart->Instance == UART5) {
        SbwUart_ParserInit(&s_kit4_parser);
        HAL_UART_Receive_IT(&huart5, &s_kit4_rx_byte, 1U);
    }
}
