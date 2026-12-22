/**
 * @file    can_comm.c
 * @brief   CAN driver. RX happens in the FIFO0 interrupt and is pushed into a
 *          small ring buffer; the main loop pulls frames with CanComm_Receive().
 *          (single producer = ISR, single consumer = main loop -> no locking needed)
 */
/* Uart_conn branch'inde Kit 1 haberlesmesi USART3 (uart_comm.c) uzerinden yapilir. */
typedef int sbw_kit1_can_comm_unused_t;

#if 0
#include "can_comm.h"
#include "../../../Ortak/can_protocol.h"

#define CAN_RX_QUEUE_LEN   16U                  /* must be a power of 2 */
#define CAN_RX_QUEUE_MASK  (CAN_RX_QUEUE_LEN - 1U)

static CAN_HandleTypeDef *s_hcan = NULL;

static volatile CanFrame_t s_rxq[CAN_RX_QUEUE_LEN];
static volatile uint8_t    s_head = 0U;         /* written by ISR  */
static volatile uint8_t    s_tail = 0U;         /* written by main */
static volatile uint32_t   s_rx_overflow = 0U;
static uint32_t            s_tx_fail = 0U;

HAL_StatusTypeDef CanComm_Init(CAN_HandleTypeDef *hcan)
{
    CAN_FilterTypeDef f = {0};

    s_hcan = hcan;

    /* Filter bank 0: 16-bit ID-List -> yalnizca Kit1'in ilgilendigi 0x010 ve 0x110 */
    f.FilterBank           = 0U;
    f.FilterMode           = CAN_FILTERMODE_IDLIST;
    f.FilterScale          = CAN_FILTERSCALE_16BIT;
    f.FilterIdHigh         = (uint16_t)(CAN_ID_SAFETY_EMERGENCY << 5);
    f.FilterIdLow          = (uint16_t)(CAN_ID_DRIVE_FB << 5);
    f.FilterMaskIdHigh     = (uint16_t)(CAN_ID_SAFETY_EMERGENCY << 5);
    f.FilterMaskIdLow      = (uint16_t)(CAN_ID_DRIVE_FB << 5);
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.FilterActivation     = ENABLE;
    f.SlaveStartFilterBank = 14U;

    if (HAL_CAN_ConfigFilter(s_hcan, &f) != HAL_OK)                              { return HAL_ERROR; }
    if (HAL_CAN_Start(s_hcan) != HAL_OK)                                         { return HAL_ERROR; }
    if (HAL_CAN_ActivateNotification(s_hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) { return HAL_ERROR; }
    return HAL_OK;
}

HAL_StatusTypeDef CanComm_Send(uint32_t std_id, const uint8_t *data, uint8_t dlc)
{
    CAN_TxHeaderTypeDef hdr = {0};
    uint32_t mailbox;

    hdr.StdId              = std_id;
    hdr.IDE                = CAN_ID_STD;
    hdr.RTR                = CAN_RTR_DATA;
    hdr.DLC                = dlc;
    hdr.TransmitGlobalTime = DISABLE;

    /* Never block: if all 3 mailboxes are busy (bus down / no ACK), drop & count */
    if (HAL_CAN_GetTxMailboxesFreeLevel(s_hcan) == 0U)
    {
        s_tx_fail++;
        return HAL_BUSY;
    }
    if (HAL_CAN_AddTxMessage(s_hcan, &hdr, (uint8_t *)data, &mailbox) != HAL_OK)
    {
        s_tx_fail++;
        return HAL_ERROR;
    }
    return HAL_OK;
}

uint8_t CanComm_Receive(CanFrame_t *frame)
{
    if (s_tail == s_head)
    {
        return 0U;
    }
    frame->id  = s_rxq[s_tail].id;
    frame->dlc = s_rxq[s_tail].dlc;
    for (uint8_t i = 0U; i < 8U; i++)
    {
        frame->data[i] = s_rxq[s_tail].data[i];
    }
    s_tail = (uint8_t)((s_tail + 1U) & CAN_RX_QUEUE_MASK);
    return 1U;
}

uint32_t CanComm_TxFailCount(void)     { return s_tx_fail; }
uint32_t CanComm_RxOverflowCount(void) { return s_rx_overflow; }

uint8_t CanComm_IsBusOff(void)
{
    return ((s_hcan->Instance->ESR & CAN_ESR_BOFF) != 0U) ? 1U : 0U;
}

/* ---------------- HAL callback (overrides the __weak one) ---------------- */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef hdr;
    uint8_t data[8];

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &hdr, data) != HAL_OK)
        {
            break;
        }

        uint8_t next = (uint8_t)((s_head + 1U) & CAN_RX_QUEUE_MASK);
        if (next == s_tail)
        {
            s_rx_overflow++;          /* queue full: drop newest */
            continue;
        }

        s_rxq[s_head].id  = (hdr.IDE == CAN_ID_STD) ? hdr.StdId : hdr.ExtId;
        s_rxq[s_head].dlc = (uint8_t)hdr.DLC;
        for (uint8_t i = 0U; i < 8U; i++)
        {
            s_rxq[s_head].data[i] = data[i];
        }
        s_head = next;
    }
}
#endif
