/**
 * @file    can_comm.c
 * @brief   Kit 4 (STM32F446RE) bxCAN surucusu.
 *          Filter Bank 0 (16-bit ID-List): 0x010, 0x100, 0x110, 0x300.
 */
#include "can_comm.h"

#define CAN_RX_QUEUE_LEN    16U
#define CAN_RX_QUEUE_MASK   (CAN_RX_QUEUE_LEN - 1U)

static CAN_HandleTypeDef *s_hcan = NULL;

static volatile CanRxFrame_t s_rxq[CAN_RX_QUEUE_LEN];
static volatile uint8_t      s_head = 0U;
static volatile uint8_t      s_tail = 0U;
static volatile uint32_t     s_rx_overflow = 0U;
static volatile uint32_t     s_rx_irq_count = 0U;

HAL_StatusTypeDef CanComm_Init(CAN_HandleTypeDef *hcan)
{
    CAN_FilterTypeDef filter = {0};

    s_hcan = hcan;

    /* 16-bit ID-List modu: Bank 0 tek basina 4 adet 11-bit Standart ID kabul eder */
    filter.FilterBank           = 0U;
    filter.FilterMode           = CAN_FILTERMODE_IDLIST;
    filter.FilterScale          = CAN_FILTERSCALE_16BIT;
    filter.FilterIdHigh         = (uint16_t)(CAN_ID_SAFETY_EMERGENCY << 5);
    filter.FilterIdLow          = (uint16_t)(CAN_ID_STEER_CMD << 5);
    filter.FilterMaskIdHigh     = (uint16_t)(CAN_ID_DRIVE_FB << 5);
    filter.FilterMaskIdLow      = (uint16_t)(CAN_ID_TELEMETRY_EXT << 5);
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation     = ENABLE;
    filter.SlaveStartFilterBank = 14U;

    if (HAL_CAN_ConfigFilter(s_hcan, &filter) != HAL_OK) {
        return HAL_ERROR;
    }
    if (HAL_CAN_Start(s_hcan) != HAL_OK) {
        return HAL_ERROR;
    }
    if (HAL_CAN_ActivateNotification(s_hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
        return HAL_ERROR;
    }

    return HAL_OK;
}

HAL_StatusTypeDef CanComm_Send(uint32_t std_id, const uint8_t *data, uint8_t dlc)
{
    CAN_TxHeaderTypeDef hdr = {0};
    uint32_t mailbox = 0U;

    if (s_hcan == NULL || data == NULL || dlc > 8U) {
        return HAL_ERROR;
    }

    hdr.StdId              = std_id;
    hdr.IDE                = CAN_ID_STD;
    hdr.RTR                = CAN_RTR_DATA;
    hdr.DLC                = dlc;
    hdr.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_GetTxMailboxesFreeLevel(s_hcan) == 0U) {
        return HAL_BUSY;
    }

    return HAL_CAN_AddTxMessage(s_hcan, &hdr, (uint8_t *)data, &mailbox);
}

uint8_t CanComm_PopFrame(CanRxFrame_t *out_frame)
{
    if (s_tail == s_head || out_frame == NULL) {
        return 0U;
    }

    out_frame->id  = s_rxq[s_tail].id;
    out_frame->dlc = s_rxq[s_tail].dlc;
    for (uint8_t i = 0U; i < 8U; i++) {
        out_frame->data[i] = s_rxq[s_tail].data[i];
    }

    s_tail = (uint8_t)((s_tail + 1U) & CAN_RX_QUEUE_MASK);
    return 1U;
}

void CanComm_ProcessRx(SbwVehicleState_t *state)
{
    CanRxFrame_t frame;
    uint32_t now = HAL_GetTick();

    if (state == NULL) {
        return;
    }

    while (CanComm_PopFrame(&frame)) {
        switch (frame.id) {
            case CAN_ID_SAFETY_EMERGENCY:
                if (SbwProto_UnpackSafety(frame.data, frame.dlc, &state->safety)) {
                    state->last_rx_safety_ms = now;
                    state->has_safety        = 1U;
                }
                break;

            case CAN_ID_STEER_CMD:
                if (SbwProto_UnpackSteerCmd(frame.data, frame.dlc, &state->steer_cmd)) {
                    state->last_rx_steer_ms = now;
                }
                break;

            case CAN_ID_DRIVE_FB:
                if (SbwProto_UnpackDriveFb(frame.data, frame.dlc, &state->drive_fb)) {
                    state->last_rx_drive_ms = now;
                    state->has_drive_fb     = 1U;
                }
                break;

            case CAN_ID_TELEMETRY_EXT:
                if (SbwProto_UnpackTelemetry(frame.data, frame.dlc, &state->telemetry)) {
                    state->last_rx_tlm_ms = now;
                    state->has_telemetry  = 1U;
                }
                break;

            default:
                break;
        }
    }
}

void CanComm_GetErrorState(CanErrorState_t *out_err)
{
    if (out_err == NULL || s_hcan == NULL) {
        return;
    }

    uint32_t esr = s_hcan->Instance->ESR;
    out_err->bus_off       = ((esr & CAN_ESR_BOFF) != 0U) ? 1U : 0U;
    out_err->error_passive = ((esr & CAN_ESR_EPVF) != 0U) ? 1U : 0U;
    out_err->error_warning = ((esr & CAN_ESR_EWGF) != 0U) ? 1U : 0U;
    out_err->tec           = (uint8_t)((esr & CAN_ESR_TEC_Msk) >> CAN_ESR_TEC_Pos);
    out_err->rec           = (uint8_t)((esr & CAN_ESR_REC_Msk) >> CAN_ESR_REC_Pos);
    out_err->rx_overflow   = s_rx_overflow;
    out_err->rx_irq_count  = s_rx_irq_count;
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef hdr;
    uint8_t data[8];

    if (hcan != s_hcan) {
        return;
    }

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0U) {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &hdr, data) != HAL_OK) {
            break;
        }

        uint8_t next = (uint8_t)((s_head + 1U) & CAN_RX_QUEUE_MASK);
        if (next == s_tail) {
            s_rx_overflow++;
            continue;
        }

        s_rxq[s_head].id  = (hdr.IDE == CAN_ID_STD) ? hdr.StdId : hdr.ExtId;
        s_rxq[s_head].dlc = (uint8_t)hdr.DLC;
        for (uint8_t i = 0U; i < 8U; i++) {
            s_rxq[s_head].data[i] = data[i];
        }
        s_head = next;
        s_rx_irq_count++;
    }
}
