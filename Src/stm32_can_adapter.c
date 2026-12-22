/**
 * @file    stm32_can_adapter.c
 * @brief   STM32 HAL CAN (FDCAN / bxCAN) 共通アダプタの実装
 * @date    2026/12/15
 * @author  strife-rm
 */

#include "stm32_can_adapter.h"
#include <stddef.h>

/* ==========================================================================
 * FDCAN 実装 (STM32G4 / H7 / U5 / L5 系など)
 * ========================================================================== */
#if defined(HAL_FDCAN_MODULE_ENABLED)

void STM32_CAN_Transmit(void *can_ctx, uint32_t std_id, const uint8_t data[8]) {
    FDCAN_HandleTypeDef *hfdcan = (FDCAN_HandleTypeDef *)can_ctx;
    if (hfdcan == NULL || data == NULL) return;
    // 割り込み内でのブロッキングを防ぐため、送信 FIFO が満杯なら破棄して即座に戻る
    if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0) return;

    FDCAN_TxHeaderTypeDef hdr = {0};
    hdr.Identifier          = std_id;
    hdr.IdType              = FDCAN_STANDARD_ID;
    hdr.TxFrameType         = FDCAN_DATA_FRAME;
    hdr.DataLength          = FDCAN_DLC_BYTES_8;
    hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    hdr.BitRateSwitch       = FDCAN_BRS_OFF;
    hdr.FDFormat            = FDCAN_CLASSIC_CAN;
    hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    hdr.MessageMarker       = 0;

    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &hdr, (uint8_t *)data);
}

/**
 * @brief  指定した標準 ID 範囲 [id_min, id_max] のみ FIFO0 へ通すフィルタを設定し FDCAN を開始する
 */
static HAL_StatusTypeDef StartFdcanWithRange(FDCAN_HandleTypeDef *hfdcan,
                                             uint32_t id_min, uint32_t id_max) {
    if (hfdcan == NULL) return HAL_ERROR;

    FDCAN_FilterTypeDef filter = {0};
    filter.IdType       = FDCAN_STANDARD_ID;
    filter.FilterIndex  = 0;
    filter.FilterType   = FDCAN_FILTER_RANGE;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1    = id_min;
    filter.FilterID2    = id_max;

    if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK) {
        return HAL_ERROR;
    }
    // フィルタに一致しないフレームおよびリモートフレームはすべて破棄する
    if (HAL_FDCAN_ConfigGlobalFilter(hfdcan,
                                     FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK) {
        return HAL_ERROR;
    }
    if (HAL_FDCAN_Start(hfdcan) != HAL_OK) {
        return HAL_ERROR;
    }
    return HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
}

HAL_StatusTypeDef STM32_CAN_StartRobomas(void *can_ctx) {
    return StartFdcanWithRange((FDCAN_HandleTypeDef *)can_ctx, 0x201, 0x208);
}

HAL_StatusTypeDef STM32_CAN_StartAcceptAll(void *can_ctx) {
    return StartFdcanWithRange((FDCAN_HandleTypeDef *)can_ctx, 0x000, 0x7FF);
}

bool STM32_CAN_ReadRxFifo0(void *can_ctx, uint32_t *out_std_id, uint8_t out_data[8]) {
    FDCAN_HandleTypeDef *hfdcan = (FDCAN_HandleTypeDef *)can_ctx;
    if (hfdcan == NULL || out_std_id == NULL || out_data == NULL) return false;

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0) {
        FDCAN_RxHeaderTypeDef rx_hdr;
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_hdr, out_data) != HAL_OK) {
            return false;
        }
        // 標準 ID フレームのみ呼び出し元へ返し、拡張 ID が混入した場合は読み飛ばす
        if (rx_hdr.IdType == FDCAN_STANDARD_ID) {
            *out_std_id = rx_hdr.Identifier;
            return true;
        }
    }
    return false;
}

/* ==========================================================================
 * bxCAN 実装 (STM32F3 / F4 / F1 / F7 / L4 系など)
 * ========================================================================== */
#elif defined(HAL_CAN_MODULE_ENABLED)

void STM32_CAN_Transmit(void *can_ctx, uint32_t std_id, const uint8_t data[8]) {
    CAN_HandleTypeDef *hcan = (CAN_HandleTypeDef *)can_ctx;
    if (hcan == NULL || data == NULL) return;
    if (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0) return;

    CAN_TxHeaderTypeDef hdr = {0};
    hdr.StdId              = std_id;
    hdr.ExtId              = 0;
    hdr.IDE                = CAN_ID_STD;
    hdr.RTR                = CAN_RTR_DATA;
    hdr.DLC                = 8;
    hdr.TransmitGlobalTime = DISABLE;

    uint32_t tx_mailbox = 0;
    HAL_CAN_AddTxMessage(hcan, &hdr, (uint8_t *)data, &tx_mailbox);
}

/**
 * @brief  標準 ID マスクフィルタを設定し bxCAN と FIFO0 受信割り込みを開始する
 */
static HAL_StatusTypeDef StartBxcanWithMask(CAN_HandleTypeDef *hcan,
                                            uint32_t id, uint32_t mask) {
    if (hcan == NULL) return HAL_ERROR;

    CAN_FilterTypeDef filter = {0};
    filter.FilterBank           = 0;
    filter.FilterMode           = CAN_FILTERMODE_IDMASK;
    filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    // bxCAN の 32-bit フィルタレジスタでは標準 ID (11-bit) を上位側へ 5 ビットシフトして配置する
    filter.FilterIdHigh         = (uint16_t)(id << 5);
    filter.FilterIdLow          = 0x0000;
    filter.FilterMaskIdHigh     = (uint16_t)(mask << 5);
    filter.FilterMaskIdLow      = 0x0000;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation     = ENABLE;
    filter.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(hcan, &filter) != HAL_OK) {
        return HAL_ERROR;
    }
    if (HAL_CAN_Start(hcan) != HAL_OK) {
        return HAL_ERROR;
    }
    return HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
}

HAL_StatusTypeDef STM32_CAN_StartRobomas(void *can_ctx) {
    // bxCAN は範囲指定不可のため、0x200〜0x20F をマスク通過させる
    return StartBxcanWithMask((CAN_HandleTypeDef *)can_ctx, 0x200, 0x7F0);
}

HAL_StatusTypeDef STM32_CAN_StartAcceptAll(void *can_ctx) {
    return StartBxcanWithMask((CAN_HandleTypeDef *)can_ctx, 0x000, 0x000);
}

bool STM32_CAN_ReadRxFifo0(void *can_ctx, uint32_t *out_std_id, uint8_t out_data[8]) {
    CAN_HandleTypeDef *hcan = (CAN_HandleTypeDef *)can_ctx;
    if (hcan == NULL || out_std_id == NULL || out_data == NULL) return false;

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0) {
        CAN_RxHeaderTypeDef rx_hdr;
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_hdr, out_data) != HAL_OK) {
            return false;
        }
        if (rx_hdr.IDE == CAN_ID_STD) {
            *out_std_id = rx_hdr.StdId;
            return true;
        }
    }
    return false;
}

/* ==========================================================================
 * CAN 無効時のフォールバック（CAN 未使用プロジェクトでのコンパイルエラー防止）
 * ========================================================================== */
#else

void STM32_CAN_Transmit(void *can_ctx, uint32_t std_id, const uint8_t data[8]) {
    (void)can_ctx; (void)std_id; (void)data;
}

HAL_StatusTypeDef STM32_CAN_StartRobomas(void *can_ctx) {
    (void)can_ctx;
    return HAL_ERROR;
}

HAL_StatusTypeDef STM32_CAN_StartAcceptAll(void *can_ctx) {
    (void)can_ctx;
    return HAL_ERROR;
}

bool STM32_CAN_ReadRxFifo0(void *can_ctx, uint32_t *out_std_id, uint8_t out_data[8]) {
    (void)can_ctx; (void)out_std_id; (void)out_data;
    return false;
}

#endif
