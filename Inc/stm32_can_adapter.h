/**
 * @file    stm32_can_adapter.h
 * @brief   STM32 HAL CAN (FDCAN / bxCAN) 共通アダプタ
 * @date    2026/12/15
 * @author  strife-rm
 *
 * @details
 * STM32G4 / H7 等の FDCAN と、STM32F4 / F3 / F7 等の bxCAN の API 差異を吸収し、
 * 共通のインターフェースで標準 ID（11-bit）の 8 バイト CAN フレームを送受信する。
 *
 * コンパイル時の自動切替:
 * - HAL_FDCAN_MODULE_ENABLED 定義時: FDCAN 実装を使用
 * - HAL_CAN_MODULE_ENABLED   定義時: bxCAN 実装を使用
 * - いずれも未定義時:                安全なスタブ（フォールバック）を使用
 */

#ifndef INC_STM32_CAN_ADAPTER_H_
#define INC_STM32_CAN_ADAPTER_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "main.h"

/**
 * @brief  標準 ID（11-bit）の 8 バイトデータフレームを 1 件送信する
 * @param  can_ctx  CAN ハンドルへのポインタ（例: &hfdcan1 または &hcan1）
 * @param  std_id   標準 CAN ID（0x000〜0x7FF）
 * @param  data     送信する 8 バイトデータ
 * @note   RobomasCanTxFunc_t と同一シグネチャのため、そのままコールバック登録可能。
 *         送信 FIFO / メールボックスに空きがない場合はブロックせず即座に戻る。
 */
void STM32_CAN_Transmit(void *can_ctx, uint32_t std_id, const uint8_t data[8]);

/**
 * @brief  ロボマス用受信フィルタを設定し、CAN 通信と FIFO0 受信割り込みを開始する
 * @param  can_ctx  CAN ハンドルへのポインタ（例: &hfdcan1 または &hcan1）
 * @retval HAL_OK     設定および開始に成功
 * @retval HAL_ERROR  ハンドル不正または HAL 設定失敗
 * @note   FDCAN は 0x201〜0x208 を範囲フィルタで受信、bxCAN は 0x200〜0x20F をマスク通過させる。
 */
HAL_StatusTypeDef STM32_CAN_StartRobomas(void *can_ctx);

/**
 * @brief  全標準 ID（0x000〜0x7FF）を受信するフィルタを設定し、CAN 通信と FIFO0 受信割り込みを開始する
 * @param  can_ctx  CAN ハンドルへのポインタ（例: &hfdcan1 または &hcan1）
 * @retval HAL_OK     設定および開始に成功
 * @retval HAL_ERROR  ハンドル不正または HAL 設定失敗
 */
HAL_StatusTypeDef STM32_CAN_StartAcceptAll(void *can_ctx);

/**
 * @brief  RX FIFO0 から標準 ID フレームを 1 件読み出す
 * @param  can_ctx     CAN ハンドルへのポインタ
 * @param  out_std_id  受信した標準 CAN ID の格納先
 * @param  out_data    受信した 8 バイトデータの格納先
 * @retval true        標準 ID フレームを 1 件取得した
 * @retval false       FIFO0 が空、または引数不正／読み出し失敗
 * @note   CAN 受信割り込みコールバック内で while ループを回して FIFO を空にする用途を想定。
 */
bool STM32_CAN_ReadRxFifo0(void *can_ctx, uint32_t *out_std_id, uint8_t out_data[8]);

#ifdef __cplusplus
}
#endif

#endif /* INC_STM32_CAN_ADAPTER_H_ */
