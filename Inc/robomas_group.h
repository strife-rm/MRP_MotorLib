/**
 * @file    robomas_group.h
 * @brief   RoboMaster モータ（M2006 / M3508）複数台管理・CAN 通信ブリッジ
 * @date    2026/12/15
 * @author  strife-rm
 *
 * @details
 * 1 本の CAN バスに接続された最大 8 台（ESC ID 1〜8）のロボマスモータを束ね、
 * 汎用制御器（MotorController）と CAN フレーム（送受信）を橋渡しする。
 *
 * CAN フレーム仕様（ビッグエンディアン）:
 * - 受信（ESC -> マイコン）: StdID = 0x200 + esc_id (0x201〜0x208)
 *   [0..1] 機械角 (0〜8191), [2..3] ロータ回転数 [rpm], [4..5] 実測電流, [6] 温度 [℃]
 * - 送信（マイコン -> ESC）:
 *   StdID = 0x200 (ID 1〜4 の電流指令値 2B × 4)
 *   StdID = 0x1FF (ID 5〜8 の電流指令値 2B × 4)
 */

#ifndef INC_ROBOMAS_GROUP_H_
#define INC_ROBOMAS_GROUP_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include "motor_controller.h"

/**
 * @brief  CAN 送信コールバック型（FDCAN / bxCAN / 他マイコンの差異を吸収）
 * @param  can_ctx  RobomasGroup_Init() で登録した CAN ハンドル（例: &hfdcan1）
 * @param  std_id   標準 CAN ID（0x200 または 0x1FF）
 * @param  data     送信する 8 バイトデータ
 */
typedef void (*RobomasCanTxFunc_t)(void *can_ctx, uint32_t std_id, const uint8_t data[8]);

/**
 * @brief  対応するロボマスモータ種別
 */
typedef enum {
	ROBOMAS_M2006 = 0, /**< M2006 + C610（内蔵減速比 36:1, 電流指令上限 ±10000） */
	ROBOMAS_M3508      /**< M3508 + C620（内蔵減速比 3591/187, 電流指令上限 ±16384） */
} RobomasType;

/**
 * @brief  ロボマス 1 台分のハードウェア情報および最新フィードバック値
 */
typedef struct {
	uint8_t     esc_id;      /**< ESC に設定された ID（1〜8） */
	RobomasType type;        /**< モータ種別（M2006 / M3508） */
	float       max_current; /**< 電流指令値の絶対値上限（10000.0f または 16384.0f） */

	/* --- CAN 受信割り込みで更新されるフィードバック --- */
	volatile uint16_t raw_angle;             /**< ロータ機械角（0〜8191） */
	volatile int16_t  raw_rpm;               /**< ロータ回転数 [rpm] */
	volatile int16_t  raw_current;           /**< 実測トルク電流値 */
	volatile uint8_t  temperature;           /**< モータ温度 [℃]（M3508 のみ有効） */
	volatile bool     has_received_first_rx; /**< 初回 CAN フィードバック受信済みフラグ */

	/* --- 送信バッファ用 --- */
	int16_t tx_current; /**< 次回の CAN 送信で送る電流指令値 */
} RobomasHW;

/**
 * @brief  同一 CAN バス上の複数ロボマスを一括管理する構造体
 */
typedef struct {
	RobomasCanTxFunc_t tx_func;      /**< CAN 送信コールバック */
	void              *can_ctx;      /**< CAN ハンドル等のユーザーコンテキスト */
	MotorController   *controllers;  /**< MotorController 配列へのポインタ */
	RobomasHW         *hws;          /**< RobomasHW 配列へのポインタ */
	size_t             count;        /**< 管理するモータ台数 */
	bool               use_tx_0x200; /**< true: ESC ID 1〜4 が登録されている（0x200 を送信） */
	bool               use_tx_0x1ff; /**< true: ESC ID 5〜8 が登録されている（0x1FF を送信） */
} RobomasGroup;

/* ============================================================================
 * MotorController 用 共通コールバック
 * ============================================================================ */

/**
 * @brief  RobomasHW の 13-bit 角度を 16-bit 空間へスケーリングして返す
 * @param  user_ctx  RobomasHW へのポインタ
 * @return 0〜65528 にスケーリングされたカウント値
 */
uint16_t RobomasHW_GetEncoderCount(void *user_ctx);

/**
 * @brief  PID 出力をモータ種別の上限電流でクランプし送信バッファへ格納する
 * @param  user_ctx  RobomasHW へのポインタ
 * @param  output    MotorController が算出した電流指令値
 */
void RobomasHW_SetOutput(void *user_ctx, float output);

/* ============================================================================
 * グループ管理・周期処理 API
 * ============================================================================ */

/**
 * @brief  ロボマスグループを初期化する
 * @param  group        グループ構造体へのポインタ
 * @param  tx_func      CAN 送信コールバック
 * @param  can_ctx      CAN ハンドル（例: &hfdcan1）
 * @param  controllers  使用する MotorController 配列（要素数 count 以上）
 * @param  hws          使用する RobomasHW 配列（要素数 count 以上）
 * @param  count        管理するモータ台数
 */
void RobomasGroup_Init(RobomasGroup *group,
                       RobomasCanTxFunc_t tx_func, void *can_ctx,
                       MotorController *controllers, RobomasHW *hws, size_t count);

/**
 * @brief  グループ内の指定インデックスにロボマス 1 台を登録・初期化する
 * @param  group           グループ構造体へのポインタ
 * @param  index           登録先配列インデックス（0 〜 count-1）
 * @param  esc_id          ESC の ID（1〜8）
 * @param  type            モータ種別（ROBOMAS_M2006 / ROBOMAS_M3508）
 * @param  ext_gear_ratio  モータ出力軸より先の外部減速比（直結なら 1.0f）
 * @param  dt              制御周期 [s]（通常 0.001f）
 */
void RobomasGroup_AttachMotor(RobomasGroup *group, size_t index,
                              uint8_t esc_id, RobomasType type,
                              float ext_gear_ratio, float dt);

/**
 * @brief  受信した CAN フレームを解析し、該当 ESC ID のフィードバックを更新する
 * @param  group   グループ構造体へのポインタ
 * @param  std_id  受信 CAN 標準 ID（0x201〜0x208 以外は無視）
 * @param  data    受信した 8 バイトデータ
 * @note   CAN 受信割り込み（HAL_FDCAN_RxFifo0Callback 等）から呼び出す
 */
void RobomasGroup_ProcessRx(RobomasGroup *group, uint32_t std_id, const uint8_t data[8]);

/**
 * @brief  全モータの PID 制御を更新し、電流指令 CAN フレームを一括送信する
 * @param  group  グループ構造体へのポインタ
 * @note   1ms 周期タイマー割り込み（TIM6 等）から呼び出す。
 *         初回フィードバック未受信のモータは安全のため電流 0 を送信する。
 */
void RobomasGroup_UpdateAndTransmit(RobomasGroup *group);

/* ============================================================================
 * 一括安全・状態確認 API
 * ============================================================================ */

/**
 * @brief  グループ内の全モータの動作許可（Enable / Disable）を一括設定する
 * @param  group   グループ構造体へのポインタ
 * @param  enable  true: 全軸有効, false: 全軸脱力
 */
void RobomasGroup_SetEnableAll(RobomasGroup *group, bool enable);

/**
 * @brief  全モータを即座に Disable（電流 0）にする非常停止処理
 * @param  group  グループ構造体へのポインタ
 */
void RobomasGroup_EmergencyStop(RobomasGroup *group);

/**
 * @brief  グループ内の全モータのエラー状態（ストール・タイムアウト）を一括解除する
 * @param  group  グループ構造体へのポインタ
 */
void RobomasGroup_ClearAllErrors(RobomasGroup *group);

/**
 * @brief  グループ内にストールまたはタイムアウト発生中のモータがあるか確認する
 * @param  group  グループ構造体へのポインタ
 * @retval true   1 台以上エラー発生中
 * @retval false  全軸正常
 */
bool RobomasGroup_HasAnyError(const RobomasGroup *group);

/**
 * @brief  グループ内の全モータが目標値に到達しているか確認する
 * @param  group  グループ構造体へのポインタ
 * @retval true   全軸到達済み
 * @retval false  未到達の軸がある（または登録台数 0）
 */
bool RobomasGroup_AreAllAtTarget(const RobomasGroup *group);

#ifdef __cplusplus
}
#endif

#endif /* INC_ROBOMAS_GROUP_H_ */
