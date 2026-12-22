/**
 * @file    motor_group.h
 * @brief   汎用マルチ DC モータ管理・STM32 タイマ/GPIO 出力ブリッジ
 * @date    2026/12/14
 * @author  strife-rm
 *
 * @details
 * STM32 のハードウェアタイマ（エンコーダモード / PWM）および GPIO を用いて、
 * 複数台の DC モータを MotorController 経由で一括管理する。
 *
 * 対応するモータドライバ方式:
 * - MOTOR_DRIVER_DIR_PWM: DIR ピン + PWM 1ch 方式（MD20A 等）
 * - MOTOR_DRIVER_PWM_PWM: 逆転 PWM + 正転 PWM の 2ch 方式（TB67H450 等）
 */

#ifndef INC_MOTOR_GROUP_H_
#define INC_MOTOR_GROUP_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include "main.h"
#include "motor_controller.h"

/**
 * @brief  モータドライバの制御信号方式
 */
typedef enum {
	MOTOR_DRIVER_DIR_PWM = 0, /**< DIR + PWM 1ch 方式（MD20A 等） */
	MOTOR_DRIVER_PWM_PWM = 1  /**< 正転 PWM + 逆転 PWM の 2ch 方式 */
} MotorDriverType;

/**
 * @brief  DC モータ 1 軸分のハードウェア割り当ておよび出力状態
 */
typedef struct {
	MotorDriverType    driver_type; /**< ドライバ制御方式（DIR+PWM / PWM+PWM） */
	TIM_HandleTypeDef *htim_enc;    /**< エンコーダ用タイマハンドル */
	TIM_HandleTypeDef *htim_pwm;    /**< PWM 出力用タイマハンドル */
	uint32_t           pwm_ch_a;    /**< DIR+PWM 時: PWM 出力 ch / PWM+PWM 時: 逆転側 ch */
	uint32_t           pwm_ch_b;    /**< PWM+PWM 時: 正転側 ch（DIR+PWM 時は未使用） */
	GPIO_TypeDef      *dir_port;    /**< DIR+PWM 時: DIR 出力ポート（PWM+PWM 時は NULL） */
	uint16_t           dir_pin;     /**< DIR+PWM 時: DIR 出力ピン */
	float              pwm_max_arr; /**< PWM タイマの ARR 上限値（デューティ上限） */
	int8_t             last_dir;    /**< 前回の回転方向（1:正転, -1:逆転, 0:停止。デッドタイム挿入用） */
} MotorHW;

/**
 * @brief  複数台の DC モータを一括管理する構造体
 */
typedef struct {
	MotorController *controllers; /**< MotorController 配列へのポインタ */
	MotorHW         *hws;         /**< MotorHW 配列へのポインタ */
	size_t           count;       /**< 管理するモータ台数 */
} MotorGroup;

/* ============================================================================
 * ハードウェア設定ヘルパー（1 軸ずつ設定）
 * ============================================================================ */

/**
 * @brief  DIR + PWM 1ch 方式のハードウェア設定を MotorHW へ登録する
 * @param  hw           設定先の MotorHW 構造体へのポインタ
 * @param  htim_enc     エンコーダ用タイマハンドル
 * @param  htim_pwm     PWM 出力用タイマハンドル
 * @param  pwm_ch       PWM 出力チャネル（例: TIM_CHANNEL_1）
 * @param  dir_port     DIR ピンの GPIO ポート（例: GPIOA）
 * @param  dir_pin      DIR ピンの GPIO ピン番号（例: GPIO_PIN_0）
 * @param  pwm_max_arr  PWM タイマの ARR 上限値（出力クランプ値）
 */
void MotorHW_ConfigDirPWM(MotorHW *hw,
                          TIM_HandleTypeDef *htim_enc,
                          TIM_HandleTypeDef *htim_pwm, uint32_t pwm_ch,
                          GPIO_TypeDef *dir_port, uint16_t dir_pin,
                          float pwm_max_arr);

/**
 * @brief  2ch PWM（逆転 PWM + 正転 PWM）方式のハードウェア設定を MotorHW へ登録する
 * @param  hw           設定先の MotorHW 構造体へのポインタ
 * @param  htim_enc     エンコーダ用タイマハンドル
 * @param  htim_pwm     PWM 出力用タイマハンドル
 * @param  pwm_ch_a     逆転側 PWM 出力チャネル
 * @param  pwm_ch_b     正転側 PWM 出力チャネル
 * @param  pwm_max_arr  PWM タイマの ARR 上限値（出力クランプ値）
 */
void MotorHW_ConfigPwmPwm(MotorHW *hw,
                          TIM_HandleTypeDef *htim_enc,
                          TIM_HandleTypeDef *htim_pwm, uint32_t pwm_ch_a, uint32_t pwm_ch_b,
                          float pwm_max_arr);

/* ============================================================================
 * MotorController 用 共通コールバック
 * ============================================================================ */

/**
 * @brief  エンコーダタイマの現在カウント値（16-bit）を取得する
 * @param  user_ctx  MotorHW へのポインタ
 * @return タイマカウンタ値（hw または htim_enc が NULL の場合は 0）
 */
uint16_t MotorHW_GetEncoderCount(void *user_ctx);

/**
 * @brief  制御出力（PWM コンペア値）をタイマおよび DIR ピンへ反映する
 * @param  user_ctx  MotorHW へのポインタ
 * @param  duty      制御出力（正: 正転, 負: 逆転, ±pwm_max_arr にクランプ）
 * @note   |duty| <= 10.0f は不感帯として停止扱いとする。
 *         正転⇔逆転の直接切替時は貫通電流・急反転防止のため 1 周期分ゼロ出力を挟む。
 */
void MotorHW_SetOutput(void *user_ctx, float duty);

/* ============================================================================
 * グループ管理・一括操作 API
 * ============================================================================ */

/**
 * @brief  モータグループを初期化する
 * @param  group        グループ構造体へのポインタ
 * @param  controllers  使用する MotorController 配列（要素数 count 以上）
 * @param  hws          使用する MotorHW 配列（要素数 count 以上）
 * @param  count        管理するモータ台数
 */
void MotorGroup_Init(MotorGroup *group, MotorController *controllers, MotorHW *hws, size_t count);

/**
 * @brief  指定インデックスのモータのタイマを開始し、MotorController を初期化する
 * @param  group       グループ構造体へのポインタ
 * @param  index       対象インデックス（0 〜 count-1）
 * @param  cpr         エンコーダの 1 回転あたりパルス数（4 逓倍前）
 * @param  gear_ratio  減速比（モータ回転数 / 出力軸回転数）
 * @param  dt          制御周期 [s]
 * @note   事前に hws[index] を MotorHW_ConfigDirPWM() または MotorHW_ConfigPwmPwm() で設定しておくこと。
 */
void MotorGroup_AttachMotor(MotorGroup *group, size_t index, float cpr, float gear_ratio, float dt);

/**
 * @brief  グループ内の全モータの制御を 1 ステップ更新する（周期タイマ割り込みから呼び出す）
 * @param  group  グループ構造体へのポインタ
 */
void MotorGroup_UpdateAll(MotorGroup *group);

/**
 * @brief  グループ内の全モータの動作許可（Enable / Disable）を一括設定する
 * @param  group   グループ構造体へのポインタ
 * @param  enable  true: 全軸有効, false: 全軸脱力
 */
void MotorGroup_SetEnableAll(MotorGroup *group, bool enable);

/**
 * @brief  全モータを即座に Disable（出力 0）にする非常停止処理
 * @param  group  グループ構造体へのポインタ
 */
void MotorGroup_EmergencyStop(MotorGroup *group);

/**
 * @brief  グループ内の全モータのエラー状態（ストール・タイムアウト）を一括解除する
 * @param  group  グループ構造体へのポインタ
 */
void MotorGroup_ClearAllErrors(MotorGroup *group);

/**
 * @brief  グループ内にストールまたはタイムアウト発生中のモータがあるか確認する
 * @param  group  グループ構造体へのポインタ
 * @retval true   1 台以上エラー発生中
 * @retval false  全軸正常
 */
bool MotorGroup_HasAnyError(const MotorGroup *group);

/**
 * @brief  グループ内の全モータが目標値に到達しているか確認する
 * @param  group  グループ構造体へのポインタ
 * @retval true   全軸到達済み
 * @retval false  未到達の軸がある（または登録台数 0）
 */
bool MotorGroup_AreAllAtTarget(const MotorGroup *group);

#ifdef __cplusplus
}
#endif

#endif /* INC_MOTOR_GROUP_H_ */
