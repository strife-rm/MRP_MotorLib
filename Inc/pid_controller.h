/**
 * @file    pid_controller.h
 * @brief   汎用 PID 制御器（微分先行型・アンチワインドアップ・角度ラップ対応）
 * @date    2026/11/10
 * @author  strife-rm
 */

#ifndef INC_PID_CONTROLLER_H_
#define INC_PID_CONTROLLER_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

/**
 * @brief  PID 制御器のパラメータおよび内部状態
 */
typedef struct {
	float Kp;               /**< 比例ゲイン（>= 0） */
	float Ki;               /**< 積分ゲイン（>= 0） */
	float Kd;               /**< 微分ゲイン（>= 0） */
	float dt;               /**< 制御周期 [s]（> 0） */

	float out_min;          /**< 出力下限値 */
	float out_max;          /**< 出力上限値 */

	float integral_out;     /**< 積分項の累積出力（Ki を乗じた値として保持） */
	float prev_measurement; /**< 前回の測定値（微分先行型の計算用） */
	bool  is_first_run;     /**< 初回実行フラグ（初回の微分キック防止用） */
	bool  is_angle_mode;    /**< true: 誤差・差分を [-180, 180) deg に正規化する */
} PIDController;

/**
 * @brief  PID 制御器を初期化する
 * @param  pid      PID 制御器へのポインタ
 * @param  Kp       比例ゲイン（負値・NaN は 0 に補正）
 * @param  Ki       積分ゲイン（負値・NaN は 0 に補正）
 * @param  Kd       微分ゲイン（負値・NaN は 0 に補正）
 * @param  dt       制御周期 [s]（0.00001 以下・NaN は 0.001 に補正）
 * @param  out_min  出力下限値
 * @param  out_max  出力上限値
 */
void PID_Init(PIDController *pid, float Kp, float Ki, float Kd, float dt, float out_min, float out_max);

/**
 * @brief  実行中に PID ゲインと出力上下限を変更する（内部状態は保持）
 * @param  pid      PID 制御器へのポインタ
 * @param  Kp       比例ゲイン
 * @param  Ki       積分ゲイン
 * @param  Kd       微分ゲイン
 * @param  out_min  出力下限値（out_max より大きい場合は自動で入れ替え）
 * @param  out_max  出力上限値
 */
void PID_SetConfig(PIDController *pid, float Kp, float Ki, float Kd, float out_min, float out_max);

/**
 * @brief  角度モード（360°ラップの最短経路制御）の有効／無効を切り替える
 * @param  pid     PID 制御器へのポインタ
 * @param  enable  true: 角度モード有効（単位は deg）, false: 通常モード
 */
void PID_EnableAngleMode(PIDController *pid, bool enable);

/**
 * @brief  積分項と前回の測定値をリセットする（モード切替時や再有効化時に使用）
 * @param  pid  PID 制御器へのポインタ
 */
void PID_Reset(PIDController *pid);

/**
 * @brief  PID 制御出力を 1 ステップ分計算する
 * @param  pid      PID 制御器へのポインタ
 * @param  target   目標値
 * @param  current  現在値（測定値）
 * @return [out_min, out_max] に制限された制御出力（引数異常時は 0.0f）
 */
float PID_Update(PIDController *pid, float target, float current);

#ifdef __cplusplus
}
#endif

#endif /* INC_PID_CONTROLLER_H_ */
