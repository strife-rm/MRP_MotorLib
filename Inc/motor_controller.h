/**
 * @file    motor_controller.h
 * @brief   汎用モータ制御ライブラリ（カスケード位置制御・速度制御・安全監視）
 * @date    2026/12/01
 * @author  strife-rm
 *
 * @details
 * ハードウェア非依存のモータ制御器。エンコーダ読み取り関数と出力関数を
 * コールバックとして注入することで、DC モータ（PWM）からロボマス（CAN）まで共通制御できる。
 *
 * 主な機能:
 * - 位置制御（角度→速度のカスケード PID）および速度制御（個別加減速ランプ付き）
 * - 16-bit エンコーダカウンタのラップアラウンド対応（64-bit 積算パルス管理）
 * - 可動域リミット・最短経路制御・目標到達判定（保持タイマー付き）
 * - 通信タイムアウト監視（ウォッチドッグ）およびストール（拘束）検知
 */

#ifndef INC_MOTOR_CONTROLLER_H_
#define INC_MOTOR_CONTROLLER_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "cascade_pid.h"

/**
 * @brief  エンコーダの 16-bit 生カウント値を取得するコールバック型
 * @param  user_ctx  Motor_Init() で登録したユーザーコンテキスト
 * @return 現在の 16-bit カウント値（0〜65535 のラップアラウンドを許容）
 */
typedef uint16_t (*MotorGetEncoderCountFunc_t)(void *user_ctx);

/**
 * @brief  制御出力（電流指令値や PWM 値など）をハードウェアへ反映するコールバック型
 * @param  user_ctx  Motor_Init() で登録したユーザーコンテキスト
 * @param  output    算出された制御出力（反転設定反映済み）
 */
typedef void (*MotorSetOutputFunc_t)(void *user_ctx, float output);

/**
 * @brief  モータの制御モード
 */
typedef enum {
	MOTOR_MODE_POSITION = 0, /**< カスケード位置制御（目標角度 -> 目標角速度 -> 出力） */
	MOTOR_MODE_VELOCITY      /**< 速度制御（目標角速度 -> 加減速ランプ -> 出力） */
} MotorControlMode;

/**
 * @brief  モータ制御器のパラメータおよび内部状態
 * @note   volatile が付いたメンバはメインループ／通信割り込みと制御割り込み間で共有される
 */
typedef struct {
	/* --- ハードウェア抽象化コールバック --- */
	MotorGetEncoderCountFunc_t get_encoder_count; /**< エンコーダ値取得関数 */
	MotorSetOutputFunc_t       set_output;        /**< 出力反映関数 */
	void                      *user_ctx;          /**< コールバックへ渡すコンテキスト */

	/* --- 物理パラメータ --- */
	float deg_per_pulse; /**< 1 パルスあたりの出力軸回転角 [deg/pulse] */
	float dt;            /**< Motor_Update() の呼び出し周期 [s] */
	bool  is_reversed;   /**< true: エンコーダ計測と出力の符号を反転する */

	/* --- 速度制御・加減速ランプ --- */
	volatile float target_velocity; /**< 目標角速度 [deg/s] */
	volatile float ramped_velocity; /**< 加減速ランプ適用後の内部目標角速度 [deg/s] */
	float          max_accel;       /**< 加速レート上限 [deg/s^2]（0 以下で制限なし） */
	float          max_decel;       /**< 減速レート上限 [deg/s^2]（0 以下で制限なし） */

	/* --- 可動域リミット（位置制御用） --- */
	bool  use_angle_limits;      /**< true: 目標角度を [min_angle, max_angle] に制限 */
	float min_angle;             /**< 下限角度 [deg] */
	float max_angle;             /**< 上限角度 [deg] */
	bool  shortest_path_enabled; /**< true: 360°ラップの最短経路制御を有効化 */

	/* --- 目標到達判定 --- */
	float         pos_tolerance;       /**< 許容角度誤差 [deg]（0 以下で位置判定無効） */
	float         vel_tolerance;       /**< 許容速度誤差 [deg/s] */
	float         at_target_hold_time; /**< 到達確定に必要な連続維持時間 [s] */
	float         at_target_timer;     /**< 許容範囲内に留まっている経過時間 [s] */
	volatile bool is_at_target;        /**< true: 目標到達確定 */

	/* --- エンコーダ積算管理 --- */
	uint16_t prev_raw_count;         /**< 前回の 16-bit 生カウント値 */
	bool     is_encoder_initialized; /**< 初回同期済みフラグ */
	int64_t  total_pulses;           /**< 符号付き積算パルス数 */

	/* --- 角度リセット（割り込み安全な遅延反映用） --- */
	volatile bool  reset_requested; /**< true: 次回 Motor_Update() で現在角をリセット */
	volatile float reset_angle_val; /**< リセット後に設定する現在角度 [deg] */

	/* --- 制御状態 --- */
	volatile bool    is_enabled;         /**< 動作許可フラグ（false で出力 0） */
	bool             was_enabled;        /**< 前回ステップの動作許可状態（復帰検知用） */
	volatile float   current_angle;      /**< 現在角度 [deg] */
	volatile float   current_velocity;   /**< LPF 適用後の現在角速度 [deg/s] */
	volatile float   target_angle;       /**< 目標角度 [deg] */
	float            velocity_lpf_alpha; /**< 速度一次遅れ LPF 係数（0.01〜1.0, 1.0 でフィルタなし） */
	MotorControlMode mode;               /**< 現在の制御モード */

	/* --- 安全機能（通信タイムアウト・ストール検知） --- */
	float         cmd_timeout_sec;     /**< 指令タイムアウト時間 [s]（0 以下で無効） */
	float         time_since_last_cmd; /**< 最後の指令受信からの経過時間 [s] */
	volatile bool is_timed_out;        /**< true: タイムアウト発生中（出力 0） */

	float         stall_output_threshold; /**< ストール判定の出力絶対値しきい値（0 以下で無効） */
	float         stall_vel_threshold;    /**< ストール判定の速度絶対値しきい値 [deg/s] */
	float         stall_time_limit;       /**< ストール確定までの連続時間 [s] */
	float         stall_timer;            /**< ストール条件成立の経過時間 [s] */
	volatile bool is_stalled;             /**< true: ストール発生中（出力 0・ラッチ保持） */

	CascadePIDController pid; /**< 内蔵カスケード PID 制御器 */
} MotorController;

/* ============================================================================
 * 初期化・ゲイン設定
 * ============================================================================ */

/**
 * @brief  モータ制御器を初期化する
 * @param  motor              制御器へのポインタ
 * @param  cpr                エンコーダの 1 回転あたりパルス数（4逓倍前。例: M2006 は 8192/4 = 2048）
 * @param  gear_ratio         減速比（モータ回転数 / 出力軸回転数）
 * @param  dt                 Motor_Update() の実行周期 [s]
 * @param  get_encoder_count  エンコーダ値取得コールバック
 * @param  set_output         出力反映コールバック
 * @param  user_ctx           コールバックへ渡すユーザーコンテキスト
 * @note   初期状態では is_enabled = true、PID ゲインはすべて 0、安全機能は無効となる。
 *         安全のため起動時に Disable としたい場合は初期化直後に Motor_SetEnable(motor, false) を呼ぶこと。
 */
void Motor_Init(MotorController *motor, float cpr, float gear_ratio, float dt,
				MotorGetEncoderCountFunc_t get_encoder_count,
				MotorSetOutputFunc_t set_output,
				void *user_ctx);

/**
 * @brief  位置・速度カスケード PID のゲインおよび出力上限を設定する
 * @param  motor    制御器へのポインタ
 * @param  pos_kp   角度 PID 比例ゲイン
 * @param  pos_ki   角度 PID 積分ゲイン
 * @param  pos_kd   角度 PID 微分ゲイン
 * @param  max_vel  目標角速度の上限絶対値 [deg/s]
 * @param  vel_kp   速度 PID 比例ゲイン
 * @param  vel_ki   速度 PID 積分ゲイン
 * @param  vel_kd   速度 PID 微分ゲイン
 * @param  max_out  最終出力の上限絶対値
 */
void Motor_SetPIDGains(MotorController *motor,
					   float pos_kp, float pos_ki, float pos_kd, float max_vel,
					   float vel_kp, float vel_ki, float vel_kd, float max_out);

/* ============================================================================
 * オプション設定
 * ============================================================================ */

/**
 * @brief  角速度の一次遅れローパスフィルタ係数 alpha を設定する
 * @param  motor  制御器へのポインタ
 * @param  alpha  フィルタ係数 [0.01, 1.0]（小さいほど平滑化が強く、1.0 でフィルタなし）
 */
void Motor_SetVelocityLPF(MotorController *motor, float alpha);

/**
 * @brief  位置制御の最短経路モード（360°ラップ）を有効／無効にする
 * @param  motor   制御器へのポインタ
 * @param  enable  true: 最短経路制御, false: 多回転制御
 */
void Motor_EnableShortestPath(MotorController *motor, bool enable);

/**
 * @brief  モータの動作許可（Enable / Disable）を切り替える
 * @param  motor   制御器へのポインタ
 * @param  enable  true: 制御有効, false: 出力 0（脱力・ストール状態も解除）
 */
void Motor_SetEnable(MotorController *motor, bool enable);

/**
 * @brief  制御モード（位置制御／速度制御）を切り替える
 * @param  motor  制御器へのポインタ
 * @param  mode   切り替え先の制御モード
 * @note   モード変更時は急発進を防ぐため PID 状態をリセットし、現在値から滑らかに引き継ぐ
 */
void Motor_SetMode(MotorController *motor, MotorControlMode mode);

/**
 * @brief  速度制御時の加減速レート上限を同一値で設定する
 * @param  motor             制御器へのポインタ
 * @param  max_accel_deg_s2  加減速レート上限 [deg/s^2]（0 以下で制限なし）
 */
void Motor_SetMaxAccel(MotorController *motor, float max_accel_deg_s2);

/**
 * @brief  速度制御時の加速レート上限と減速レート上限を個別に設定する
 * @param  motor             制御器へのポインタ
 * @param  max_accel_deg_s2  加速レート上限 [deg/s^2]（0 以下で制限なし）
 * @param  max_decel_deg_s2  減速レート上限 [deg/s^2]（0 以下で制限なし）
 */
void Motor_SetAccelDecel(MotorController *motor, float max_accel_deg_s2, float max_decel_deg_s2);

/**
 * @brief  位置制御時の可動域リミットを設定する
 * @param  motor    制御器へのポインタ
 * @param  enable   true: リミット有効, false: 無効
 * @param  min_deg  下限角度 [deg]（min_deg > max_deg の場合は自動で入れ替え）
 * @param  max_deg  上限角度 [deg]
 */
void Motor_SetAngleLimits(MotorController *motor, bool enable, float min_deg, float max_deg);

/**
 * @brief  目標到達判定（Motor_IsAtTarget）の許容誤差と保持時間を設定する
 * @param  motor          制御器へのポインタ
 * @param  pos_tol_deg    位置制御時の許容角度誤差 [deg]（0 以下で位置到達判定無効）
 * @param  vel_tol_deg_s  許容速度誤差 [deg/s]（位置制御時は静止判定、速度制御時は速度一致判定）
 * @param  hold_time_sec  許容範囲内を維持すべき連続時間 [s]
 */
void Motor_SetTargetTolerance(MotorController *motor, float pos_tol_deg, float vel_tol_deg_s, float hold_time_sec);

/**
 * @brief  モータの正転・逆転方向をソフトウェア上で反転する
 * @param  motor     制御器へのポインタ
 * @param  reversed  true: エンコーダ差分と出力をともに反転, false: 通常
 */
void Motor_SetReversed(MotorController *motor, bool reversed);

/* ============================================================================
 * 安全機能設定・状態取得
 * ============================================================================ */

/**
 * @brief  指令タイムアウト（通信途絶時の自動停止）時間を設定する
 * @param  motor        制御器へのポインタ
 * @param  timeout_sec  タイムアウト時間 [s]（0 以下で監視無効）
 */
void Motor_SetCommandTimeout(MotorController *motor, float timeout_sec);

/**
 * @brief  ストール（高出力のまま動かない拘束状態）検知を設定する
 * @param  motor             制御器へのポインタ
 * @param  output_thresh     出力絶対値のしきい値（0 以下で監視無効）
 * @param  vel_thresh_deg_s  静止とみなす角速度絶対値のしきい値 [deg/s]
 * @param  time_limit_sec    条件成立が継続してストール確定となる時間 [s]
 */
void Motor_SetStallDetection(MotorController *motor, float output_thresh, float vel_thresh_deg_s, float time_limit_sec);

/**
 * @brief  タイムアウト監視タイマーをリセットする（指令更新なしで通信生存のみ通知したい場合に使用）
 * @param  motor  制御器へのポインタ
 */
void Motor_FeedWatchdog(MotorController *motor);

/**
 * @brief  ストール・タイムアウト等のエラー状態を解除し、現在位置で安全に復帰させる
 * @param  motor  制御器へのポインタ
 */
void Motor_ClearError(MotorController *motor);

/**
 * @brief  ストール検知が発生中かを取得する
 * @param  motor  制御器へのポインタ
 * @retval true   ストール発生中（出力停止）
 * @retval false  正常
 */
bool Motor_IsStalled(const MotorController *motor);

/**
 * @brief  通信タイムアウトが発生中かを取得する
 * @param  motor  制御器へのポインタ
 * @retval true   タイムアウト発生中（出力停止）
 * @retval false  正常
 */
bool Motor_IsTimedOut(const MotorController *motor);

/**
 * @brief  目標値に到達して保持時間を満たしたかを取得する
 * @param  motor  制御器へのポインタ
 * @retval true   目標到達済み
 * @retval false  未到達（または判定無効）
 */
bool Motor_IsAtTarget(const MotorController *motor);

/* ============================================================================
 * 制御指令・周期更新
 * ============================================================================ */

/**
 * @brief  位置制御の目標角度を設定する（ウォッチドッグも同時にリセットされる）
 * @param  motor       制御器へのポインタ
 * @param  target_deg  目標角度 [deg]（可動域リミット有効時は自動でクランプ）
 */
void Motor_SetTargetAngle(MotorController *motor, float target_deg);

/**
 * @brief  速度制御の目標角速度を設定する（ウォッチドッグも同時にリセットされる）
 * @param  motor             制御器へのポインタ
 * @param  target_vel_deg_s  目標角速度 [deg/s]（max_vel の範囲内に自動でクランプ）
 */
void Motor_SetTargetVelocity(MotorController *motor, float target_vel_deg_s);

/**
 * @brief  現在角度の座標系リセットを予約する（ホーミング完了時等に使用）
 * @param  motor        制御器へのポインタ
 * @param  current_deg  現在位置に割り当てる角度 [deg]
 * @note   割り込み競合を避けるため、実際の反映は次回の Motor_Update() 冒頭で行われる
 */
void Motor_ResetAngle(MotorController *motor, float current_deg);

/**
 * @brief  モータ制御を 1 ステップ更新する（タイマー割り込み等から dt 周期で呼び出す）
 * @param  motor  制御器へのポインタ
 */
void Motor_Update(MotorController *motor);

#ifdef __cplusplus
}
#endif

#endif /* INC_MOTOR_CONTROLLER_H_ */
