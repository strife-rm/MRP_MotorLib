/**
 * @file    cascade_pid.h
 * @brief   位置・速度カスケード PID 制御器
 * @date    2026/11/30
 * @author  strife-rm
 *
 * @details
 * 制御ブロック構成:
 *   目標角度 [deg] -> [角度 PID (外側)] -> 目標角速度 [deg/s] -> [速度 PID (内側)] -> 出力 (電流/PWM)
 */

#ifndef INC_CASCADE_PID_H_
#define INC_CASCADE_PID_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include "pid_controller.h"

/**
 * @brief  カスケード PID 制御器（角度 PID と速度 PID の組）
 */
typedef struct {
	PIDController angle_pid;    /**< 外側ループ: 目標角度 [deg] -> 目標角速度 [deg/s] */
	PIDController velocity_pid; /**< 内側ループ: 目標角速度 [deg/s] -> 制御出力（電流値・PWM 等） */
} CascadePIDController;

/**
 * @brief  カスケード PID 制御器を初期化する
 * @param  ctrl          制御器へのポインタ
 * @param  angle_kp      角度 PID 比例ゲイン
 * @param  angle_ki      角度 PID 積分ゲイン
 * @param  angle_kd      角度 PID 微分ゲイン
 * @param  dt_angle      角度ループの制御周期 [s]
 * @param  max_velocity  目標角速度の上限絶対値 [deg/s]（[-max, +max] に制限）
 * @param  vel_kp        速度 PID 比例ゲイン
 * @param  vel_ki        速度 PID 積分ゲイン
 * @param  vel_kd        速度 PID 微分ゲイン
 * @param  dt_vel        速度ループの制御周期 [s]
 * @param  max_output    最終出力の上限絶対値（[-max, +max] に制限）
 * @note   初期状態では最短経路モード（360°ラップ）は無効（多回転対応）
 */
void CascadePID_Init(CascadePIDController *ctrl,
		float angle_kp, float angle_ki, float angle_kd, float dt_angle, float max_velocity,
		float vel_kp, float vel_ki, float vel_kd, float dt_vel, float max_output);

/**
 * @brief  実行中に外側・内側の PID ゲインと出力上限を変更する（内部状態は保持）
 * @param  ctrl          制御器へのポインタ
 * @param  angle_kp      角度 PID 比例ゲイン
 * @param  angle_ki      角度 PID 積分ゲイン
 * @param  angle_kd      角度 PID 微分ゲイン
 * @param  max_velocity  目標角速度の上限絶対値 [deg/s]
 * @param  vel_kp        速度 PID 比例ゲイン
 * @param  vel_ki        速度 PID 積分ゲイン
 * @param  vel_kd        速度 PID 微分ゲイン
 * @param  max_output    最終出力の上限絶対値
 */
void CascadePID_SetConfig(CascadePIDController *ctrl,
		float angle_kp, float angle_ki, float angle_kd, float max_velocity,
		float vel_kp, float vel_ki, float vel_kd, float max_output);

/**
 * @brief  外側角度 PID の最短経路モード（[-180, 180) deg ラップ）を切り替える
 * @param  ctrl    制御器へのポインタ
 * @param  enable  true: 最短経路制御（ステアリング等）, false: 多回転制御（通常）
 */
void CascadePID_EnableShortestPath(CascadePIDController *ctrl, bool enable);

/**
 * @brief  角度・速度両方の PID 内部状態（積分項・前回測定値）をリセットする
 * @param  ctrl  制御器へのポインタ
 */
void CascadePID_Reset(CascadePIDController *ctrl);

/**
 * @brief  カスケード PID を 1 ステップ更新し、最終制御出力を計算する
 * @param  ctrl              制御器へのポインタ
 * @param  target_angle      目標角度 [deg]
 * @param  current_angle     現在角度 [deg]
 * @param  current_velocity  現在角速度 [deg/s]
 * @return [-max_output, +max_output] に制限された最終出力（ctrl == NULL 時は 0.0f）
 */
float CascadePID_Update(CascadePIDController *ctrl, float target_angle, float current_angle, float current_velocity);

#ifdef __cplusplus
}
#endif

#endif /* INC_CASCADE_PID_H_ */
