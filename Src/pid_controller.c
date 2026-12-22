/**
 * @file    pid_controller.c
 * @brief   汎用 PID 制御器の実装
 * @date    2026/11/11
 * @author  strife-rm
 *
 * @details
 * 主な設計上の工夫:
 * - 微分先行型 (Derivative on Measurement): 目標値の急変による微分キックを防止
 * - 動的クランプ (Dynamic Clamping): P+D 項の残り枠に I 項を制限しワインドアップを防止
 * - 異常値ガード: NaN/Inf や負ゲインによる正帰還暴走を防止
 */

#include "pid_controller.h"
#include <math.h>
#include <stddef.h>

/**
 * @brief  角度 [deg] を [-180, 180) の範囲に正規化する内部関数
 * @param  angle  正規化前の角度 [deg]
 * @return [-180, 180) に収めた角度 [deg]
 */
static float NormalizeAngleDeg(float angle) {
	float mod = fmodf(angle + 180.0f, 360.0f);
	if (mod < 0.0f) {
		mod += 360.0f;
	}
	return mod - 180.0f;
}

void PID_Init(PIDController *pid, float Kp, float Ki, float Kd, float dt, float out_min, float out_max) {
	if (pid == NULL) return;

	// ゼロ除算や極小 dt による微分項の発散を防ぐため下限を設ける
	pid->dt = (isfinite(dt) && dt > 0.00001f) ? dt : 0.001f;
	pid->is_angle_mode = false;
	PID_SetConfig(pid, Kp, Ki, Kd, out_min, out_max);
	PID_Reset(pid);
}

void PID_SetConfig(PIDController *pid, float Kp, float Ki, float Kd, float out_min, float out_max) {
	if (pid == NULL) return;

	// 負のゲインや NaN による正帰還暴走を防止
	pid->Kp = (isfinite(Kp) && Kp >= 0.0f) ? Kp : 0.0f;
	pid->Ki = (isfinite(Ki) && Ki >= 0.0f) ? Ki : 0.0f;
	pid->Kd = (isfinite(Kd) && Kd >= 0.0f) ? Kd : 0.0f;

	if (!isfinite(out_min) || !isfinite(out_max)) {
		pid->out_min = 0.0f;
		pid->out_max = 0.0f;
	} else if (out_min <= out_max) {
		pid->out_min = out_min;
		pid->out_max = out_max;
	} else {
		// 上下限が逆転して渡された場合は自動で入れ替え
		pid->out_min = out_max;
		pid->out_max = out_min;
	}
}

void PID_EnableAngleMode(PIDController *pid, bool enable) {
	if (pid == NULL) return;
	pid->is_angle_mode = enable;
}

void PID_Reset(PIDController *pid) {
	if (pid == NULL) return;
	pid->integral_out     = 0.0f;
	pid->prev_measurement = 0.0f;
	pid->is_first_run     = true;
}

float PID_Update(PIDController *pid, float target, float current) {
	if (pid == NULL || !isfinite(target) || !isfinite(current)) {
		return 0.0f;
	}

	// 偏差計算（角度モード時は最短経路へ正規化）
	float error = target - current;
	if (pid->is_angle_mode) {
		error = NormalizeAngleDeg(error);
	}

	// P 項（比例）
	float p_out = pid->Kp * error;

	// D 項（微分先行型：測定値の変化率にマイナスを掛けて目標値ステップ時のキックを防止）
	float d_out = 0.0f;
	if (pid->is_first_run) {
		pid->prev_measurement = current;
		pid->is_first_run     = false;
	} else {
		float delta_meas = current - pid->prev_measurement;
		if (pid->is_angle_mode) {
			delta_meas = NormalizeAngleDeg(delta_meas);
		}
		float derivative = -delta_meas / pid->dt;
		d_out = pid->Kd * derivative;
		pid->prev_measurement = current;
	}

	// I 項（積分＋動的クランプによるアンチワインドアップ）
	if (pid->Ki > 0.0f) {
		pid->integral_out += pid->Ki * error * pid->dt;

		// P+D 項で使い切れなかった残り枠を I 項の上下限とする
		float pd_out = p_out + d_out;
		float i_max  = (pid->out_max > pd_out) ? (pid->out_max - pd_out) : 0.0f;
		float i_min  = (pid->out_min < pd_out) ? (pid->out_min - pd_out) : 0.0f;

		if (pid->integral_out > i_max) {
			pid->integral_out = i_max;
		} else if (pid->integral_out < i_min) {
			pid->integral_out = i_min;
		}
	} else {
		pid->integral_out = 0.0f;
	}

	// 合算および最終出力クランプ
	float output = p_out + pid->integral_out + d_out;
	if (output > pid->out_max) {
		output = pid->out_max;
	} else if (output < pid->out_min) {
		output = pid->out_min;
	}

	return output;
}
