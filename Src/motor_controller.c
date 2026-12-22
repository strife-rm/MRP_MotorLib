/**
 * @file    motor_controller.c
 * @brief   汎用モータ制御ライブラリの実装
 * @date    2026/12/01
 * @author  strife-rm
 */

#include "motor_controller.h"
#include <stddef.h>
#include <math.h>

/**
 * @brief  可動域リミットが有効な場合に角度を [min_angle, max_angle] へクランプする内部関数
 */
static float ClampAngleIfLimited(const MotorController *motor, float deg) {
	if (motor->use_angle_limits) {
		if (deg > motor->max_angle) deg = motor->max_angle;
		if (deg < motor->min_angle) deg = motor->min_angle;
	}
	return deg;
}

void Motor_Init(MotorController *motor, float cpr, float gear_ratio, float dt,
				MotorGetEncoderCountFunc_t get_encoder_count,
				MotorSetOutputFunc_t set_output,
				void *user_ctx) {
	if (motor == NULL) return;

	motor->get_encoder_count = get_encoder_count;
	motor->set_output        = set_output;
	motor->user_ctx          = user_ctx;
	motor->dt                = (isfinite(dt) && dt > 0.00001f) ? dt : 0.001f;

	// 4 逓倍エンコーダ想定で出力軸 1 回転 (360 deg) あたりのパルス数から換算係数を算出
	float denom = cpr * 4.0f * gear_ratio;
	motor->deg_per_pulse = (isfinite(denom) && denom > 0.00001f) ? (360.0f / denom) : 1.0f;
	motor->is_reversed   = false;

	motor->prev_raw_count         = 0;
	motor->is_encoder_initialized = false;
	motor->total_pulses           = 0;

	motor->reset_requested = false;
	motor->reset_angle_val = 0.0f;

	motor->is_enabled         = true;
	motor->was_enabled        = true;
	motor->current_angle      = 0.0f;
	motor->current_velocity   = 0.0f;
	motor->target_angle       = 0.0f;
	motor->velocity_lpf_alpha = 0.6f;

	motor->mode            = MOTOR_MODE_POSITION;
	motor->target_velocity = 0.0f;
	motor->ramped_velocity = 0.0f;
	motor->max_accel       = 0.0f;
	motor->max_decel       = 0.0f;

	// 可動域リミット・目標到達判定の初期値（デフォルト無効）
	motor->use_angle_limits      = false;
	motor->min_angle             = -180.0f;
	motor->max_angle             = 180.0f;
	motor->shortest_path_enabled = false;

	motor->pos_tolerance       = 0.0f;
	motor->vel_tolerance       = 0.0f;
	motor->at_target_hold_time = 0.0f;
	motor->at_target_timer     = 0.0f;
	motor->is_at_target        = false;

	// 安全機能の初期値（デフォルト無効）
	motor->cmd_timeout_sec     = 0.0f;
	motor->time_since_last_cmd = 0.0f;
	motor->is_timed_out        = false;

	motor->stall_output_threshold = 0.0f;
	motor->stall_vel_threshold    = 0.0f;
	motor->stall_time_limit       = 0.0f;
	motor->stall_timer            = 0.0f;
	motor->is_stalled             = false;

	CascadePID_Init(&motor->pid, 0.0f, 0.0f, 0.0f, motor->dt, 0.0f,
					0.0f, 0.0f, 0.0f, motor->dt, 0.0f);
}

void Motor_SetPIDGains(MotorController *motor,
					   float pos_kp, float pos_ki, float pos_kd, float max_vel,
					   float vel_kp, float vel_ki, float vel_kd, float max_out) {
	if (motor == NULL) return;
	CascadePID_SetConfig(&motor->pid,
						 pos_kp, pos_ki, pos_kd, max_vel,
						 vel_kp, vel_ki, vel_kd, max_out);
}

void Motor_SetVelocityLPF(MotorController *motor, float alpha) {
	if (motor == NULL || !isfinite(alpha)) return;
	if (alpha > 1.0f)  alpha = 1.0f;
	if (alpha < 0.01f) alpha = 0.01f;
	motor->velocity_lpf_alpha = alpha;
}

void Motor_EnableShortestPath(MotorController *motor, bool enable) {
	if (motor == NULL) return;
	motor->shortest_path_enabled = enable;
	CascadePID_EnableShortestPath(&motor->pid, enable);
}

void Motor_SetEnable(MotorController *motor, bool enable) {
	if (motor == NULL) return;
	motor->is_enabled = enable;
	if (!enable) {
		motor->stall_timer     = 0.0f;
		motor->is_stalled      = false;
		motor->at_target_timer = 0.0f;
		motor->is_at_target    = false;
	}
}

void Motor_SetMode(MotorController *motor, MotorControlMode mode) {
	if (motor == NULL || motor->mode == mode) return;

	motor->mode            = mode;
	motor->at_target_timer = 0.0f;
	motor->is_at_target    = false;
	CascadePID_Reset(&motor->pid);

	// モード切替直後の急発進を防ぐため、現在値へバンプレスに引き継ぐ
	if (mode == MOTOR_MODE_POSITION) {
		motor->target_angle = ClampAngleIfLimited(motor, motor->current_angle);
	} else {
		motor->target_velocity = 0.0f;
		motor->ramped_velocity = motor->current_velocity;
	}
}

void Motor_SetMaxAccel(MotorController *motor, float max_accel_deg_s2) {
	if (motor == NULL || !isfinite(max_accel_deg_s2)) return;
	float val = (max_accel_deg_s2 > 0.0f) ? max_accel_deg_s2 : 0.0f;
	motor->max_accel = val;
	motor->max_decel = val;
}

void Motor_SetAccelDecel(MotorController *motor, float max_accel_deg_s2, float max_decel_deg_s2) {
	if (motor == NULL) return;
	if (isfinite(max_accel_deg_s2)) {
		motor->max_accel = (max_accel_deg_s2 > 0.0f) ? max_accel_deg_s2 : 0.0f;
	}
	if (isfinite(max_decel_deg_s2)) {
		motor->max_decel = (max_decel_deg_s2 > 0.0f) ? max_decel_deg_s2 : 0.0f;
	}
}

void Motor_SetAngleLimits(MotorController *motor, bool enable, float min_deg, float max_deg) {
	if (motor == NULL) return;
	if (enable && isfinite(min_deg) && isfinite(max_deg)) {
		if (min_deg > max_deg) {
			float tmp = min_deg;
			min_deg = max_deg;
			max_deg = tmp;
		}
		motor->use_angle_limits = true;
		motor->min_angle        = min_deg;
		motor->max_angle        = max_deg;
		motor->target_angle     = ClampAngleIfLimited(motor, motor->target_angle);
	} else {
		motor->use_angle_limits = false;
	}
}

void Motor_SetTargetTolerance(MotorController *motor, float pos_tol_deg, float vel_tol_deg_s, float hold_time_sec) {
	if (motor == NULL) return;
	motor->pos_tolerance       = (isfinite(pos_tol_deg) && pos_tol_deg > 0.0f) ? pos_tol_deg : 0.0f;
	motor->vel_tolerance       = (isfinite(vel_tol_deg_s) && vel_tol_deg_s > 0.0f) ? vel_tol_deg_s : 0.0f;
	motor->at_target_hold_time = (isfinite(hold_time_sec) && hold_time_sec > 0.0f) ? hold_time_sec : 0.0f;
	motor->at_target_timer     = 0.0f;
	motor->is_at_target        = false;
}

void Motor_SetReversed(MotorController *motor, bool reversed) {
	if (motor == NULL || motor->is_reversed == reversed) return;
	motor->is_reversed = reversed;
	CascadePID_Reset(&motor->pid);
	motor->target_angle    = ClampAngleIfLimited(motor, motor->current_angle);
	motor->target_velocity = 0.0f;
	motor->ramped_velocity = 0.0f;
	motor->at_target_timer = 0.0f;
	motor->is_at_target    = false;
}

void Motor_SetCommandTimeout(MotorController *motor, float timeout_sec) {
	if (motor == NULL || !isfinite(timeout_sec)) return;
	motor->cmd_timeout_sec     = (timeout_sec > 0.0f) ? timeout_sec : 0.0f;
	motor->time_since_last_cmd = 0.0f;
	motor->is_timed_out        = false;
}

void Motor_SetStallDetection(MotorController *motor, float output_thresh, float vel_thresh_deg_s, float time_limit_sec) {
	if (motor == NULL) return;
	if (isfinite(output_thresh) && isfinite(vel_thresh_deg_s) && isfinite(time_limit_sec) &&
		output_thresh > 0.0f && time_limit_sec > 0.0f) {
		motor->stall_output_threshold = output_thresh;
		motor->stall_vel_threshold    = (vel_thresh_deg_s >= 0.0f) ? vel_thresh_deg_s : 0.0f;
		motor->stall_time_limit       = time_limit_sec;
	} else {
		motor->stall_output_threshold = 0.0f;
		motor->stall_vel_threshold    = 0.0f;
		motor->stall_time_limit       = 0.0f;
	}
	motor->stall_timer = 0.0f;
	motor->is_stalled  = false;
}

void Motor_FeedWatchdog(MotorController *motor) {
	if (motor == NULL) return;
	motor->time_since_last_cmd = 0.0f;
	motor->is_timed_out        = false;
}

void Motor_ClearError(MotorController *motor) {
	if (motor == NULL) return;
	motor->stall_timer         = 0.0f;
	motor->is_stalled          = false;
	motor->time_since_last_cmd = 0.0f;
	motor->is_timed_out        = false;
	motor->at_target_timer     = 0.0f;
	motor->is_at_target        = false;
	motor->target_angle        = ClampAngleIfLimited(motor, motor->current_angle);
	motor->target_velocity     = 0.0f;
	motor->ramped_velocity     = 0.0f;
	CascadePID_Reset(&motor->pid);
}

bool Motor_IsStalled(const MotorController *motor) {
	return (motor != NULL) ? motor->is_stalled : false;
}

bool Motor_IsTimedOut(const MotorController *motor) {
	return (motor != NULL) ? motor->is_timed_out : false;
}

bool Motor_IsAtTarget(const MotorController *motor) {
	return (motor != NULL) ? motor->is_at_target : false;
}

void Motor_SetTargetAngle(MotorController *motor, float target_deg) {
	if (motor == NULL || !isfinite(target_deg)) return;
	target_deg = ClampAngleIfLimited(motor, target_deg);
	if (fabsf(target_deg - motor->target_angle) > 0.0001f) {
		motor->at_target_timer = 0.0f;
		motor->is_at_target    = false;
	}
	motor->target_angle        = target_deg;
	motor->time_since_last_cmd = 0.0f;
	motor->is_timed_out        = false;
}

void Motor_SetTargetVelocity(MotorController *motor, float target_vel_deg_s) {
	if (motor == NULL || !isfinite(target_vel_deg_s)) return;

	if (target_vel_deg_s > motor->pid.angle_pid.out_max) {
		target_vel_deg_s = motor->pid.angle_pid.out_max;
	} else if (target_vel_deg_s < motor->pid.angle_pid.out_min) {
		target_vel_deg_s = motor->pid.angle_pid.out_min;
	}
	if (fabsf(target_vel_deg_s - motor->target_velocity) > 0.0001f) {
		motor->at_target_timer = 0.0f;
		motor->is_at_target    = false;
	}
	motor->target_velocity     = target_vel_deg_s;
	motor->time_since_last_cmd = 0.0f;
	motor->is_timed_out        = false;
}

void Motor_ResetAngle(MotorController *motor, float current_deg) {
	if (motor == NULL || !isfinite(current_deg)) return;
	// 割り込み内の total_pulses 更新と競合しないよう、リクエストのみ立てて Motor_Update() で反映する
	motor->reset_angle_val = current_deg;
	motor->reset_requested = true;
	motor->at_target_timer = 0.0f;
	motor->is_at_target    = false;
}

void Motor_Update(MotorController *motor) {
	if (motor == NULL || motor->get_encoder_count == NULL || motor->set_output == NULL) {
		return;
	}

	uint16_t current_raw = motor->get_encoder_count(motor->user_ctx);

	// 1. 予約された角度リセットを同期反映
	if (motor->reset_requested) {
		float deg = motor->reset_angle_val;
		motor->prev_raw_count         = current_raw;
		motor->is_encoder_initialized = true;
		motor->total_pulses           = (int64_t)llroundf(deg / motor->deg_per_pulse);
		motor->current_angle          = (float)motor->total_pulses * motor->deg_per_pulse;
		motor->current_velocity       = 0.0f;
		motor->at_target_timer        = 0.0f;
		motor->is_at_target           = false;
		CascadePID_Reset(&motor->pid);
		motor->reset_requested        = false;
	}

	// 2. 初回実行時のエンコーダ基準値同期（起動直後の巨大な差分飛びを防止）
	if (!motor->is_encoder_initialized) {
		motor->prev_raw_count         = current_raw;
		motor->is_encoder_initialized = true;
	}

	// 3. 16-bit 符号付き差分によるラップアラウンド対応のパルス積算
	int16_t delta_cnt = (int16_t)(current_raw - motor->prev_raw_count);
	motor->prev_raw_count = current_raw;
	if (motor->is_reversed) {
		delta_cnt = -delta_cnt;
	}
	motor->total_pulses += delta_cnt;

	float angle = (float)motor->total_pulses * motor->deg_per_pulse;
	motor->current_angle = angle;

	// 4. 角速度算出と一次遅れローパスフィルタ
	float raw_velocity = ((float)delta_cnt * motor->deg_per_pulse) / motor->dt;
	float vel = motor->current_velocity;
	vel += motor->velocity_lpf_alpha * (raw_velocity - vel);
	motor->current_velocity = vel;

	// 5. Disable 状態の処理（出力 0・PID リセット）
	bool enabled = motor->is_enabled;
	if (!enabled) {
		CascadePID_Reset(&motor->pid);
		motor->was_enabled     = false;
		motor->stall_timer     = 0.0f;
		motor->at_target_timer = 0.0f;
		motor->is_at_target    = false;
		motor->set_output(motor->user_ctx, 0.0f);
		return;
	}

	// 6. ストール（拘束）発生中は Motor_ClearError() か Disable まで安全停止を維持
	if (motor->is_stalled) {
		CascadePID_Reset(&motor->pid);
		motor->ramped_velocity = 0.0f;
		motor->at_target_timer = 0.0f;
		motor->is_at_target    = false;
		motor->set_output(motor->user_ctx, 0.0f);
		return;
	}

	// 7. Disable -> Enable 復帰時の急発進防止（現在位置・現在速度を基準にバンプレス復帰）
	if (!motor->was_enabled) {
		motor->target_angle        = ClampAngleIfLimited(motor, angle);
		motor->target_velocity     = 0.0f;
		motor->ramped_velocity     = vel;
		motor->time_since_last_cmd = 0.0f;
		motor->is_timed_out        = false;
		motor->at_target_timer     = 0.0f;
		motor->is_at_target        = false;
		CascadePID_Reset(&motor->pid);
		motor->was_enabled         = true;
	}

	// 8. 通信タイムアウト監視（一定時間指令が途絶えたら出力 0）
	if (motor->cmd_timeout_sec > 0.0f) {
		motor->time_since_last_cmd += motor->dt;
		if (motor->time_since_last_cmd >= motor->cmd_timeout_sec) {
			motor->is_timed_out = true;
		}
	}
	if (motor->is_timed_out) {
		CascadePID_Reset(&motor->pid);
		motor->target_velocity = 0.0f;
		motor->ramped_velocity = 0.0f;
		motor->at_target_timer = 0.0f;
		motor->is_at_target    = false;
		motor->set_output(motor->user_ctx, 0.0f);
		return;
	}

	// 9. モードに応じた PID 計算と目標到達判定
	float output = 0.0f;
	bool  in_tolerance = false;

	if (motor->mode == MOTOR_MODE_POSITION) {
		float clamped_target = ClampAngleIfLimited(motor, motor->target_angle);
		motor->target_angle = clamped_target;
		output = CascadePID_Update(&motor->pid, clamped_target, angle, vel);

		if (motor->pos_tolerance > 0.0f) {
			float pos_err = clamped_target - angle;
			if (motor->shortest_path_enabled) {
				pos_err = remainderf(pos_err, 360.0f);
			}
			bool pos_ok = (fabsf(pos_err) <= motor->pos_tolerance);
			bool vel_ok = (motor->vel_tolerance <= 0.0f) || (fabsf(vel) <= motor->vel_tolerance);
			in_tolerance = (pos_ok && vel_ok);
		}
	} else {
		// CubeMonitor 等から target_velocity を直接書き換えられた場合の上限ガード
		float target_v = motor->target_velocity;
		if (target_v > motor->pid.angle_pid.out_max) {
			target_v = motor->pid.angle_pid.out_max;
			motor->target_velocity = target_v;
		} else if (target_v < motor->pid.angle_pid.out_min) {
			target_v = motor->pid.angle_pid.out_min;
			motor->target_velocity = target_v;
		}

		// 加減速個別スルーレート制限
		float ramped_v = motor->ramped_velocity;
		float diff     = target_v - ramped_v;

		if (diff != 0.0f) {
			// 正転⇔逆転のゼロ跨ぎ時は、減速レートで一度 0 まで落としてから逆方向へ加速する
			bool  crossing_zero = (ramped_v > 0.0f && target_v < 0.0f) || (ramped_v < 0.0f && target_v > 0.0f);
			float step_target   = crossing_zero ? 0.0f : target_v;

			bool  is_decel = (fabsf(step_target) < fabsf(ramped_v));
			float rate     = is_decel ? motor->max_decel : motor->max_accel;

			if (rate > 0.0f) {
				float max_step  = rate * motor->dt;
				float step_diff = step_target - ramped_v;
				if (step_diff > max_step) {
					ramped_v += max_step;
				} else if (step_diff < -max_step) {
					ramped_v -= max_step;
				} else {
					ramped_v = step_target;
				}
			} else {
				ramped_v = step_target;
			}
		}
		motor->ramped_velocity = ramped_v;

		output = PID_Update(&motor->pid.velocity_pid, ramped_v, vel);

		if (motor->vel_tolerance > 0.0f) {
			in_tolerance = (fabsf(target_v - vel) <= motor->vel_tolerance);
		}
	}

	// 10. 目標到達保持タイマー更新
	if (in_tolerance) {
		motor->at_target_timer += motor->dt;
		if (motor->at_target_timer >= motor->at_target_hold_time) {
			motor->is_at_target = true;
		}
	} else {
		motor->at_target_timer = 0.0f;
		motor->is_at_target    = false;
	}

	// 11. ストール（拘束）検知
	if (motor->stall_output_threshold > 0.0f && motor->stall_time_limit > 0.0f) {
		if (fabsf(output) >= motor->stall_output_threshold && fabsf(vel) <= motor->stall_vel_threshold) {
			motor->stall_timer += motor->dt;
			if (motor->stall_timer >= motor->stall_time_limit) {
				motor->is_stalled      = true;
				CascadePID_Reset(&motor->pid);
				motor->target_angle    = angle;
				motor->target_velocity = 0.0f;
				motor->ramped_velocity = 0.0f;
				motor->at_target_timer = 0.0f;
				motor->is_at_target    = false;
				motor->set_output(motor->user_ctx, 0.0f);
				return;
			}
		} else {
			motor->stall_timer = 0.0f;
		}
	}

	// 12. 反転フラグを反映してハードウェアへ出力
	float final_output = motor->is_reversed ? -output : output;
	motor->set_output(motor->user_ctx, final_output);
}
