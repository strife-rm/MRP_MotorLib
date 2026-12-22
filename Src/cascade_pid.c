/**
 * @file    cascade_pid.c
 * @brief   位置・速度カスケード PID 制御器の実装
 * @date    2026/12/01
 * @author  strife-rm
 */

#include "cascade_pid.h"
#include <stddef.h>
#include <math.h>

void CascadePID_Init(CascadePIDController *ctrl,
					float angle_kp, float angle_ki, float angle_kd, float dt_angle, float max_velocity,
					float vel_kp, float vel_ki, float vel_kd, float dt_vel, float max_output) {
	if (ctrl == NULL) return;

	// 負値が渡されても対称な上下限 [-max, +max] になるよう絶対値化
	float max_vel = fabsf(max_velocity);
	float max_out = fabsf(max_output);

	// 外側: 角度 PID（デフォルトは多回転対応のため角度ラップ無効）
	PID_Init(&ctrl->angle_pid, angle_kp, angle_ki, angle_kd, dt_angle, -max_vel, max_vel);
	PID_EnableAngleMode(&ctrl->angle_pid, false);

	// 内側: 速度 PID
	PID_Init(&ctrl->velocity_pid, vel_kp, vel_ki, vel_kd, dt_vel, -max_out, max_out);
	PID_EnableAngleMode(&ctrl->velocity_pid, false);
}

void CascadePID_SetConfig(CascadePIDController *ctrl,
						float angle_kp, float angle_ki, float angle_kd, float max_velocity,
						float vel_kp, float vel_ki, float vel_kd, float max_output) {
	if (ctrl == NULL) return;

	float max_vel = fabsf(max_velocity);
	float max_out = fabsf(max_output);

	PID_SetConfig(&ctrl->angle_pid, angle_kp, angle_ki, angle_kd, -max_vel, max_vel);
	PID_SetConfig(&ctrl->velocity_pid, vel_kp, vel_ki, vel_kd, -max_out, max_out);
}

void CascadePID_EnableShortestPath(CascadePIDController *ctrl, bool enable) {
	if (ctrl == NULL) return;
	// 最短経路ラップは外側の角度ループのみに適用する
	PID_EnableAngleMode(&ctrl->angle_pid, enable);
}

void CascadePID_Reset(CascadePIDController *ctrl) {
	if (ctrl == NULL) return;
	PID_Reset(&ctrl->angle_pid);
	PID_Reset(&ctrl->velocity_pid);
}

float CascadePID_Update(CascadePIDController *ctrl, float target_angle, float current_angle, float current_velocity) {
	if (ctrl == NULL) return 0.0f;

	// 1. 外側ループで目標角速度を算出
	float target_velocity = PID_Update(&ctrl->angle_pid, target_angle, current_angle);
	// 2. 内側ループで目標角速度に追従するための制御出力を算出
	float output = PID_Update(&ctrl->velocity_pid, target_velocity, current_velocity);
	return output;
}
