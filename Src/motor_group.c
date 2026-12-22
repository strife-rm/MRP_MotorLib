/**
 * @file    motor_group.c
 * @brief   汎用マルチ DC モータ管理・STM32 タイマ/GPIO 出力ブリッジの実装
 * @date    2026/12/14
 * @author  strife-rm
 */

#include "motor_group.h"

void MotorHW_ConfigDirPWM(MotorHW *hw,
                          TIM_HandleTypeDef *htim_enc,
                          TIM_HandleTypeDef *htim_pwm, uint32_t pwm_ch,
                          GPIO_TypeDef *dir_port, uint16_t dir_pin,
                          float pwm_max_arr) {
	if (hw == NULL) return;
	hw->driver_type = MOTOR_DRIVER_DIR_PWM;
	hw->htim_enc    = htim_enc;
	hw->htim_pwm    = htim_pwm;
	hw->pwm_ch_a    = pwm_ch;
	hw->pwm_ch_b    = 0;
	hw->dir_port    = dir_port;
	hw->dir_pin     = dir_pin;
	hw->pwm_max_arr = (pwm_max_arr > 0.0f) ? pwm_max_arr : 0.0f;
	hw->last_dir    = 0;
}

void MotorHW_ConfigPwmPwm(MotorHW *hw,
                          TIM_HandleTypeDef *htim_enc,
                          TIM_HandleTypeDef *htim_pwm, uint32_t pwm_ch_a, uint32_t pwm_ch_b,
                          float pwm_max_arr) {
	if (hw == NULL) return;
	hw->driver_type = MOTOR_DRIVER_PWM_PWM;
	hw->htim_enc    = htim_enc;
	hw->htim_pwm    = htim_pwm;
	hw->pwm_ch_a    = pwm_ch_a;
	hw->pwm_ch_b    = pwm_ch_b;
	hw->dir_port    = NULL;
	hw->dir_pin     = 0;
	hw->pwm_max_arr = (pwm_max_arr > 0.0f) ? pwm_max_arr : 0.0f;
	hw->last_dir    = 0;
}

uint16_t MotorHW_GetEncoderCount(void *user_ctx) {
	MotorHW *hw = (MotorHW *)user_ctx;
	if (hw == NULL || hw->htim_enc == NULL) return 0;
	return (uint16_t)__HAL_TIM_GET_COUNTER(hw->htim_enc);
}

void MotorHW_SetOutput(void *user_ctx, float duty) {
	MotorHW *hw = (MotorHW *)user_ctx;
	if (hw == NULL || hw->htim_pwm == NULL) return;

	if (duty > hw->pwm_max_arr)  duty = hw->pwm_max_arr;
	if (duty < -hw->pwm_max_arr) duty = -hw->pwm_max_arr;

	// 微小出力でのハンチングや不要な切替を防ぐため ±10.0f の不感帯を設ける
	int8_t req_dir = 0;
	if (duty > 10.0f) {
		req_dir = 1;
	} else if (duty < -10.0f) {
		req_dir = -1;
	}

	// 正転⇔逆転の直接切替時は、H ブリッジ保護のため 1 周期分デッドタイム（ゼロ出力）を挿入
	if ((hw->last_dir == 1 && req_dir == -1) || (hw->last_dir == -1 && req_dir == 1)) {
		__HAL_TIM_SET_COMPARE(hw->htim_pwm, hw->pwm_ch_a, 0);
		if (hw->driver_type == MOTOR_DRIVER_PWM_PWM) {
			__HAL_TIM_SET_COMPARE(hw->htim_pwm, hw->pwm_ch_b, 0);
		}
		hw->last_dir = 0;
		return;
	}

	if (hw->driver_type == MOTOR_DRIVER_DIR_PWM) {
		if (req_dir == 1) {
			if (hw->dir_port != NULL) {
				HAL_GPIO_WritePin(hw->dir_port, hw->dir_pin, GPIO_PIN_RESET);
			}
			__HAL_TIM_SET_COMPARE(hw->htim_pwm, hw->pwm_ch_a, (uint32_t)duty);
		} else if (req_dir == -1) {
			if (hw->dir_port != NULL) {
				HAL_GPIO_WritePin(hw->dir_port, hw->dir_pin, GPIO_PIN_SET);
			}
			__HAL_TIM_SET_COMPARE(hw->htim_pwm, hw->pwm_ch_a, (uint32_t)(-duty));
		} else {
			__HAL_TIM_SET_COMPARE(hw->htim_pwm, hw->pwm_ch_a, 0);
		}
	} else {
		// MOTOR_DRIVER_PWM_PWM（ch_a: 逆転側, ch_b: 正転側）
		if (req_dir == 1) {
			__HAL_TIM_SET_COMPARE(hw->htim_pwm, hw->pwm_ch_a, 0);
			__HAL_TIM_SET_COMPARE(hw->htim_pwm, hw->pwm_ch_b, (uint32_t)duty);
		} else if (req_dir == -1) {
			__HAL_TIM_SET_COMPARE(hw->htim_pwm, hw->pwm_ch_a, (uint32_t)(-duty));
			__HAL_TIM_SET_COMPARE(hw->htim_pwm, hw->pwm_ch_b, 0);
		} else {
			__HAL_TIM_SET_COMPARE(hw->htim_pwm, hw->pwm_ch_a, 0);
			__HAL_TIM_SET_COMPARE(hw->htim_pwm, hw->pwm_ch_b, 0);
		}
	}

	hw->last_dir = req_dir;
}

void MotorGroup_Init(MotorGroup *group, MotorController *controllers, MotorHW *hws, size_t count) {
	if (group == NULL) return;
	group->controllers = controllers;
	group->hws         = hws;
	group->count       = count;
}

void MotorGroup_AttachMotor(MotorGroup *group, size_t index, float cpr, float gear_ratio, float dt) {
	if (group == NULL || group->controllers == NULL || group->hws == NULL) return;
	if (index >= group->count) return;

	MotorHW *hw = &group->hws[index];

	if (hw->htim_enc != NULL) {
		HAL_TIM_Encoder_Start(hw->htim_enc, TIM_CHANNEL_ALL);
	}
	if (hw->htim_pwm != NULL) {
		HAL_TIM_PWM_Start(hw->htim_pwm, hw->pwm_ch_a);
		if (hw->driver_type == MOTOR_DRIVER_PWM_PWM) {
			HAL_TIM_PWM_Start(hw->htim_pwm, hw->pwm_ch_b);
		}
	}

	Motor_Init(&group->controllers[index], cpr, gear_ratio, dt,
			   MotorHW_GetEncoderCount, MotorHW_SetOutput, hw);
}

void MotorGroup_UpdateAll(MotorGroup *group) {
	if (group == NULL || group->controllers == NULL) return;
	for (size_t i = 0; i < group->count; i++) {
		Motor_Update(&group->controllers[i]);
	}
}

void MotorGroup_SetEnableAll(MotorGroup *group, bool enable) {
	if (group == NULL || group->controllers == NULL) return;
	for (size_t i = 0; i < group->count; i++) {
		Motor_SetEnable(&group->controllers[i], enable);
	}
}

void MotorGroup_EmergencyStop(MotorGroup *group) {
	MotorGroup_SetEnableAll(group, false);
}

void MotorGroup_ClearAllErrors(MotorGroup *group) {
	if (group == NULL || group->controllers == NULL) return;
	for (size_t i = 0; i < group->count; i++) {
		Motor_ClearError(&group->controllers[i]);
	}
}

bool MotorGroup_HasAnyError(const MotorGroup *group) {
	if (group == NULL || group->controllers == NULL) return false;
	for (size_t i = 0; i < group->count; i++) {
		if (Motor_IsStalled(&group->controllers[i]) || Motor_IsTimedOut(&group->controllers[i])) {
			return true;
		}
	}
	return false;
}

bool MotorGroup_AreAllAtTarget(const MotorGroup *group) {
	if (group == NULL || group->controllers == NULL || group->count == 0) return false;
	for (size_t i = 0; i < group->count; i++) {
		if (!Motor_IsAtTarget(&group->controllers[i])) {
			return false;
		}
	}
	return true;
}
