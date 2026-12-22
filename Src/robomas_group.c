/**
 * @file    robomas_group.c
 * @brief   RoboMaster モータ複数台管理・CAN 通信ブリッジの実装
 * @date    2026/12/15
 * @author  strife-rm
 */

#include "robomas_group.h"
#include <math.h>

/**
 * @brief  MotorController 用の擬似エンコーダ CPR
 * @note   ロボマスの生角度は 13-bit (0〜8191) だが、MotorController の 16-bit
 *         符号付きラップアラウンド差分計算をそのまま利用するため、3 ビット左シフトして
 *         0〜65528 (16-bit フルスケール) へ拡張する。
 *         Motor_Init() 内で 4 逓倍 (cpr * 4) されるため、65536 / 4 = 16384 を渡す。
 */
#define ROBOMAS_ENC_CPR         16384.0f
#define ROBOMAS_M2006_GEAR      36.0f               /**< M2006 内蔵減速比 */
#define ROBOMAS_M3508_GEAR      (3591.0f / 187.0f)  /**< M3508 内蔵減速比 (約 19.2:1) */
#define ROBOMAS_M2006_MAX_CURR  10000.0f            /**< C610 電流指令上限 (±10A 相当) */
#define ROBOMAS_M3508_MAX_CURR  16384.0f            /**< C620 電流指令上限 (±20A 相当) */

uint16_t RobomasHW_GetEncoderCount(void *user_ctx) {
	RobomasHW *hw = (RobomasHW *)user_ctx;
	if (hw == NULL) return 0;
	// 13-bit (0〜8191) を 16-bit 空間へ左シフトして 65536 でラップさせる
	return (uint16_t)(hw->raw_angle << 3);
}

void RobomasHW_SetOutput(void *user_ctx, float output) {
	RobomasHW *hw = (RobomasHW *)user_ctx;
	if (hw == NULL) return;

	if (output > hw->max_current)  output = hw->max_current;
	if (output < -hw->max_current) output = -hw->max_current;
	hw->tx_current = (int16_t)output;
}

void RobomasGroup_Init(RobomasGroup *group,
                       RobomasCanTxFunc_t tx_func, void *can_ctx,
                       MotorController *controllers, RobomasHW *hws, size_t count) {
	if (group == NULL) return;
	group->tx_func      = tx_func;
	group->can_ctx      = can_ctx;
	group->controllers  = controllers;
	group->hws          = hws;
	group->count        = count;
	group->use_tx_0x200 = false;
	group->use_tx_0x1ff = false;
}

void RobomasGroup_AttachMotor(RobomasGroup *group, size_t index,
                              uint8_t esc_id, RobomasType type,
                              float ext_gear_ratio, float dt) {
	if (group == NULL || group->controllers == NULL || group->hws == NULL) return;
	if (index >= group->count || esc_id < 1 || esc_id > 8) return;

	RobomasHW *hw = &group->hws[index];
	hw->esc_id                = esc_id;
	hw->type                  = type;
	hw->max_current           = (type == ROBOMAS_M2006) ? ROBOMAS_M2006_MAX_CURR : ROBOMAS_M3508_MAX_CURR;
	hw->raw_angle             = 0;
	hw->raw_rpm               = 0;
	hw->raw_current           = 0;
	hw->temperature           = 0;
	hw->has_received_first_rx = false;
	hw->tx_current            = 0;

	// 登録された ESC ID に応じて、必要な送信フレーム (0x200 / 0x1FF) だけを有効化
	if (esc_id <= 4) {
		group->use_tx_0x200 = true;
	} else {
		group->use_tx_0x1ff = true;
	}

	float base_gear  = (type == ROBOMAS_M2006) ? ROBOMAS_M2006_GEAR : ROBOMAS_M3508_GEAR;
	float ext_gear   = (isfinite(ext_gear_ratio) && ext_gear_ratio > 0.0001f) ? ext_gear_ratio : 1.0f;
	float total_gear = base_gear * ext_gear;

	Motor_Init(&group->controllers[index], ROBOMAS_ENC_CPR, total_gear, dt,
			   RobomasHW_GetEncoderCount, RobomasHW_SetOutput, hw);
	// 1ms 周期のエンコーダ差分速度ノイズを抑えるため、初期 LPF をやや強めに設定
	Motor_SetVelocityLPF(&group->controllers[index], 0.15f);
}

void RobomasGroup_ProcessRx(RobomasGroup *group, uint32_t std_id, const uint8_t data[8]) {
	if (group == NULL || group->hws == NULL || data == NULL) return;
	if (std_id < 0x201 || std_id > 0x208) return;

	uint8_t esc_id = (uint8_t)(std_id - 0x200);

	for (size_t i = 0; i < group->count; i++) {
		if (group->hws[i].esc_id == esc_id) {
			RobomasHW *hw = &group->hws[i];
			// ロボマスのフィードバックはビッグエンディアン
			hw->raw_angle             = (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
			hw->raw_rpm               = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
			hw->raw_current           = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
			hw->temperature           = data[6];
			hw->has_received_first_rx = true;
			break;
		}
	}
}

void RobomasGroup_UpdateAndTransmit(RobomasGroup *group) {
	if (group == NULL || group->controllers == NULL || group->hws == NULL) return;

	uint8_t tx_buf_200[8] = {0};
	uint8_t tx_buf_1ff[8] = {0};

	for (size_t i = 0; i < group->count; i++) {
		RobomasHW *hw = &group->hws[i];

		// 初回 CAN 受信前は角度が未確定なため、更新をスキップして電流 0 を維持
		if (!hw->has_received_first_rx) {
			hw->tx_current = 0;
			continue;
		}

		Motor_Update(&group->controllers[i]);

		// 各 ESC ID のスロット位置へビッグエンディアンで 16-bit 電流指令値を格納
		int16_t curr = hw->tx_current;
		if (hw->esc_id >= 1 && hw->esc_id <= 4) {
			uint8_t offset = (uint8_t)((hw->esc_id - 1) * 2);
			tx_buf_200[offset]     = (uint8_t)((curr >> 8) & 0xFF);
			tx_buf_200[offset + 1] = (uint8_t)(curr & 0xFF);
		} else if (hw->esc_id >= 5 && hw->esc_id <= 8) {
			uint8_t offset = (uint8_t)((hw->esc_id - 5) * 2);
			tx_buf_1ff[offset]     = (uint8_t)((curr >> 8) & 0xFF);
			tx_buf_1ff[offset + 1] = (uint8_t)(curr & 0xFF);
		}
	}

	if (group->tx_func != NULL) {
		if (group->use_tx_0x200) {
			group->tx_func(group->can_ctx, 0x200, tx_buf_200);
		}
		if (group->use_tx_0x1ff) {
			group->tx_func(group->can_ctx, 0x1FF, tx_buf_1ff);
		}
	}
}

void RobomasGroup_SetEnableAll(RobomasGroup *group, bool enable) {
	if (group == NULL || group->controllers == NULL) return;
	for (size_t i = 0; i < group->count; i++) {
		Motor_SetEnable(&group->controllers[i], enable);
	}
}

void RobomasGroup_EmergencyStop(RobomasGroup *group) {
	RobomasGroup_SetEnableAll(group, false);
}

void RobomasGroup_ClearAllErrors(RobomasGroup *group) {
	if (group == NULL || group->controllers == NULL) return;
	for (size_t i = 0; i < group->count; i++) {
		Motor_ClearError(&group->controllers[i]);
	}
}

bool RobomasGroup_HasAnyError(const RobomasGroup *group) {
	if (group == NULL || group->controllers == NULL) return false;
	for (size_t i = 0; i < group->count; i++) {
		if (Motor_IsStalled(&group->controllers[i]) || Motor_IsTimedOut(&group->controllers[i])) {
			return true;
		}
	}
	return false;
}

bool RobomasGroup_AreAllAtTarget(const RobomasGroup *group) {
	if (group == NULL || group->controllers == NULL || group->count == 0) return false;
	for (size_t i = 0; i < group->count; i++) {
		if (!Motor_IsAtTarget(&group->controllers[i])) {
			return false;
		}
	}
	return true;
}
