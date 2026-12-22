/**
 * @file    robomas_1axis_example.c
 * @brief   RoboMaster M2006 (ESC ID=1) 1軸位置制御の最小サンプル
 *
 * @note    このファイルは直接ビルドせず、CubeMX で生成した main.c の
 *          各 USER CODE ブロックへ必要な部分をコピーして使用してください。
 *
 * 前提となる CubeMX 設定（STM32G474RE の例）:
 *   - FDCAN1: 1 Mbps (Classic CAN, Normal Mode), FDCAN1_IT0 割り込み有効
 *   - TIM6  : 1 ms 周期 (170 MHz 時 PSC=169, ARR=999), TIM6 global interrupt 有効
 */

/* ============================================================================
 * 1. USER CODE BEGIN Includes に追記
 * ============================================================================ */
#include "stm32_can_adapter.h"
#include "robomas_group.h"


/* ============================================================================
 * 2. USER CODE BEGIN PV に追記
 * ============================================================================ */
#define RM_NUM  1
#define RM_DT   0.001f  // 制御周期 1ms

static MotorController rm_motors[RM_NUM];
static RobomasHW       rm_hws[RM_NUM];
static RobomasGroup    rm_group;


/* ============================================================================
 * 3. USER CODE BEGIN 2 に追記（MX_FDCAN1_Init / MX_TIM6_Init の後）
 * ============================================================================ */
void Example_Init(void) {
    // 1. グループ初期化とモータ登録（配列 index=0, ESC ID=1, M2006, 外部減速比=1.0）
    RobomasGroup_Init(&rm_group, STM32_CAN_Transmit, &hfdcan1, rm_motors, rm_hws, RM_NUM);
    RobomasGroup_AttachMotor(&rm_group, 0, 1, ROBOMAS_M2006, 1.0f, RM_DT);

    // 2. PID ゲイン・制御モード設定
    Motor_SetPIDGains(&rm_motors[0],
                      8.0f, 0.0f, 0.0f, 720.0f,     // 角度PID (Kp, Ki, Kd, max_vel[deg/s])
                      15.0f, 80.0f, 0.0f, 8000.0f); // 速度PID (Kp, Ki, Kd, max_out)
    Motor_SetMode(&rm_motors[0], MOTOR_MODE_POSITION);

    // 3. 安全のため最初は Disable にしてから CAN と制御タイマを開始
    Motor_SetEnable(&rm_motors[0], false);

    STM32_CAN_StartRobomas(&hfdcan1);
    HAL_TIM_Base_Start_IT(&htim6);

    // 4. 起動待ちのあと Enable にして動作開始
    HAL_Delay(500);
    Motor_SetEnable(&rm_motors[0], true);
}


/* ============================================================================
 * 4. USER CODE BEGIN WHILE (while(1) ループ内) に追記
 * ============================================================================ */
void Example_Loop(void) {
    // 2秒ごとに 90° と 0° を往復
    Motor_SetTargetAngle(&rm_motors[0], 90.0f);
    HAL_Delay(2000);

    Motor_SetTargetAngle(&rm_motors[0], 0.0f);
    HAL_Delay(2000);
}


/* ============================================================================
 * 5. USER CODE BEGIN 4 に追記（割り込みコールバック）
 * ============================================================================ */

// FDCAN 受信割り込み（STM32G4 / H7 系）
// ※ bxCAN (STM32F4 / F3 等) を使う場合は HAL_CAN_RxFifo0MsgPendingCallback に置き換える
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    if (hfdcan->Instance == FDCAN1 && (RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE)) {
        uint32_t std_id = 0;
        uint8_t  data[8];
        while (STM32_CAN_ReadRxFifo0(hfdcan, &std_id, data)) {
            RobomasGroup_ProcessRx(&rm_group, std_id, data);
        }
    }
}

// 1ms 周期タイマ割り込み
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM6) {
        RobomasGroup_UpdateAndTransmit(&rm_group);
    }
}
