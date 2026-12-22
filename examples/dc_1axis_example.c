/**
 * @file    dc_1axis_example.c
 * @brief   DC モータ 1 軸位置制御の最小サンプル（MotorGroup 使用）
 *
 * @note    このファイルは直接ビルドせず、CubeMX で生成した main.c の
 *          各 USER CODE ブロックへ必要な部分をコピーして使用してください。
 *
 * 前提となる CubeMX 設定（STM32G474RE の例）:
 *   - PWM 用タイマ（例: TIM1）   : PWM Generation（例: 20 kHz, ARR = 8499）
 *   - エンコーダ用タイマ（例: TIM3）: Encoder Mode（TI1 and TI2, ARR = 65535）
 *   - 制御周期タイマ（例: TIM6） : 1 ms 周期, TIM6 global interrupt 有効
 *   - DIR ピン（DIR+PWM 時のみ） : GPIO_Output（例: MOTOR_DIR_GPIO_Port / MOTOR_DIR_Pin）
 */

/* ============================================================================
 * 1. USER CODE BEGIN Includes に追記
 * ============================================================================ */
#include "motor_group.h"


/* ============================================================================
 * 2. USER CODE BEGIN PV に追記
 * ============================================================================ */
#define DC_NUM  1
#define DC_DT   0.001f      // 制御周期 1ms
#define DC_ARR  8499.0f     // PWM タイマの ARR 上限値

static MotorHW         dc_hws[DC_NUM];
static MotorController dc_motors[DC_NUM];
static MotorGroup      dc_group;


/* ============================================================================
 * 3. USER CODE BEGIN 2 に追記（MX_TIMx_Init の後）
 * ============================================================================ */
void Example_DC_Init(void) {
    // 1. ドライバ方式に応じてハードウェア設定を登録（どちらか一方を選択）
    // (A) DIR + PWM 1ch 方式（MD20A 等）
    MotorHW_ConfigDirPWM(&dc_hws[0], &htim3, &htim1, TIM_CHANNEL_1,
                         MOTOR_DIR_GPIO_Port, MOTOR_DIR_Pin, DC_ARR);

    // (B) 2ch PWM 方式（逆転 ch_a / 正転 ch_b。使う場合は上の ConfigDirPWM を外す）
    // MotorHW_ConfigPwmPwm(&dc_hws[0], &htim3, &htim1, TIM_CHANNEL_1, TIM_CHANNEL_2, DC_ARR);

    // 2. グループ初期化とモータ登録（内部でエンコーダ・PWM タイマを自動開始）
    MotorGroup_Init(&dc_group, dc_motors, dc_hws, DC_NUM);
    MotorGroup_AttachMotor(&dc_group, 0, 500.0f, 1.0f, DC_DT); // cpr=500, 減速比=1.0, dt=1ms

    // 3. PID ゲイン・モード設定（max_out は DC_ARR 以下に設定）
    Motor_SetPIDGains(&dc_motors[0],
                      5.0f, 0.0f, 0.0f, 360.0f,     // 角度 PID (Kp, Ki, Kd, max_vel[deg/s])
                      10.0f, 50.0f, 0.0f, DC_ARR);  // 速度 PID (Kp, Ki, Kd, max_out)
    Motor_SetMode(&dc_motors[0], MOTOR_MODE_POSITION);

    // 4. 安全のため最初は Disable で開始し、確認後に Enable へ切り替え
    Motor_SetEnable(&dc_motors[0], false);
    HAL_TIM_Base_Start_IT(&htim6);

    HAL_Delay(500);
    Motor_SetEnable(&dc_motors[0], true);
}

/* ============================================================================
 * 4. USER CODE BEGIN WHILE (while(1) ループ内) に追記
 * ============================================================================ */
void Example_DC_Loop(void) {
    // 2 秒ごとに 90° と 0° を往復
    Motor_SetTargetAngle(&dc_motors[0], 90.0f);
    HAL_Delay(2000);

    Motor_SetTargetAngle(&dc_motors[0], 0.0f);
    HAL_Delay(2000);
}


/* ============================================================================
 * 5. USER CODE BEGIN 4 に追記（1ms 周期タイマ割り込み）
 * ============================================================================ */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM6) {
        MotorGroup_UpdateAll(&dc_group);
    }
}
