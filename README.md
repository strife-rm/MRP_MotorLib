# STM32 モータ制御・UART通信ライブラリ (MRP_MotorLib)

STM32（G4 / F3 等）向けに作成した、汎用モータ制御（DCモータ / RoboMaster モータ）およびバイナリ UART 通信プロトコルの C ライブラリ群です。  
ハードウェア依存部分をアダプタ層に分離しているため、制御ロジックを変更せずに異なるマイコンやドライバへ移植できます。

---

## 1. ファイル構成と役割

```text
MRP_MotorLib/
├── Inc/          # ヘッダファイル (.h)
├── Src/          # ソースファイル (.c)
├── examples/     # main.c 組み込み用サンプルコード
├──LICENSE        #ライセンス(MIT License)
└── README.md     # 本ドキュメント
```

| ファイル | 役割 |
| :--- | :--- |
| `pid_controller.h/.c` | 汎用 PID 制御器（微分先行型・動的クランプによるアンチワインドアップ・360°最短経路対応） |
| `cascade_pid.h/.c` | 位置（外側）→ 速度（内側）のカスケード PID 制御器 |
| `motor_controller.h/.c` | ハードウェア非依存のモータ制御器（位置/速度制御、加減速ランプ、可動域制限、タイムアウト/ストール検知） |
| `motor_group.h/.c` | DC モータ用ブリッジ（STM32 タイマのエンコーダ/PWM・DIR ピン制御、正逆切替デッドタイム挿入） |
| `robomas_group.h/.c` | RoboMaster モータ（M2006 / M3508）複数台管理・CAN 送受信ブリッジ（最大 8 台） |
| `stm32_can_adapter.h/.c` | STM32 HAL の FDCAN / bxCAN 共通アダプタ（コンパイル時自動切替） |
| `uart_protocol.h/.c` | バイナリ UART 通信プロトコル（SOF 同期・CRC-8 検証・リトルエンディアン型変換） |

### アーキテクチャ（依存関係）

- **制御コア層**：`pid_controller` → `cascade_pid` → `motor_controller`
- **ハードウェア層**：
  - DC モータ使用時：`motor_group` → `motor_controller`
  - ロボマス使用時：`stm32_can_adapter` → `robomas_group` → `motor_controller`
- **上位通信層**：`uart_protocol`（`main.c` のコールバックで各モータへ指令を分配）

---

## 2. STM32CubeIDE への導入手順

ファイルを `Core/Inc` や `Core/Src` に毎回コピーせず、フォルダごとプロジェクトへ組み込みます。

1. **フォルダを配置する**
   - 配布された `MRP_MotorLib` フォルダをプロジェクト直下（`.ioc` ファイルがある場所）へコピーするか、STM32CubeIDE の **New → Folder → Advanced >> → Link to alternate location** でリンクします。
2. **インクルードパス（ヘッダ）を登録する**
   - プロジェクト名を右クリック → **Properties**
   - **C/C++ General → Paths and Symbols → Includes タブ** を開き、左の Languages で **GNU C** を選択
   - **Add... → Workspace...** から `MRP_MotorLib/Inc`（小文字の場合は `inc`）を追加
   - ※ 親の `MRP_MotorLib` ではなく、必ず中の **`Inc` フォルダまで** 指定してください。
3. **ソースフォルダ（.c）を登録する**
   - 同じ画面の **Source Location タブ** を開く
   - **Add Folder...** から `MRP_MotorLib/Src`（小文字の場合は `src`）を追加
4. **適用してビルド**
   - **Apply and Close** を押し、**Clean Project → Build Project** で `0 errors` になれば導入完了です。

---

## 3. クイックスタート

### 3-1. RoboMaster 構成（`robomas_group` 使用）

#### 必要な CubeMX 設定（STM32G474RE の例）

- **FDCAN1**：1 Mbps（Classic CAN, Normal Mode）、`FDCAN1_IT0` 割り込み有効
- **TIM6**：1 ms 周期タイマ（170 MHz なら `PSC = 169`, `ARR = 999`）、`TIM6 global interrupt` 有効
- **LPUART1**（UART 連携時のみ）：115200 bps, 8N1、グローバル割り込み有効

#### 初期化の基本フロー（詳細は `examples/robomas_1axis_example.c` を参照）

```c
// 初期化（USER CODE BEGIN 2）
RobomasGroup_Init(&rm_group, STM32_CAN_Transmit, &hfdcan1, rm_motors, rm_hws, RM_NUM);
RobomasGroup_AttachMotor(&rm_group, 0, 1, ROBOMAS_M2006, 1.0f, 0.001f);

Motor_SetPIDGains(&rm_motors[0],
                  8.0f, 0.0f, 0.0f, 720.0f,     // 角度PID (Kp, Ki, Kd, max_vel[deg/s])
                  15.0f, 80.0f, 0.0f, 8000.0f); // 速度PID (Kp, Ki, Kd, max_out)
Motor_SetMode(&rm_motors[0], MOTOR_MODE_POSITION);
Motor_SetCommandTimeout(&rm_motors[0], 0.5f);
Motor_SetEnable(&rm_motors[0], false); // 安全のため Disable で起動

STM32_CAN_StartRobomas(&hfdcan1);
HAL_TIM_Base_Start_IT(&htim6);
```

- **CAN 受信割り込み（`HAL_FDCAN_RxFifo0Callback`）**：`STM32_CAN_ReadRxFifo0()` で読み出し、`RobomasGroup_ProcessRx()` へ渡す
- **1 ms タイマ割り込み（`HAL_TIM_PeriodElapsedCallback`）**：`RobomasGroup_UpdateAndTransmit()` を呼ぶ

---

### 3-2. DC モータ構成（`motor_group` 使用）

#### 必要な CubeMX 設定（STM32G474RE の例）

- **PWM 用タイマ（例: TIM1）**：PWM Generation（例: 20 kHz、`PSC = 0`, `ARR = 8499`）
- **エンコーダ用タイマ（例: TIM3）**：Combined Channels → `Encoder Mode`（TI1 and TI2、`ARR = 65535`）
- **制御周期タイマ（例: TIM6）**：1 ms 周期タイマ、`TIM6 global interrupt` 有効
- **DIR ピン（DIR+PWM 方式のみ）**：任意の GPIO を `GPIO_Output` に設定

#### 初期化と割り込みの基本フロー（`main.c`）

```c
// USER CODE BEGIN PV
#define DC_NUM  1
#define DC_DT   0.001f

MotorHW         dc_hws[DC_NUM];
MotorController dc_motors[DC_NUM];
MotorGroup      dc_group;
```

```c
// USER CODE BEGIN 2
// 1. ドライバ方式に応じてハードウェア設定を登録（どちらか一方を選択）
// (A) DIR + PWM 1ch 方式（MD20A 等）
MotorHW_ConfigDirPWM(&dc_hws[0], &htim3, &htim1, TIM_CHANNEL_1,
                     MOTOR_DIR_GPIO_Port, MOTOR_DIR_Pin, 8499.0f);

// (B) 2ch PWM 方式（TB67H450 等。ch_a=逆転側, ch_b=正転側）
// MotorHW_ConfigPwmPwm(&dc_hws[0], &htim3, &htim1, TIM_CHANNEL_1, TIM_CHANNEL_2, 8499.0f);

// 2. グループ初期化とモータ登録（内部でエンコーダ・PWMタイマを自動開始）
MotorGroup_Init(&dc_group, dc_motors, dc_hws, DC_NUM);
MotorGroup_AttachMotor(&dc_group, 0, 500.0f, 1.0f, DC_DT); // cpr=500, 減速比=1.0, dt=1ms

// 3. PIDゲイン・モード設定（max_out は pwm_max_arr 以下に設定）
Motor_SetPIDGains(&dc_motors[0],
                  5.0f, 0.0f, 0.0f, 360.0f,     // 角度PID
                  10.0f, 50.0f, 0.0f, 8499.0f); // 速度PID
Motor_SetMode(&dc_motors[0], MOTOR_MODE_POSITION);
Motor_SetEnable(&dc_motors[0], false); // 安全のため Disable で起動

HAL_TIM_Base_Start_IT(&htim6);
```

```c
// USER CODE BEGIN 4
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM6) {
        MotorGroup_UpdateAll(&dc_group);
    }
}
```

※ `MotorHW_SetOutput()` は `|duty| <= 10.0f` を不感帯として停止扱いとし、正転⇔逆転の直接切替時には H ブリッジ保護のため 1 周期分のゼロ出力（デッドタイム）を自動挿入します。

---

### 3-3. UART 通信の組み込み（`uart_protocol` 使用）

PC（Python 等）や上位マイコンからバイナリフレームでモータ指令を送受信する場合の組み込み例です。  
ここでは 5 コマンド（`CMD_ESTOP` / `CMD_SET_ENABLE` / `CMD_SET_VELOCITY` / `CMD_SET_ANGLE` / `CMD_REQ_STATUS`）を実装しています。

受信割り込みでは 1 バイトをリングバッファへ積むだけにし、フレーム解析・CRC-8 検証・コールバック実行・ステータス返送をメインループ（`while(1)`）側で行う構成です。これにより、通信処理で制御周期タイマ（TIM6）や次の受信割り込みを妨げにくくしています。

#### 必要な CubeMX 設定（STM32G474RE の `LPUART1` の例）

- **Asynchronous**：`115200 bps`、8N1（PC 側と一致させる）
- **NVIC Settings**：`LPUART1 global interrupt` を有効化

> ※ **マイコン・ペリフェラルの読み替え**  
> NUCLEO-G474RE では `LPUART1`（PA2 / PA3）がオンボード ST-LINK の仮想 COM ポートに接続されているため、USB ケーブルのみで PC と通信できます。F303K8 の `USART2` 等を使う場合は、コード内の `&hlpuart1` と `LPUART1` を使用するハンドル・インスタンス（例：`&huart2`、`USART2`）へ置き換えてください。  
> ※ `LPUART1` のクロックが 170 MHz の場合、`38400 bps` 等の低いボーレートでは CubeMX でクロックソース（HSI 等）またはプリスケーラの調整が必要になることがあります。

#### 初期化・受信割り込み・メインループ（`main.c`）

```c
/* USER CODE BEGIN Includes */
#include "uart_protocol.h"
/* USER CODE END Includes */
```

```c
/* USER CODE BEGIN PD */
/* ※ uart_protocol.h に同名のマクロがすでに定義されている場合は重複を避けて削除してください */
#define CMD_ESTOP          0x01U // 全軸 非常停止
#define CMD_SET_ENABLE     0x02U // 1軸 動作許可
#define CMD_SET_VELOCITY   0x10U // 1軸 目標速度
#define CMD_SET_ANGLE      0x11U // 1軸 目標角度
#define CMD_REQ_STATUS     0x80U // 1軸 ステータス返送

#define UART_RX_RING_SIZE  256U  // ビットマスクで折り返すため、必ず 2 のべき乗にする
/* USER CODE END PD */
```

```c
/* USER CODE BEGIN PV */
UartProtocol      uart_proto;
uint8_t           uart_rx_byte;             // HAL_UART_Receive_IT 用の 1 バイト受信先
volatile uint8_t  rx_ring[UART_RX_RING_SIZE];
volatile uint16_t rx_head = 0;              // 割り込み側のみ更新（書き込み位置）
volatile uint16_t rx_tail = 0;              // メインループ側のみ更新（読み出し位置）
/* USER CODE END PV */
```

```c
/* USER CODE BEGIN 0 */
/* UART 送信アダプタ（UartProto_Send 内部から呼ばれる） */
static void STM32_UartTxAdapter(void *ctx, const uint8_t *data, size_t len)
{
  UART_HandleTypeDef *huart = (UART_HandleTypeDef *)ctx;
  HAL_UART_Transmit(huart, (uint8_t *)data, (uint16_t)len, 10);
}

/* 正常パケット受信時（SOF 同期 + CRC-8 検証通過後）に呼ばれるコールバック */
static void OnProtoPacket(void *ctx, uint8_t cmd, const uint8_t *payload, uint8_t len)
{
  (void)ctx;

  switch (cmd)
  {
    case CMD_ESTOP:
      /* 全軸を非常停止（DC モータ構成時は for ループで Motor_SetEnable(..., false) 等を呼ぶ） */
      RobomasGroup_EmergencyStop(&rm_group);
      break;

    case CMD_SET_ENABLE:
      if (len == 2U && payload[0] < RM_NUM)
      {
        Motor_SetEnable(&rm_motors[payload[0]], payload[1] != 0U);
      }
      break;

    case CMD_SET_VELOCITY:
      if (len == 5U && payload[0] < RM_NUM)
      {
        uint8_t id  = payload[0];
        float   vel = UartProto_ReadFloat(&payload[1]);
        Motor_SetMode(&rm_motors[id], MOTOR_MODE_VELOCITY);
        Motor_SetTargetVelocity(&rm_motors[id], vel);
      }
      break;

    case CMD_SET_ANGLE:
      if (len == 5U && payload[0] < RM_NUM)
      {
        uint8_t id  = payload[0];
        float   deg = UartProto_ReadFloat(&payload[1]);
        Motor_SetMode(&rm_motors[id], MOTOR_MODE_POSITION);
        Motor_SetTargetAngle(&rm_motors[id], deg);
      }
      break;

    case CMD_REQ_STATUS:
      if (len == 1U && payload[0] < RM_NUM)
      {
        uint8_t id = payload[0];
        uint8_t res[9];
        res[0] = id;
        UartProto_WriteFloat(&res[1], rm_motors[id].current_angle);
        UartProto_WriteFloat(&res[5], rm_motors[id].current_velocity);
        UartProto_Send(&uart_proto, CMD_REQ_STATUS, res, sizeof(res));
      }
      break;

    default:
      break;
  }
}
/* USER CODE END 0 */
```

```c
  /* USER CODE BEGIN 2 */
  /* モータ初期化・CAN/TIM6 開始のあとに追記 */
  UartProto_Init(&uart_proto, STM32_UartTxAdapter, OnProtoPacket, &hlpuart1);
  HAL_UART_Receive_IT(&hlpuart1, &uart_rx_byte, 1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* リングバッファに溜まった受信データをメインループ側で順次パース */
    while (rx_tail != rx_head)
    {
      uint8_t b = rx_ring[rx_tail];
      rx_tail = (uint16_t)((rx_tail + 1U) & (UART_RX_RING_SIZE - 1U));
      UartProto_FeedByte(&uart_proto, b);
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
```

```c
/* USER CODE BEGIN 4 */
/* UART 受信割り込み：1 バイト受け取ったらリングバッファへ積むだけ */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == LPUART1)
  {
    uint16_t next_head = (uint16_t)((rx_head + 1U) & (UART_RX_RING_SIZE - 1U));
    if (next_head != rx_tail) // バッファ満杯時は上書きせず破棄
    {
      rx_ring[rx_head] = uart_rx_byte;
      rx_head = next_head;
    }
    HAL_UART_Receive_IT(huart, &uart_rx_byte, 1);
  }
}

/* ノイズ等でオーバーラン（ORE）やフレーミングエラー（FE）等が起きた際の自動復帰 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == LPUART1)
  {
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
    HAL_UART_Receive_IT(huart, &uart_rx_byte, 1);
  }
}
/* USER CODE END 4 */
```

#### 補足・運用上の注意点

- **DC モータ構成（`motor_group`）で使う場合**：`rm_motors` / `RM_NUM` を `dc_motors` / `DC_NUM` に読み替えてください。`CMD_ESTOP` では `RobomasGroup_EmergencyStop()` の代わりに、全軸へ `Motor_SetEnable(&dc_motors[i], false)` 等を実行してください。
- **その他コマンドの追加**：第 4 章のコマンド一覧にある残り（`0x03`, `0x12`〜`0x14`, `0x81`）も同じ要領で `switch (cmd)` に `case` を追加して実装します。
- **バッファサイズとリングバッファ**：`UART_RX_RING_SIZE` を変更する場合は必ず 2 のべき乗（`128`, `256`, `512` 等）にしてください。DMA（Circular）等で複数バイトまとめて受け取る場合は、`UartProto_FeedByte()` の代わりに `UartProto_FeedBuffer(&uart_proto, buf, len)` を使えます。
- **受信エラー復帰時の同期**：`HAL_UART_ErrorCallback()` から `UartProto_Reset()` を直接呼ぶとメインループ側の解析と競合するため、呼ばずに CRC エラー判定と次の `0xAA 0x55` 検出での自動再同期に任せています。
- **通信タイムアウトとの併用**：`Motor_SetCommandTimeout()` を有効にしている場合、`CMD_SET_VELOCITY` / `CMD_SET_ANGLE` を受信するとタイムアウトカウンタがリセットされますが、`CMD_REQ_STATUS` の読み出しだけではリセットされません。
- **動かないときの切り分け**：デバッガや CubeMonitor で `uart_proto.rx_ok_count`（正常受信数）、`uart_proto.rx_crc_err_count`（CRC 不一致数）、`uart_proto.rx_len_err_count`（ペイロード長超過数）を確認すると、配線・ボーレート不一致か、送信フレーム形式のミスかを切り分けられます。

---

## 4. UART 通信プロトコル仕様

### フレーム構造（リトルエンディアン）

```text
+------+------+-----+-----+---------------+------+
| SOF1 | SOF2 | CMD | LEN | PAYLOAD (0~N) | CRC8 |
+------+------+-----+-----+---------------+------+
| 0xAA | 0x55 | 1B  | 1B  |   LEN bytes   |  1B  |
```

- **CRC-8**：`CMD`, `LEN`, `PAYLOAD` を対象に計算（生成多項式 `0x07`, 初期値 `0x00`, 反転なし）
- **最大ペイロード長**：デフォルト `64 byte`（`uart_protocol.h` の `UART_PROTO_MAX_PAYLOAD` で変更可能）

### コマンド一覧

| CMD | 定数名 | ペイロード（PC → STM32） | 応答（STM32 → PC） |
| :--- | :--- | :--- | :--- |
| `0x01` | `CMD_ESTOP` | なし (0B) | なし |
| `0x02` | `CMD_SET_ENABLE` | `id`(1B), `en`(1B) | なし |
| `0x03` | `CMD_SET_ALL_ENABLE` | `en`(1B) | なし |
| `0x10` | `CMD_SET_VELOCITY` | `id`(1B), `vel`(4B float) | なし |
| `0x11` | `CMD_SET_ANGLE` | `id`(1B), `deg`(4B float) | なし |
| `0x12` | `CMD_SET_ALL_VELOCITY` | `count`(1B), `vel[count]`(4B×N) | なし |
| `0x13` | `CMD_SET_ALL_ANGLE` | `count`(1B), `deg[count]`(4B×N) | なし |
| `0x14` | `CMD_SET_ALL_MIXED` | `count`(1B), `[mode(1B), val(4B)]`×N | なし |
| `0x80` | `CMD_REQ_STATUS` | `id`(1B) | `id`(1B), `ang`(4B), `vel`(4B) |
| `0x81` | `CMD_REQ_ALL_STATUS` | なし (0B) | `count`(1B), `[ang(4B), vel(4B)]`×N |

#### `CMD_SET_ALL_MIXED` の `mode` 定義

- `0` (`MIXED_MODE_KEEP`)：変更しない
- `1` (`MIXED_MODE_VELOCITY`)：速度制御（`deg/s`）
- `2` (`MIXED_MODE_POSITION`)：位置制御（`deg`）
- `3` (`MIXED_MODE_DISABLE`)：その軸のみ脱力

---

## 5. 安全機能

- **通信タイムアウト（ウォッチドッグ）**：`Motor_SetCommandTimeout()` 設定時、一定時間指令が途絶えると出力を 0 に落とします。
- **ストール（拘束）検知**：`Motor_SetStallDetection()` 設定時、高出力のまま回転しない状態が続くとラッチ停止します（`Motor_ClearError()` または Disable で解除）。
- **バンプレス復帰**：Disable → Enable 復帰時やモード切替時に、現在角度・現在速度を基準に PID をリセットして急発進を防ぎます。

---

## 6. ライセンス

本ライブラリは **MIT License** のもとで公開されています。詳細は [LICENSE](./LICENSE) を参照してください。
