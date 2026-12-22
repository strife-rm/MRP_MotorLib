/**
 * @file    uart_protocol.h
 * @brief   バイナリ UART 通信プロトコル（フレーミング・CRC-8 検証・型変換）
 * @date    2026/12/16
 * @author  strife-rm
 *
 * @details
 * パケット構造（リトルエンディアン）:
 *   +------+------+-----+-----+---------------+------+
 *   | SOF1 | SOF2 | CMD | LEN | PAYLOAD (0~N) | CRC8 |
 *   +------+------+-----+-----+---------------+------+
 *   | 0xAA | 0x55 | 1B  | 1B  |   LEN bytes   |  1B  |
 *   +------+------+-----+-----+---------------+------+
 *
 * - CRC-8 計算対象: CMD, LEN, PAYLOAD（SOF1, SOF2 は含まない）
 * - CRC-8 仕様:     生成多項式 0x07, 初期値 0x00, 反転なし (CRC-8/SMBUS)
 */

#ifndef INC_UART_PROTOCOL_H_
#define INC_UART_PROTOCOL_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* ============================================================================
 * フレーム定数
 * ============================================================================ */
#define UART_PROTO_SOF1         0xAAU /**< フレーム開始バイト 1 */
#define UART_PROTO_SOF2         0x55U /**< フレーム開始バイト 2 */
#define UART_PROTO_MAX_PAYLOAD  64U   /**< 最大ペイロード長 [byte]（4軸混在=21B, 8軸一括状態=65Bに注意） */
#define UART_PROTO_HEADER_SIZE  4U    /**< ヘッダサイズ（SOF1 + SOF2 + CMD + LEN） */
#define UART_PROTO_OVERHEAD     5U    /**< ペイロード以外の固定長（ヘッダ 4B + CRC 1B） */

/* ============================================================================
 * コールバック型定義
 * ============================================================================ */

/**
 * @brief  下位層の UART 送信コールバック型（HAL_UART_Transmit 等のラッパ）
 * @param  user_ctx  UartProto_Init() で登録したコンテキスト（例: &hlpuart1）
 * @param  data      送信するバイト列の先頭ポインタ
 * @param  len       送信バイト数
 */
typedef void (*UartProtoTxFunc_t)(void *user_ctx, const uint8_t *data, size_t len);

/**
 * @brief  正常パケット受信完了コールバック型（CRC 一致時のみ呼び出される）
 * @param  user_ctx  UartProto_Init() で登録したコンテキスト
 * @param  cmd       受信したコマンド ID
 * @param  payload   受信したペイロード配列の先頭ポインタ
 * @param  len       ペイロード長 [byte]
 */
typedef void (*UartProtoRxCallback_t)(void *user_ctx, uint8_t cmd, const uint8_t *payload, uint8_t len);

/* ============================================================================
 * 受信ステートマシン・ハンドラ構造体
 * ============================================================================ */

/**
 * @brief  受信パーサの内部状態
 */
typedef enum {
	PROTO_STATE_SOF1 = 0, /**< SOF1 (0xAA) 待ち */
	PROTO_STATE_SOF2,     /**< SOF2 (0x55) 待ち */
	PROTO_STATE_CMD,      /**< コマンド ID 受信待ち */
	PROTO_STATE_LEN,      /**< ペイロード長受信待ち */
	PROTO_STATE_PAYLOAD,  /**< ペイロード本体受信中 */
	PROTO_STATE_CRC       /**< 末尾 CRC-8 受信待ち */
} UartProtoState;

/**
 * @brief  UART プロトコルハンドラ構造体
 */
typedef struct {
	/* --- 受信パーサ内部状態 --- */
	UartProtoState state;                           /**< 現在のステート */
	uint8_t        cmd;                             /**< 受信中のコマンド ID */
	uint8_t        len;                             /**< 受信中のペイロード長 */
	uint8_t        index;                           /**< ペイロード書き込み位置 */
	uint8_t        crc;                             /**< 計算中の CRC-8 値 */
	uint8_t        payload[UART_PROTO_MAX_PAYLOAD]; /**< ペイロード受信バッファ */

	/* --- コールバック・コンテキスト --- */
	UartProtoTxFunc_t     tx_func;  /**< UART 送信関数 */
	UartProtoRxCallback_t rx_cb;    /**< パケット受信完了コールバック */
	void                 *user_ctx; /**< コールバックへ渡すユーザーコンテキスト */

	/* --- 通信診断カウンタ（CubeMonitor 等での監視用） --- */
	uint32_t rx_ok_count;      /**< 正常受信（CRC 一致）パケット数 */
	uint32_t rx_crc_err_count; /**< CRC 不一致で破棄したパケット数 */
	uint32_t rx_len_err_count; /**< ペイロード長超過で破棄したパケット数 */
} UartProtocol;

/* ============================================================================
 * 初期化・送受信 API
 * ============================================================================ */

/**
 * @brief  プロトコルハンドラを初期化する
 * @param  proto     ハンドラ構造体へのポインタ
 * @param  tx_func   下位層の UART 送信関数（送信不要なら NULL 可）
 * @param  rx_cb     正常パケット受信時のコールバック関数
 * @param  user_ctx  tx_func / rx_cb へ渡されるユーザーコンテキスト（例: &hlpuart1）
 */
void UartProto_Init(UartProtocol *proto,
					UartProtoTxFunc_t tx_func,
					UartProtoRxCallback_t rx_cb,
					void *user_ctx);

/**
 * @brief  受信パーサの内部状態だけをリセットする（診断カウンタ・コールバック設定は保持）
 * @param  proto  ハンドラ構造体へのポインタ
 */
void UartProto_Reset(UartProtocol *proto);

/**
 * @brief  受信した 1 バイトをステートマシンへ投入し、フレームを解析する
 * @param  proto  ハンドラ構造体へのポインタ
 * @param  byte   受信した 1 バイト
 */
void UartProto_FeedByte(UartProtocol *proto, uint8_t byte);

/**
 * @brief  受信バッファ（複数バイト）をまとめてパーサへ投入する
 * @param  proto  ハンドラ構造体へのポインタ
 * @param  buf    受信データ配列の先頭ポインタ
 * @param  len    投入バイト数
 */
void UartProto_FeedBuffer(UartProtocol *proto, const uint8_t *buf, size_t len);

/**
 * @brief  コマンドとペイロードをフレーム化して送信する
 * @param  proto    ハンドラ構造体へのポインタ
 * @param  cmd      コマンド ID
 * @param  payload  ペイロードデータ（len == 0 の場合は NULL 可）
 * @param  len      ペイロード長（UART_PROTO_MAX_PAYLOAD 以下）
 * @retval true     送信処理を呼び出した
 * @retval false    引数不正またはペイロード長超過
 */
bool UartProto_Send(UartProtocol *proto, uint8_t cmd,
					const uint8_t *payload, uint8_t len);

/**
 * @brief  バイト列全体の CRC-8（生成多項式 0x07, 初期値 0x00）を計算する
 * @param  data  計算対象バッファの先頭ポインタ
 * @param  len   計算対象バイト数
 * @return 計算結果の CRC-8 値（data == NULL の場合は 0x00）
 */
uint8_t UartProto_CalcCRC8(const uint8_t *data, size_t len);

/* ============================================================================
 * バイナリ変換ヘルパ（リトルエンディアン・アライメント安全）
 * ============================================================================ */

/** @brief バッファ先頭 4 バイトから float を読み出す */
float   UartProto_ReadFloat(const uint8_t *buf);

/** @brief バッファ先頭 2 バイトから int16_t を読み出す */
int16_t UartProto_ReadInt16(const uint8_t *buf);

/** @brief バッファ先頭 4 バイトから int32_t を読み出す */
int32_t UartProto_ReadInt32(const uint8_t *buf);

/** @brief バッファ先頭 4 バイトへ float を書き込む */
void    UartProto_WriteFloat(uint8_t *buf, float val);

/** @brief バッファ先頭 2 バイトへ int16_t を書き込む */
void    UartProto_WriteInt16(uint8_t *buf, int16_t val);

/** @brief バッファ先頭 4 バイトへ int32_t を書き込む */
void    UartProto_WriteInt32(uint8_t *buf, int32_t val);

#ifdef __cplusplus
}
#endif

#endif /* INC_UART_PROTOCOL_H_ */
