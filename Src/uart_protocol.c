/**
 * @file    uart_protocol.c
 * @brief   バイナリ UART 通信プロトコルの実装
 * @date    2026/12/16
 * @author  strife-rm
 */

#include "uart_protocol.h"
#include <string.h>

/**
 * @brief  1 バイト分の CRC-8（多項式 0x07）を更新する内部関数
 */
static uint8_t UpdateCRC8(uint8_t crc, uint8_t data) {
	crc ^= data;
	for (uint8_t i = 0; i < 8; i++) {
		if (crc & 0x80U) {
			crc = (uint8_t)((crc << 1) ^ 0x07U);
		} else {
			crc <<= 1;
		}
	}
	return crc;
}

uint8_t UartProto_CalcCRC8(const uint8_t *data, size_t len) {
	uint8_t crc = 0x00U;
	if (data == NULL) return crc;

	for (size_t i = 0; i < len; i++) {
		crc = UpdateCRC8(crc, data[i]);
	}
	return crc;
}

void UartProto_Init(UartProtocol *proto,
					UartProtoTxFunc_t tx_func,
					UartProtoRxCallback_t rx_cb,
					void *user_ctx) {
	if (proto == NULL) return;

	memset(proto, 0, sizeof(UartProtocol));
	proto->tx_func  = tx_func;
	proto->rx_cb    = rx_cb;
	proto->user_ctx = user_ctx;
	proto->state    = PROTO_STATE_SOF1;
}

void UartProto_Reset(UartProtocol *proto) {
	if (proto == NULL) return;

	proto->state = PROTO_STATE_SOF1;
	proto->index = 0;
	proto->crc   = 0;
}

void UartProto_FeedByte(UartProtocol *proto, uint8_t byte) {
	if (proto == NULL) return;

	switch (proto->state) {
		case PROTO_STATE_SOF1:
			if (byte == UART_PROTO_SOF1) {
				proto->state = PROTO_STATE_SOF2;
			}
			break;

		case PROTO_STATE_SOF2:
			if (byte == UART_PROTO_SOF2) {
				proto->state = PROTO_STATE_CMD;
			} else if (byte != UART_PROTO_SOF1) {
				// 0xAA が連続した場合は「次の 0x55 待ち (SOF2)」を維持し、それ以外は先頭へ戻す
				proto->state = PROTO_STATE_SOF1;
			}
			break;

		case PROTO_STATE_CMD:
			proto->cmd   = byte;
			proto->crc   = UpdateCRC8(0x00U, byte); // CMD から CRC 計算を開始
			proto->state = PROTO_STATE_LEN;
			break;

		case PROTO_STATE_LEN:
			if (byte > UART_PROTO_MAX_PAYLOAD) {
				proto->rx_len_err_count++;
				proto->state = PROTO_STATE_SOF1;
				break;
			}
			proto->len   = byte;
			proto->crc   = UpdateCRC8(proto->crc, byte);
			proto->index = 0;
			// ペイロード長 0 のコマンドは PAYLOAD 状態を飛ばして CRC 判定へ
			proto->state = (byte == 0U) ? PROTO_STATE_CRC : PROTO_STATE_PAYLOAD;
			break;

		case PROTO_STATE_PAYLOAD:
			proto->payload[proto->index++] = byte;
			proto->crc = UpdateCRC8(proto->crc, byte);
			if (proto->index >= proto->len) {
				proto->state = PROTO_STATE_CRC;
			}
			break;

		case PROTO_STATE_CRC:
			if (byte == proto->crc) {
				proto->rx_ok_count++;
				if (proto->rx_cb != NULL) {
					proto->rx_cb(proto->user_ctx, proto->cmd, proto->payload, proto->len);
				}
			} else {
				proto->rx_crc_err_count++;
			}
			proto->state = PROTO_STATE_SOF1;
			break;

		default:
			proto->state = PROTO_STATE_SOF1;
			break;
	}
}

void UartProto_FeedBuffer(UartProtocol *proto, const uint8_t *buf, size_t len) {
	if (proto == NULL || buf == NULL) return;

	for (size_t i = 0; i < len; i++) {
		UartProto_FeedByte(proto, buf[i]);
	}
}

bool UartProto_Send(UartProtocol *proto, uint8_t cmd,
					const uint8_t *payload, uint8_t len) {
	if (proto == NULL || proto->tx_func == NULL) return false;
	if (len > UART_PROTO_MAX_PAYLOAD) return false;
	if (len > 0U && payload == NULL) return false;

	uint8_t frame[UART_PROTO_MAX_PAYLOAD + UART_PROTO_OVERHEAD];
	frame[0] = UART_PROTO_SOF1;
	frame[1] = UART_PROTO_SOF2;
	frame[2] = cmd;
	frame[3] = len;

	if (len > 0U) {
		memcpy(&frame[4], payload, len);
	}

	// CMD + LEN + PAYLOAD に対して CRC-8 を計算し末尾へ付与
	frame[4 + len] = UartProto_CalcCRC8(&frame[2], (size_t)len + 2U);

	proto->tx_func(proto->user_ctx, frame, (size_t)len + UART_PROTO_OVERHEAD);
	return true;
}

/* ============================================================================
 * バイナリ変換ヘルパ（リトルエンディアン）
 * ポインタキャストによるメモリアライメント違反を避けるため memcpy を使用
 * ============================================================================ */

float UartProto_ReadFloat(const uint8_t *buf) {
	float val = 0.0f;
	memcpy(&val, buf, sizeof(float));
	return val;
}

int16_t UartProto_ReadInt16(const uint8_t *buf) {
	int16_t val = 0;
	memcpy(&val, buf, sizeof(int16_t));
	return val;
}

int32_t UartProto_ReadInt32(const uint8_t *buf) {
	int32_t val = 0;
	memcpy(&val, buf, sizeof(int32_t));
	return val;
}

void UartProto_WriteFloat(uint8_t *buf, float val) {
	memcpy(buf, &val, sizeof(float));
}

void UartProto_WriteInt16(uint8_t *buf, int16_t val) {
	memcpy(buf, &val, sizeof(int16_t));
}

void UartProto_WriteInt32(uint8_t *buf, int32_t val) {
	memcpy(buf, &val, sizeof(int32_t));
}
