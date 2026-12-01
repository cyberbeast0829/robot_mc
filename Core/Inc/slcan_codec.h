/*
 * slcan_codec.h
 *
 * SLCAN（LAWICEL / CANable 2.0）ASCII 编解码的纯逻辑部分：不包含 USB、FDCAN
 * 或任何固件头文件，所以 tools/test_slcan_codec.c 可以直接在主机上跑。
 *
 * 协议实现只依据公开的 LAWICEL 命令集，没有复用 canable2-fw 的 GPL 源码。
 */

#ifndef SLCAN_CODEC_H
#define SLCAN_CODEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SLCAN_MAX_DATA       64
/* 1 字节命令 + 8 位扩展 ID + 1 位 DLC + 128 个数据字符 + '\r' + NUL */
#define SLCAN_LINE_MAX       (1 + 8 + 1 + (SLCAN_MAX_DATA * 2) + 2)

#define SLCAN_ID_STD         0
#define SLCAN_ID_EXT         1

typedef struct {
	uint32_t id;
	uint8_t  id_type;	/* SLCAN_ID_STD / SLCAN_ID_EXT */
	uint8_t  is_remote;
	uint8_t  is_fd;
	uint8_t  is_brs;
	uint8_t  len;		/* 数据字节数，不是 DLC 码 */
	uint8_t  data[SLCAN_MAX_DATA];
} slcan_frame_t;

typedef enum {
	SLCAN_CMD_NONE = 0,
	SLCAN_CMD_TX,		/* t/T/r/R/d/D/b/B：frame 已填好 */
	SLCAN_CMD_OPEN,		/* O */
	SLCAN_CMD_CLOSE,	/* C */
	SLCAN_CMD_LISTEN,	/* L */
	SLCAN_CMD_SET_NOMINAL,	/* S<code>，arg = 0..9 */
	SLCAN_CMD_SET_DATA,	/* Y<code>，arg = 0/2/5 */
	SLCAN_CMD_MODE,		/* M<0/1> */
	SLCAN_CMD_AUTO_RETX,	/* A<0/1> */
	SLCAN_CMD_VERSION,	/* V */
	SLCAN_CMD_ERROR,	/* E */
	SLCAN_CMD_BAD
} slcan_cmd_t;

/* 把一帧编码成 ASCII 行（含结尾 '\r'）。返回写出的字节数（不含 NUL），
 * 缓冲区不够或帧非法时返回 0。 */
size_t slcan_encode(const slcan_frame_t *f, char *out, size_t cap);

/* 解析一行（不含 CR/LF 也可以，含结尾 CR/LF 会自动去掉）。
 * 返回命令类型；SLCAN_CMD_TX 时 f 已填好，SLCAN_CMD_SET_* / MODE / AUTO_RETX
 * 时 arg 是命令后的十六进制数字。 */
slcan_cmd_t slcan_decode(const char *line, size_t len, slcan_frame_t *f, uint8_t *arg);

/* 长度 ↔ DLC 码。不可编码时返回 -1。 */
int slcan_len_to_dlc(uint8_t len);
int slcan_dlc_to_len(uint8_t dlc);

/* 把任意 0..64 长度向上取到合法的 CAN FD 长度（0..8,12,16,20,24,32,48,64）。
 * >64 返回 -1。SLCAN 回显控制器 FD 帧时用：CYBERBEAST 心跳逻辑长度是 19，
 * 总线上按 DLC 11（20 字节）传输，回显也必须发 20 字节（尾部补 0）。 */
int slcan_pad_len(uint8_t len);

#ifdef __cplusplus
}
#endif

#endif /* SLCAN_CODEC_H */
