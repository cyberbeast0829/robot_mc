/*
 * slcan_codec.c
 *
 * SLCAN ASCII 编解码（LAWICEL / CANable 2.0 命令集）。
 * 纯逻辑，无固件依赖；协议实现只依据公开命令集，未复用 canable2-fw 的 GPL 代码。
 */

#include "slcan_codec.h"

#include <string.h>

static const char slcan_hex[] = "0123456789ABCDEF";

static const uint8_t slcan_dlc_len[16] = {
	0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64
};

int slcan_dlc_to_len(uint8_t dlc)
{
	if (dlc > 15u) {
		return -1;
	}
	return (int)slcan_dlc_len[dlc];
}

int slcan_len_to_dlc(uint8_t len)
{
	if (len <= 8u) {
		return (int)len;
	}
	switch (len) {
	case 12: return 9;
	case 16: return 10;
	case 20: return 11;
	case 24: return 12;
	case 32: return 13;
	case 48: return 14;
	case 64: return 15;
	default: return -1;
	}
}

int slcan_pad_len(uint8_t len)
{
	int dlc = slcan_len_to_dlc(len);
	if (dlc >= 0) {
		return (int)slcan_dlc_len[dlc];
	}
	for (uint8_t d = 0; d < 16u; d++) {
		if (slcan_dlc_len[d] >= len) {
			return (int)slcan_dlc_len[d];
		}
	}
	return -1;
}

static bool slcan_nibble(char c, uint8_t *out)
{
	if ((c >= '0') && (c <= '9')) {
		*out = (uint8_t)(c - '0');
		return true;
	}
	if ((c >= 'A') && (c <= 'F')) {
		*out = (uint8_t)(c - 'A' + 10);
		return true;
	}
	if ((c >= 'a') && (c <= 'f')) {
		*out = (uint8_t)(c - 'a' + 10);
		return true;
	}
	return false;
}

static size_t slcan_put_hex(char *out, size_t pos, uint32_t value, unsigned digits)
{
	for (unsigned i = digits; i > 0u; i--) {
		out[pos + i - 1u] = slcan_hex[value & 0xFu];
		value >>= 4;
	}
	return pos + digits;
}

size_t slcan_encode(const slcan_frame_t *f, char *out, size_t cap)
{
	if ((f == NULL) || (out == NULL)) {
		return 0;
	}
	if (f->len > SLCAN_MAX_DATA) {
		return 0;
	}

	char letter;
	if (f->is_fd) {
		if (f->is_remote) {
			return 0;
		}
		letter = f->is_brs ? 'b' : 'd';
	} else if (f->is_remote) {
		if (f->len > 8u) {
			return 0;
		}
		letter = 'r';
	} else {
		letter = 't';
	}

	if (f->id_type == SLCAN_ID_EXT) {
		if (f->id > 0x1FFFFFFFu) {
			return 0;
		}
		letter = (char)(letter - 32);	/* 扩展帧用大写字母 */
	} else {
		if (f->id > 0x7FFu) {
			return 0;
		}
	}

	int dlc;
	if (f->is_fd) {
		dlc = slcan_len_to_dlc(f->len);
	} else {
		dlc = (f->len <= 8u) ? (int)f->len : -1;
	}
	if (dlc < 0) {
		return 0;
	}

	/* 最长 139 字节 + NUL */
	if (cap < (SLCAN_LINE_MAX + 1u)) {
		/* 仍然允许精确够用的缓冲区 */
		size_t need = 1u + ((f->id_type == SLCAN_ID_EXT) ? 8u : 3u) + 1u
		            + ((f->is_remote ? 0u : (size_t)f->len) * 2u) + 1u + 1u;
		if (cap < need) {
			return 0;
		}
	}

	size_t pos = 0;
	out[pos++] = letter;
	pos = slcan_put_hex(out, pos, f->id, (f->id_type == SLCAN_ID_EXT) ? 8u : 3u);
	out[pos++] = slcan_hex[(uint8_t)dlc];

	if (!f->is_remote) {
		for (uint8_t i = 0; i < f->len; i++) {
			out[pos++] = slcan_hex[(f->data[i] >> 4) & 0xFu];
			out[pos++] = slcan_hex[f->data[i] & 0xFu];
		}
	}

	out[pos++] = '\r';
	if (pos < cap) {
		out[pos] = '\0';
	}
	return pos;
}

static slcan_cmd_t slcan_decode_frame(const char letter, const char *line, size_t len,
                                      slcan_frame_t *f)
{
	bool extended = (letter >= 'A') && (letter <= 'Z');
	char lower = extended ? (char)(letter + 32) : letter;
	bool fd;
	bool brs = false;
	bool remote = false;

	switch (lower) {
	case 't':
		fd = false;
		break;
	case 'r':
		fd = false;
		remote = true;
		break;
	case 'd':
		fd = true;
		break;
	case 'b':
		fd = true;
		brs = true;
		break;
	default:
		return SLCAN_CMD_BAD;
	}

	size_t id_digits = extended ? 8u : 3u;
	if (len < (1u + id_digits + 1u)) {
		return SLCAN_CMD_BAD;
	}

	uint32_t id = 0;
	for (size_t i = 1; i <= id_digits; i++) {
		uint8_t nibble;
		if (!slcan_nibble(line[i], &nibble)) {
			return SLCAN_CMD_BAD;
		}
		id = (id << 4) | nibble;
	}
	if (extended ? (id > 0x1FFFFFFFu) : (id > 0x7FFu)) {
		return SLCAN_CMD_BAD;
	}

	uint8_t dlc;
	if (!slcan_nibble(line[1u + id_digits], &dlc)) {
		return SLCAN_CMD_BAD;
	}

	size_t pos = 1u + id_digits + 1u;
	int bytes;
	if (fd) {
		bytes = slcan_dlc_to_len(dlc);
	} else {
		if (dlc > 8u) {
			return SLCAN_CMD_BAD;
		}
		bytes = (int)dlc;
	}
	if (bytes < 0) {
		return SLCAN_CMD_BAD;
	}

	if (remote) {
		if (pos != len) {
			return SLCAN_CMD_BAD;
		}
	} else {
		if (len != (pos + (size_t)bytes * 2u)) {
			return SLCAN_CMD_BAD;
		}
	}

	memset(f, 0, sizeof(*f));
	f->id = id;
	f->id_type = extended ? SLCAN_ID_EXT : SLCAN_ID_STD;
	f->is_fd = fd ? 1u : 0u;
	f->is_brs = brs ? 1u : 0u;
	f->is_remote = remote ? 1u : 0u;
	f->len = (uint8_t)bytes;

	if (!remote) {
		for (int i = 0; i < bytes; i++) {
			uint8_t hi, lo;
			if (!slcan_nibble(line[pos], &hi) || !slcan_nibble(line[pos + 1u], &lo)) {
				return SLCAN_CMD_BAD;
			}
			f->data[i] = (uint8_t)((hi << 4) | lo);
			pos += 2u;
		}
	}

	return SLCAN_CMD_TX;
}

slcan_cmd_t slcan_decode(const char *line, size_t len, slcan_frame_t *f, uint8_t *arg)
{
	if ((line == NULL) || (f == NULL) || (arg == NULL) || (len == 0u)) {
		return SLCAN_CMD_BAD;
	}

	/* 容忍末尾 CR/LF（调用者通常已经剥掉） */
	while ((len > 0u) && ((line[len - 1u] == '\r') || (line[len - 1u] == '\n'))) {
		len--;
	}
	if (len == 0u) {
		return SLCAN_CMD_NONE;
	}

	*arg = 0;
	switch (line[0]) {
	case 'O':
		return (len == 1u) ? SLCAN_CMD_OPEN : SLCAN_CMD_BAD;
	case 'C':
		return (len == 1u) ? SLCAN_CMD_CLOSE : SLCAN_CMD_BAD;
	case 'L':
		return (len == 1u) ? SLCAN_CMD_LISTEN : SLCAN_CMD_BAD;
	case 'V':
		return (len == 1u) ? SLCAN_CMD_VERSION : SLCAN_CMD_BAD;
	case 'E':
		return (len == 1u) ? SLCAN_CMD_ERROR : SLCAN_CMD_BAD;
	case 'S':
	case 'Y':
	case 'M':
	case 'A': {
		uint8_t nibble;
		if ((len != 2u) || !slcan_nibble(line[1], &nibble)) {
			return SLCAN_CMD_BAD;
		}
		*arg = nibble;
		if (line[0] == 'S') { return SLCAN_CMD_SET_NOMINAL; }
		if (line[0] == 'Y') { return SLCAN_CMD_SET_DATA; }
		if (line[0] == 'M') { return SLCAN_CMD_MODE; }
		return SLCAN_CMD_AUTO_RETX;
	}
	case 't':
	case 'T':
	case 'r':
	case 'R':
	case 'd':
	case 'D':
	case 'b':
	case 'B':
		return slcan_decode_frame(line[0], line, len, f);
	default:
		/* s<4 hex>（BTR）以及 N/Z/F 等暂不支持 */
		return SLCAN_CMD_BAD;
	}
}
