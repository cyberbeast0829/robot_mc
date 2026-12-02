#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "slcan_codec.h"

static int failures;

static void check(int condition, const char *what)
{
	if (!condition) {
		printf("FAIL: %s\n", what);
		failures++;
	}
}

static void expect_encode(const slcan_frame_t *f, const char *expected)
{
	char out[SLCAN_LINE_MAX + 1];
	size_t n = slcan_encode(f, out, sizeof(out));
	check(n == strlen(expected), "encode length");
	if (n == strlen(expected)) {
		check(memcmp(out, expected, n) == 0, expected);
		if (memcmp(out, expected, n) != 0) {
			printf("  got: %.*s\n", (int)n, out);
		}
	}
}

static slcan_frame_t mk(uint32_t id, uint8_t ext, uint8_t len, uint8_t fill)
{
	slcan_frame_t f;
	memset(&f, 0, sizeof(f));
	f.id = id;
	f.id_type = ext ? SLCAN_ID_EXT : SLCAN_ID_STD;
	f.len = len;
	for (uint8_t i = 0; i < len; i++) {
		f.data[i] = (uint8_t)(fill + i);
	}
	return f;
}

static void expect_roundtrip(const slcan_frame_t *f)
{
	char out[SLCAN_LINE_MAX + 1];
	size_t n = slcan_encode(f, out, sizeof(out));
	check(n > 0, "encode roundtrip");
	if (n == 0) {
		return;
	}
	slcan_frame_t back;
	uint8_t arg = 0;
	slcan_cmd_t cmd = slcan_decode(out, n, &back, &arg);
	check(cmd == SLCAN_CMD_TX, "roundtrip decode type");
	check(back.id == f->id, "roundtrip id");
	check(back.id_type == f->id_type, "roundtrip id type");
	check(back.is_remote == f->is_remote, "roundtrip remote");
	check(back.is_fd == f->is_fd, "roundtrip fd");
	check(back.is_brs == f->is_brs, "roundtrip brs");
	check(back.len == f->len, "roundtrip len");
	if ((back.len == f->len) && !f->is_remote) {
		check(memcmp(back.data, f->data, f->len) == 0, "roundtrip data");
	}
}

static void expect_bad(const char *line)
{
	slcan_frame_t f;
	uint8_t arg = 0;
	slcan_cmd_t cmd = slcan_decode(line, strlen(line), &f, &arg);
	check(cmd == SLCAN_CMD_BAD, line);
}

static void expect_cmd(const char *line, slcan_cmd_t expected, uint8_t expected_arg)
{
	slcan_frame_t f;
	uint8_t arg = 0;
	slcan_cmd_t cmd = slcan_decode(line, strlen(line), &f, &arg);
	check(cmd == expected, line);
	if (expected_arg != 0xFF) {
		check(arg == expected_arg, line);
	}
}

int main(void)
{
	slcan_frame_t f;

	f = mk(0x123, 0, 2, 0xDE);
	expect_encode(&f, "t1232DEDF\r");
	expect_roundtrip(&f);

	f = mk(0x12345678, 1, 1, 0x01);
	expect_encode(&f, "T12345678101\r");
	expect_roundtrip(&f);

	f = mk(0x7FF, 0, 4, 0);
	f.is_remote = 1;
	expect_encode(&f, "r7FF4\r");
	expect_roundtrip(&f);

	f = mk(0x1FFFFFFF, 1, 8, 0);
	f.is_remote = 1;
	expect_encode(&f, "R1FFFFFFF8\r");
	expect_roundtrip(&f);

	f = mk(0x123, 0, 12, 0x10);
	f.is_fd = 1;
	expect_roundtrip(&f);
	check(slcan_encode(&f, NULL, 0) == 0, "null buffer");

	f = mk(0x12345678, 1, 64, 0x20);
	f.is_fd = 1;
	f.is_brs = 1;
	expect_roundtrip(&f);

	f = mk(0, 0, 0, 0);
	expect_encode(&f, "t0000\r");
	expect_roundtrip(&f);

	f = mk(0x7FF, 0, 8, 0x30);
	expect_encode(&f, "t7FF83031323334353637\r");

	expect_cmd("O", SLCAN_CMD_OPEN, 0xFF);
	expect_cmd("C", SLCAN_CMD_CLOSE, 0xFF);
	expect_cmd("L", SLCAN_CMD_LISTEN, 0xFF);
	expect_cmd("V", SLCAN_CMD_VERSION, 0xFF);
	expect_cmd("E", SLCAN_CMD_ERROR, 0xFF);
	expect_cmd("S8", SLCAN_CMD_SET_NOMINAL, 8);
	expect_cmd("Y5", SLCAN_CMD_SET_DATA, 5);
	expect_cmd("M1", SLCAN_CMD_MODE, 1);
	expect_cmd("A0", SLCAN_CMD_AUTO_RETX, 0);

	expect_cmd("t1232DEAD\r", SLCAN_CMD_TX, 0xFF);

	expect_bad("");
	expect_bad("X");
	expect_bad("t123");
	expect_bad("t1239");
	expect_bad("t12G0");
	expect_bad("t1232DE");
	expect_bad("t1232DEADFF");
	expect_bad("T1232DEAD");
	expect_bad("t8000");
	expect_bad("T20000000100");
	expect_bad("d123F00");
	expect_bad("S");
	expect_bad("S10");
	expect_bad("s1234");

	check(slcan_len_to_dlc(0) == 0, "dlc 0");
	check(slcan_len_to_dlc(8) == 8, "dlc 8");
	check(slcan_len_to_dlc(12) == 9, "dlc 12");
	check(slcan_len_to_dlc(64) == 15, "dlc 64");
	check(slcan_len_to_dlc(9) == -1, "dlc invalid");
	check(slcan_dlc_to_len(15) == 64, "len 64");
	check(slcan_dlc_to_len(9) == 12, "len 12");
	check(slcan_dlc_to_len(16) == -1, "len invalid");
	check(slcan_pad_len(0) == 0, "pad 0");
	check(slcan_pad_len(8) == 8, "pad 8");
	check(slcan_pad_len(9) == 12, "pad 9");
	check(slcan_pad_len(19) == 20, "pad 19 (FD heartbeat)");
	check(slcan_pad_len(20) == 20, "pad 20");
	check(slcan_pad_len(64) == 64, "pad 64");
	check(slcan_pad_len(65) == -1, "pad 65");

	if (failures == 0) {
		printf("test_slcan_codec: OK\n");
		return 0;
	}
	printf("test_slcan_codec: %d failure(s)\n", failures);
	return 1;
}
