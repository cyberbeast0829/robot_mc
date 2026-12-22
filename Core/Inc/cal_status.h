/*
 * cal_status.h
 *
 * 标定进度镜像，给 CANopen 0x2012 读（也方便调试器看）。
 * 由主循环 run_fsm_slow() 维护，中断里不碰；不含设备头文件，
 * host 侧的 OD 测试（tools/test_canopen.c）能直接包含。
 */

#ifndef CAL_STATUS_H
#define CAL_STATUS_H

#include <stdint.h>

#define CAL_STATE_IDLE		0u	// 没在标定；也从未标定成功过
#define CAL_STATE_RUNNING	1u	// 正在标定（FSM 处于 CALIBRATION_MODE）
#define CAL_STATE_DONE		2u	// 已标定（config.pre_calibrated 为真）
#define CAL_STATE_FAILED	3u	// 上一次标定失败（comm_encoder_cal.failed 锁存）

extern uint8_t cal_status_state;		// CAL_STATE_*
extern uint8_t cal_status_done_ordering;	// 相序 / 极对数已测完
extern uint8_t cal_status_done_encoder;		// 编码器零位与 LUT 已测完
extern uint8_t cal_status_done_rl;		// R / L / Ld-Lq / 磁链已测完

#endif /* CAL_STATUS_H */
