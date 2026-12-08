#ifndef INC_OVERLOAD_H_
#define INC_OVERLOAD_H_

#include <stdint.h>

/* 主循环调用（run_fsm_slow）：推进绕组热模型，必要时锁存 FAULT_OVERLOAD。
 * 不进 40 kHz 中断；只读现有信号，不参与控制环。 */
void overload_poll(void);

/* 遥测（telemetry.overload_*） */
uint8_t overload_state(void);		/* ML_OL_* 位 */
float overload_h(void);				/* 热容量占用率 0..1 */
float overload_cap(void);			/* 热 fold-back 后的电流上限 A */

/* WARN 上升沿事件，读一次即清除（串口打印用） */
uint8_t overload_take_warn_event(void);

/* 跳闸瞬间的值（FAULT_MODE 报告用） */
float overload_trip_i(void);
float overload_trip_h(void);

#endif /* INC_OVERLOAD_H_ */
