#ifndef INC_STALL_H_
#define INC_STALL_H_

#include <stdint.h>

/* 主循环调用（run_fsm_slow）：满足判据时锁存 FAULT_STALL。
 * 不进 40 kHz 中断，只读现有信号。 */
void stall_poll(void);

/* 命令/状态被清零时复位去抖计时（zero_commands / 进电机模式） */
void stall_reset(void);

/* 遥测：去抖进度（s）与最近一拍的三个与门 */
float stall_timer_s(void);
uint8_t stall_flags(void);

/* 跳闸瞬间捕捉到的值（FAULT_MODE 报告用；zero_commands 之后仍可读） */
float stall_trip_v_ref(void);
float stall_trip_v_fb(void);

#endif /* INC_STALL_H_ */
