/*
 * fsm.h
 *
 *  Created on: Mar 5, 2020
 *      Author: Ben
 */


#ifndef INC_FSM_H_
#define INC_FSM_H_
#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>



#define MENU_MODE           0
#define CALIBRATION_MODE    1
#define MOTOR_MODE          2
#define SETUP_MODE          4
#define ENCODER_MODE        5
#define INIT_TEMP_MODE      6
#define FAULT_MODE          7

#define MENU_CMD			27
#define MOTOR_CMD			'm'
#define CAL_CMD				'c'
#define ENCODER_CMD		'e'
#define SETUP_CMD			's'
#define ZERO_CMD			'z'
#define DFU_CMD       'd'		// ROM ISP bootloader (整片烧写/救砖)
#define BOOTLOADER_CMD 'b'		// OpenBootloader at 0x08000000 (CAN OTA, 保留配置页)
#define ENTER_CMD			13



typedef struct{
	uint8_t state;
	uint8_t next_state;
	uint8_t ready;
	char cmd_buff[8];
	uint8_t bytecount;
	char cmd_id;
	/* Requests handed from interrupt context to the main loop, which does all
	 * the slow work (printing, flash writes) that must not block commutation */
	volatile uint8_t print_pending;			// print the menu/setup screen for the current state
	volatile uint8_t cmd_pending;			// a setup command is waiting in cmd_buff
	volatile uint8_t zero_pending;			// zero the mechanical position and save it
	volatile uint8_t save_pending;			// write the current config to flash (endpoint action.save)
	volatile uint8_t reset_config_pending;		// restore factory defaults + save (endpoint action.reset_config)
	volatile uint8_t erase_config_pending;		// erase both config pages (endpoint action.erase_config / CANopen 0x2010 / legacy CONTROL 5)
	volatile uint8_t reboot_pending;		// reboot after the reply went out (endpoint action.reboot)
	volatile uint8_t dfu_pending;			// reset into the ROM DFU bootloader after the reply (endpoint action.enter_dfu_mode / menu 'd' / legacy CAN 0xFF)
	volatile uint8_t bootloader_pending;		// reset into the OpenBootloader at 0x08000000 (endpoint action.enter_bootloader_mode / menu 'b')
	volatile uint8_t inertia_pending;		// run the inertia calibration (endpoint action.measure_inertia)
	volatile uint8_t cogging_pending;		// run the cogging-torque calibration (endpoint action.cogging_calibrate)
	volatile uint8_t gear_capture_pending;	// 建立双编参考（endpoint action.gear_capture，主循环里读副编码器）
	volatile uint8_t gear_read_pending;		// 只读一次副编码器并刷新遥测（endpoint action.gear_read）
	volatile uint8_t motor_refused;		// a MOTOR_MODE request was rejected because the motor is not calibrated
	volatile uint8_t save_status;			// result of the last save: 1 ok, 2 skipped, 3 failed
	volatile int8_t gear_status;			// 双编动作的结果：0 未执行、1 成功、<0 失败码（见 ps_dual_gear_*）
}FSMStruct;

void run_fsm(FSMStruct* fsmstate);
void run_fsm_slow(FSMStruct* fsmstate);
void update_fsm(FSMStruct * fsmstate, char fsm_input);
/* Request a state transition from non-ISR context (endpoint actions).  Writes
 * next_state/ready as one critical section, because run_fsm() reads them from
 * the control interrupt.  update_fsm() remains the serial/CAN input path. */
void request_fsm_state(FSMStruct * fsmstate, uint8_t next);
void fsm_enter_state(FSMStruct * fsmstate);
void fsm_exit_state(FSMStruct * fsmstate);
void enter_menu_state(void);
void enter_setup_state(void);
void enter_motor_mode(void);
void process_user_input(FSMStruct * fsmstate);

#ifdef __cplusplus
}
#endif

#endif /* INC_FSM_H_ */
