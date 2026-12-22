/*
 * canopen_glue.h
 *
 * CANopen (CiA 301) + CiA 402 protocol for the FOC firmware.  Registered as a
 * can_protocol_t when config.can_prot == CAN_PROT_CANOPEN.
 *
 * Context split (see docs/DEV.md):
 *   - 40 kHz ISR : canopen_rx() pre-processes frames (RPDO land in the OD) and
 *                  runs SYNC/RPDO/TPDO so a SYNC reaches the control loop in
 *                  the same cycle.
 *   - 1 ms tick  : event/inhibit timers, heartbeat, TPDO event transmission.
 *   - main loop  : canopen_poll() runs NMT, SDO server, EMCY and the OD
 *                  housekeeping.  Nothing here blocks the commutation ISR.
 */

#ifndef CANOPEN_GLUE_H
#define CANOPEN_GLUE_H

#include <stdbool.h>
#include <stdint.h>
#include "can.h"

void canopen_init(void);                /* once, after MX_CAN1_Init() */
bool canopen_ready(void);               /* OD + node id valid, stack running */
void canopen_rx(const can_frame_t *f);  /* ISR, one frame */
void canopen_tick_1ms(void);            /* ISR, 1 ms cadence */
void canopen_poll(void);                /* main loop */

bool canopen_is_for_me(const can_frame_t *f);
bool canopen_is_broadcast(const can_frame_t *f);

/* Error/status for telemetry (0 = running, >0 = init failure code) */
uint8_t canopen_state(void);

/* Emergency (EMCY) producer for the CiA 402 layer: report/clear a critical
 * manufacturer error. `code` is the CiA 402 error code (0x603F value). */
void canopen_emcy_report(uint16_t code, bool active);

/* Command lease: set by a received SYNC or RPDO, consumed by cia402_rt().
 * Keeps config.can_timeout meaningful - a master that stops sending loses the
 * drive after the usual timeout. */
bool canopen_take_cmd_lease(void);
void canopen_grant_cmd_lease(void);

#endif /* CANOPEN_GLUE_H */
