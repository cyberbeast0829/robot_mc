/*
 * can_diag.h
 *
 * CAN bus diagnostics shared between the driver (can.c) and the CANopen object
 * dictionary.  Kept free of device headers so the host-side OD test
 * (tools/test_canopen.c) can include it.
 */

#ifndef CAN_DIAG_H
#define CAN_DIAG_H

#include <stdint.h>

/* "TX is genuinely wedged" threshold, in intervals of the 10 ms throttle inside
 * can_busoff_service(): 200 * 10 ms = 2 s without a single successful
 * transmission while frames are still queued.  Error-passive alone is NOT a
 * reason to touch the queue — a passive node that still gets ACKed keeps
 * transmitting and TEC drops by one per frame, so the queue must be left alone
 * (unconditionally cancelling it makes the node permanently mute). */
#define CAN_TX_STUCK_TICKS	200u

/* Sampled every 10 ms by can_busoff_service(). */
extern uint8_t  can_diag_tec;			// transmit error counter
extern uint8_t  can_diag_rec;			// receive error counter
extern uint8_t  can_diag_lec;			// last error code (PSR.LEC)
extern uint32_t can_diag_ep_events;		// times the node became error passive
extern uint32_t can_diag_tx_aborted;	// frames dropped to unblock a stalled TX queue

#endif /* CAN_DIAG_H */
