/*
 * cia402.h
 *
 * CiA 402 drive profile.  Phase A only refreshes the error register so that
 * the bring-up can be observed; the state machine and the operating modes are
 * added in the following phases.
 */

#ifndef CIA402_H
#define CIA402_H

#include <stdint.h>

/* One-time init (called from canopen_init): resets the state machine. */
void cia402_init(void);

/* Called from the 1 ms tick and right after a SYNC batch (commutation
 * interrupt context): run the CiA 402 state machine, apply the active
 * operating mode to the control loop and publish the produced values.
 * Must stay cheap - it runs at 1 kHz. */
void cia402_rt(void);

/* Called from the main loop: state machine housekeeping that may not run in
 * the interrupt (currently nothing). */
void cia402_slow(void);

/* NMT state change: Stopped / Reset must disable the drive (CiA 402 goes to
 * Switch On Disabled). 0 = initialising, 4 = stopped, 5 = operational,
 * 127 = pre-operational. */
void cia402_nmt_changed(uint8_t nmt_state);

#endif /* CIA402_H */
