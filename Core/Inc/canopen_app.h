/*
 * canopen_app.h
 *
 * Application side of the CANopen object dictionary: identity values, the
 * rated/serial values that come from the firmware configuration, and the
 * write callbacks for objects that must do more than store a number
 * (currently 0x1010 store / 0x1011 restore).
 *
 * Produced (read-only) values live in cia402.c, which runs at 1 kHz.
 */

#ifndef CANOPEN_APP_H
#define CANOPEN_APP_H

/* Fill the identity/rated objects and register the OD write callbacks.
 * Called once from canopen_init(), before the stack starts. */
void canopen_app_init(void);

#endif /* CANOPEN_APP_H */
