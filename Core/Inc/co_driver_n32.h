/*
 * co_driver_n32.h
 *
 * Firmware-facing hooks of the CANopenNode CAN driver (CO_driver_n32.c).
 * Only canopen_glue.c and can.c need these; nothing here pulls CANopen
 * headers into the rest of the firmware.
 */

#ifndef CO_DRIVER_N32_H
#define CO_DRIVER_N32_H

#include "301/CO_driver.h"
#include "can.h"

/* Called once per control cycle, before any frame is handed over: resets the
 * per-cycle transmit budget and pushes queued frames out. */
void canopen_driver_begin_cycle(CO_CANmodule_t *CANmodule);

/* Hand one frame received by can_tx_rx() to the CANopen rx filters. */
void canopen_driver_rx(CO_CANmodule_t *CANmodule, const can_frame_t *f);

#endif /* CO_DRIVER_N32_H */
