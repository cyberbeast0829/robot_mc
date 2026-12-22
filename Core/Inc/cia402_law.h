/*
 * cia402_law.h
 *
 * CiA 402 controlword decoding, state machine transition table and statusword
 * state bits.  Deliberately free of firmware headers so tools/test_cia402.c can
 * exercise it on the host (same pattern as motion_law.h / stall_law.h).
 *
 * The side effects of a transition (gate drive on/off, command reset, stop
 * ramping) stay in cia402.c; this file only answers "what does the standard
 * say the next state is".
 */

#ifndef CIA402_LAW_H
#define CIA402_LAW_H

#include <stdint.h>

typedef enum {
    CIA402_ST_NOT_READY = 0,
    CIA402_ST_SWITCH_ON_DISABLED,
    CIA402_ST_READY_TO_SWITCH_ON,
    CIA402_ST_SWITCHED_ON,
    CIA402_ST_OPERATION_ENABLED,
    CIA402_ST_QUICK_STOP_ACTIVE,
    CIA402_ST_FAULT_REACTION,
    CIA402_ST_FAULT
} cia402_state_t;

typedef enum {
    CIA402_CMD_NONE = 0,
    CIA402_CMD_SHUTDOWN,
    CIA402_CMD_SWITCH_ON,       /* 0x07: "switch on", or "disable operation"
                                 * when the drive is in Operation Enabled -
                                 * both commands share the same bit pattern */
    CIA402_CMD_DISABLE_VOLTAGE,
    CIA402_CMD_QUICK_STOP,
    CIA402_CMD_ENABLE_OP
} cia402_cmd_t;

#define CIA402_CW_FAULT_RESET   0x0080u
#define CIA402_CW_HALT          0x0100u
#define CIA402_CW_PP_SETPOINT   0x0010u   /* profile position: new set-point */
#define CIA402_CW_PP_RELATIVE   0x0040u   /* profile position: relative */

#define CIA402_SW_TARGET_REACHED    0x0400u
#define CIA402_SW_INTERNAL_LIMIT    0x0800u
#define CIA402_SW_SETPOINT_ACK      0x1000u   /* CSP / PP bit 12 */
#define CIA402_SW_REMOTE            0x0200u
#define CIA402_SW_WARNING           0x0080u
#define CIA402_SW_VOLTAGE_ENABLED   0x0010u

/* Bits 0..3, 5 and 6 identify the state; 4 and 7 are conditions, 8..15 status.
 * Comparing (statusword & CIA402_SW_STATE_MASK) against cia402_state_bits() is
 * the standard conformance check (bit 5 = quick stop must be 1 outside Quick
 * Stop Active, hence it is inside the mask). */
#define CIA402_SW_STATE_MASK    0x006Fu

/* Decode the controlword into a state machine command.  Bits 4..6 are mode
 * specific and bit 7 is the fault reset (only evaluated in the fault states),
 * so neither takes part here.  Precedence follows the CiA 402 table: shutdown,
 * then enable operation, then switch on, then disable voltage / quick stop. */
static inline cia402_cmd_t cia402_decode_cw(uint16_t cw)
{
    const uint16_t c = (uint16_t)(cw & 0x007Fu);

    if ((c & 0x0007u) == 0x0006u) {
        return CIA402_CMD_SHUTDOWN;
    }
    if ((c & 0x000Fu) == 0x000Fu) {
        return CIA402_CMD_ENABLE_OP;
    }
    if ((c & 0x0007u) == 0x0007u) {
        return CIA402_CMD_SWITCH_ON;
    }
    if ((c & 0x0002u) == 0x0000u) {
        return CIA402_CMD_DISABLE_VOLTAGE;
    }
    if ((c & 0x0002u) == 0x0002u) {
        return CIA402_CMD_QUICK_STOP;
    }
    return CIA402_CMD_NONE;
}

/* Nominal next state.  Stop options (0x605A/0x605B/0x605C) and the fault
 * reaction delay are applied on top of this in cia402.c: those only decide
 * *how* the transition is made, not *where* it ends. */
static inline cia402_state_t cia402_next_state(cia402_state_t st, cia402_cmd_t cmd)
{
    switch (st) {
    case CIA402_ST_SWITCH_ON_DISABLED:
        if (cmd == CIA402_CMD_SHUTDOWN) {
            return CIA402_ST_READY_TO_SWITCH_ON;
        }
        break;
    case CIA402_ST_READY_TO_SWITCH_ON:
        if (cmd == CIA402_CMD_SWITCH_ON) {
            return CIA402_ST_SWITCHED_ON;
        }
        if (cmd == CIA402_CMD_DISABLE_VOLTAGE) {
            return CIA402_ST_SWITCH_ON_DISABLED;
        }
        break;
    case CIA402_ST_SWITCHED_ON:
        if (cmd == CIA402_CMD_ENABLE_OP) {
            return CIA402_ST_OPERATION_ENABLED;
        }
        if (cmd == CIA402_CMD_SHUTDOWN) {
            return CIA402_ST_READY_TO_SWITCH_ON;
        }
        if (cmd == CIA402_CMD_DISABLE_VOLTAGE) {
            return CIA402_ST_SWITCH_ON_DISABLED;
        }
        break;
    case CIA402_ST_OPERATION_ENABLED:
        /* 0x07 is "disable operation" here (the bit pattern of switch on). */
        if (cmd == CIA402_CMD_SWITCH_ON) {
            return CIA402_ST_SWITCHED_ON;
        }
        if (cmd == CIA402_CMD_QUICK_STOP) {
            return CIA402_ST_QUICK_STOP_ACTIVE;
        }
        if (cmd == CIA402_CMD_SHUTDOWN) {
            return CIA402_ST_READY_TO_SWITCH_ON;
        }
        if (cmd == CIA402_CMD_DISABLE_VOLTAGE) {
            return CIA402_ST_SWITCH_ON_DISABLED;
        }
        break;
    case CIA402_ST_QUICK_STOP_ACTIVE:
        if (cmd == CIA402_CMD_ENABLE_OP) {
            return CIA402_ST_OPERATION_ENABLED;
        }
        if (cmd == CIA402_CMD_DISABLE_VOLTAGE) {
            return CIA402_ST_SWITCH_ON_DISABLED;
        }
        break;
    default:
        /* Fault Reaction Active -> Fault and Fault -> Switch On Disabled are
         * driven by time / the fault reset edge, not by the command table. */
        break;
    }
    return st;
}

/* State bits of the statusword (bits 0..3, 5 and 6 only). */
static inline uint16_t cia402_state_bits(cia402_state_t st)
{
    switch (st) {
    case CIA402_ST_SWITCH_ON_DISABLED: return 0x0040u;
    case CIA402_ST_READY_TO_SWITCH_ON: return 0x0021u;
    case CIA402_ST_SWITCHED_ON:        return 0x0023u;
    case CIA402_ST_OPERATION_ENABLED:  return 0x0027u;
    case CIA402_ST_QUICK_STOP_ACTIVE:  return 0x0007u;
    case CIA402_ST_FAULT_REACTION:     return 0x000Fu;
    case CIA402_ST_FAULT:              return 0x0008u;
    default:                           return 0x0000u;
    }
}

#endif /* CIA402_LAW_H */
