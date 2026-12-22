/*
 * test_cia402.c
 *
 * CiA 402 controlword decode / state transition table / statusword state bits
 * (Core/Inc/cia402_law.h) host regression.
 *
 * Covers: the full controlword command table including the "don't care" bits
 * 4..6 and the fault reset bit, every transition the standard allows, that no
 * transition ever jumps between states the table does not connect, and the
 * statusword state pattern (bits 0..3/6) for every state.
 *
 * Run: make hosttest
 */

#include <stdio.h>
#include <stdint.h>

#include "cia402_law.h"

static int failures;

#define CHECK(cond) do{ \
    if(!(cond)){ \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        failures++; \
    } \
}while(0)

static const char *state_name(cia402_state_t st)
{
    switch (st) {
    case CIA402_ST_NOT_READY:          return "NotReady";
    case CIA402_ST_SWITCH_ON_DISABLED: return "SwitchOnDisabled";
    case CIA402_ST_READY_TO_SWITCH_ON: return "ReadyToSwitchOn";
    case CIA402_ST_SWITCHED_ON:        return "SwitchedOn";
    case CIA402_ST_OPERATION_ENABLED:  return "OperationEnabled";
    case CIA402_ST_QUICK_STOP_ACTIVE:  return "QuickStopActive";
    case CIA402_ST_FAULT_REACTION:     return "FaultReaction";
    case CIA402_ST_FAULT:              return "Fault";
    }
    return "?";
}

/* ---- controlword decoding ---------------------------------------------- */

static void test_decode(void)
{
    /* Standard command table, with the mode specific bits 4..6 and the fault
     * reset bit 7 set to all combinations that must not change the command. */
    const struct {
        uint16_t cw;
        cia402_cmd_t cmd;
    } cases[] = {
        {0x0000u, CIA402_CMD_DISABLE_VOLTAGE},
        {0x0001u, CIA402_CMD_DISABLE_VOLTAGE},   /* bit0 x */
        {0x0004u, CIA402_CMD_DISABLE_VOLTAGE},   /* bit2 x */
        {0x0005u, CIA402_CMD_DISABLE_VOLTAGE},
        {0x0002u, CIA402_CMD_QUICK_STOP},
        {0x0003u, CIA402_CMD_QUICK_STOP},
        {0x000Au, CIA402_CMD_QUICK_STOP},
        {0x0006u, CIA402_CMD_SHUTDOWN},
        {0x000Eu, CIA402_CMD_SHUTDOWN},
        {0x0086u, CIA402_CMD_SHUTDOWN},          /* + fault reset bit */
        {0x0046u, CIA402_CMD_SHUTDOWN},          /* + PP bit6 */
        {0x0007u, CIA402_CMD_SWITCH_ON},
        {0x000Fu, CIA402_CMD_ENABLE_OP},
        {0x001Fu, CIA402_CMD_ENABLE_OP},         /* + PP set-point bit4 */
        {0x007Fu, CIA402_CMD_ENABLE_OP},         /* + bits 4..6 */
        {0x008Fu, CIA402_CMD_ENABLE_OP},         /* + fault reset */
            /* bit1 = 0 is "disable voltage" for every combination (bit 7 is a
             * don't-care in the command table, so e.g. 0x0080 decodes too) */
            {0x0008u, CIA402_CMD_DISABLE_VOLTAGE},
            {0x0009u, CIA402_CMD_DISABLE_VOLTAGE},
            {0x000Cu, CIA402_CMD_DISABLE_VOLTAGE},
            {0x000Du, CIA402_CMD_DISABLE_VOLTAGE},
            {0x0080u, CIA402_CMD_DISABLE_VOLTAGE},
    };

    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        cia402_cmd_t got = cia402_decode_cw(cases[i].cw);
        if (got != cases[i].cmd) {
            printf("FAIL decode 0x%04X: got %d want %d\n", cases[i].cw, (int)got,
                   (int)cases[i].cmd);
            failures++;
        }
    }

    /* Bits 4..6 and 7 must never influence the decode. */
    for (uint16_t hi = 0; hi < 16u; hi++) {
        for (uint16_t low = 0; low < 16u; low++) {
            uint16_t cw = (uint16_t)((hi << 4) | low);
            cia402_cmd_t ref = cia402_decode_cw(low);
            if (cia402_decode_cw(cw) != ref) {
                printf("FAIL decode high bits 0x%04X\n", cw);
                failures++;
            }
        }
    }
}

/* ---- transitions ------------------------------------------------------- */

static cia402_state_t step(cia402_state_t st, uint16_t cw)
{
    return cia402_next_state(st, cia402_decode_cw(cw));
}

static void expect_step(cia402_state_t from, uint16_t cw, cia402_state_t want)
{
    cia402_state_t got = step(from, cw);
    if (got != want) {
        printf("FAIL %s + 0x%04X -> %s, want %s\n", state_name(from), cw,
               state_name(got), state_name(want));
        failures++;
    }
}

static void test_transitions(void)
{
    const uint16_t SHUTDOWN = 0x0006u;
    const uint16_t SWITCH_ON = 0x0007u;
    const uint16_t ENABLE = 0x000Fu;
    const uint16_t QUICK_STOP = 0x0002u;
    const uint16_t DISABLE_V = 0x0000u;

    /* Switch on disabled */
    expect_step(CIA402_ST_SWITCH_ON_DISABLED, SHUTDOWN, CIA402_ST_READY_TO_SWITCH_ON);
    expect_step(CIA402_ST_SWITCH_ON_DISABLED, SWITCH_ON, CIA402_ST_SWITCH_ON_DISABLED);
    expect_step(CIA402_ST_SWITCH_ON_DISABLED, ENABLE, CIA402_ST_SWITCH_ON_DISABLED);
    expect_step(CIA402_ST_SWITCH_ON_DISABLED, QUICK_STOP, CIA402_ST_SWITCH_ON_DISABLED);
    expect_step(CIA402_ST_SWITCH_ON_DISABLED, DISABLE_V, CIA402_ST_SWITCH_ON_DISABLED);

    /* Ready to switch on */
    expect_step(CIA402_ST_READY_TO_SWITCH_ON, SWITCH_ON, CIA402_ST_SWITCHED_ON);
    expect_step(CIA402_ST_READY_TO_SWITCH_ON, ENABLE, CIA402_ST_READY_TO_SWITCH_ON);
    expect_step(CIA402_ST_READY_TO_SWITCH_ON, SHUTDOWN, CIA402_ST_READY_TO_SWITCH_ON);
    expect_step(CIA402_ST_READY_TO_SWITCH_ON, DISABLE_V, CIA402_ST_SWITCH_ON_DISABLED);
    expect_step(CIA402_ST_READY_TO_SWITCH_ON, QUICK_STOP, CIA402_ST_READY_TO_SWITCH_ON);

    /* Switched on */
    expect_step(CIA402_ST_SWITCHED_ON, ENABLE, CIA402_ST_OPERATION_ENABLED);
    expect_step(CIA402_ST_SWITCHED_ON, SHUTDOWN, CIA402_ST_READY_TO_SWITCH_ON);
    expect_step(CIA402_ST_SWITCHED_ON, DISABLE_V, CIA402_ST_SWITCH_ON_DISABLED);
    expect_step(CIA402_ST_SWITCHED_ON, SWITCH_ON, CIA402_ST_SWITCHED_ON);
    expect_step(CIA402_ST_SWITCHED_ON, QUICK_STOP, CIA402_ST_SWITCHED_ON);

    /* Operation enabled: 0x07 is "disable operation" (same bit pattern as
     * switch on, distinguished by the source state). */
    expect_step(CIA402_ST_OPERATION_ENABLED, SHUTDOWN, CIA402_ST_READY_TO_SWITCH_ON);
    expect_step(CIA402_ST_OPERATION_ENABLED, QUICK_STOP, CIA402_ST_QUICK_STOP_ACTIVE);
    expect_step(CIA402_ST_OPERATION_ENABLED, DISABLE_V, CIA402_ST_SWITCH_ON_DISABLED);
    expect_step(CIA402_ST_OPERATION_ENABLED, ENABLE, CIA402_ST_OPERATION_ENABLED);
    expect_step(CIA402_ST_OPERATION_ENABLED, SWITCH_ON, CIA402_ST_SWITCHED_ON);

    /* Quick stop active */
    expect_step(CIA402_ST_QUICK_STOP_ACTIVE, ENABLE, CIA402_ST_OPERATION_ENABLED);
    expect_step(CIA402_ST_QUICK_STOP_ACTIVE, DISABLE_V, CIA402_ST_SWITCH_ON_DISABLED);
    expect_step(CIA402_ST_QUICK_STOP_ACTIVE, SHUTDOWN, CIA402_ST_QUICK_STOP_ACTIVE);

    /* Fault states ignore the command table. */
    for (uint16_t cw = 0; cw < 16u; cw++) {
        expect_step(CIA402_ST_FAULT_REACTION, cw, CIA402_ST_FAULT_REACTION);
        expect_step(CIA402_ST_FAULT, cw, CIA402_ST_FAULT);
    }
}

/* "Disable operation" shares the 0x07 bit pattern with "switch on"; only the
 * source state tells them apart.  Verify both readings. */
static void test_disable_operation_pattern(void)
{
    CHECK(cia402_decode_cw(0x0007u) == CIA402_CMD_SWITCH_ON);
    CHECK(cia402_decode_cw(0x000Fu) == CIA402_CMD_ENABLE_OP);
    expect_step(CIA402_ST_READY_TO_SWITCH_ON, 0x0007u, CIA402_ST_SWITCHED_ON);
    expect_step(CIA402_ST_OPERATION_ENABLED, 0x0007u, CIA402_ST_SWITCHED_ON);
}

/* ---- statusword -------------------------------------------------------- */

static void test_statusword(void)
{
    const struct {
        cia402_state_t st;
        uint16_t bits;
    } cases[] = {
        {CIA402_ST_NOT_READY, 0x0000u},
        {CIA402_ST_SWITCH_ON_DISABLED, 0x0040u},
        {CIA402_ST_READY_TO_SWITCH_ON, 0x0021u},
        {CIA402_ST_SWITCHED_ON, 0x0023u},
        {CIA402_ST_OPERATION_ENABLED, 0x0027u},
        {CIA402_ST_QUICK_STOP_ACTIVE, 0x0007u},
        {CIA402_ST_FAULT_REACTION, 0x000Fu},
        {CIA402_ST_FAULT, 0x0008u},
    };

    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        uint16_t got = cia402_state_bits(cases[i].st);
        if (got != cases[i].bits) {
            printf("FAIL statusword %s: 0x%04X want 0x%04X\n", state_name(cases[i].st),
                   got, cases[i].bits);
            failures++;
        }
        /* Bits 4 (voltage enabled) and 7 (warning) are conditions, not state. */
        CHECK((got & 0x0090u) == 0u);
        CHECK((cases[i].bits & CIA402_SW_STATE_MASK) == cases[i].bits);
    }
}

int main(void)
{
    test_decode();
    test_transitions();
    test_disable_operation_pattern();
    test_statusword();

    if (failures == 0) {
        printf("test_cia402: all checks passed\n");
        return 0;
    }
    printf("test_cia402: %d failure(s)\n", failures);
    return 1;
}
