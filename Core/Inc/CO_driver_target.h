/*
 * CO_driver_target.h
 *
 * CANopenNode v4.1 target definitions for the N32H473CE (Cortex-M4).
 * Included from 301/CO_driver.h, so this file must stay pure C (standard
 * headers only) - the firmware headers are pulled in by CO_driver_n32.c.
 *
 * Feature trimming: only NMT + heartbeat producer, EMCY (+ 0x1003 history),
 * SDO server, SYNC and 4x RPDO / 4x TPDO are compiled.  SDO client, TIME,
 * node guarding, heartbeat consumer, LSS, LEDs, GFC, SRDO, ASCII gateway,
 * trace and the OD storage module are off.  Anything enabled here must have
 * matching entries in the generated OD (OD.h / OD.c).
 */

#ifndef CO_DRIVER_TARGET_H
#define CO_DRIVER_TARGET_H

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- stack configuration ------------------------------------------------ */

/* No heap: CANopenNode keeps its objects (and the CAN rx/tx arrays) in static
 * globals sized by the *_CNT macros in OD.h.  This is what makes CO_new()
 * acceptable on this target - the firmware has no allocator. */
#define CO_USE_GLOBALS

#define CO_CONFIG_NMT       (CO_CONFIG_NMT_CALLBACK_CHANGE | CO_CONFIG_FLAG_CALLBACK_PRE)
#define CO_CONFIG_HB_CONS   (0)
#define CO_CONFIG_NODE_GUARDING (0)
#define CO_CONFIG_EM        (CO_CONFIG_EM_PRODUCER | CO_CONFIG_EM_HISTORY)
#define CO_CONFIG_SDO_SRV   (CO_CONFIG_SDO_SRV_SEGMENTED | CO_CONFIG_FLAG_CALLBACK_PRE)
#define CO_CONFIG_SDO_SRV_BUFFER_SIZE 32U
#define CO_CONFIG_SDO_CLI   (0)
#define CO_CONFIG_SYNC      (CO_CONFIG_SYNC_ENABLE | CO_CONFIG_SYNC_PRODUCER | CO_CONFIG_FLAG_CALLBACK_PRE)
#define CO_CONFIG_PDO       (CO_CONFIG_RPDO_ENABLE | CO_CONFIG_TPDO_ENABLE \
                             | CO_CONFIG_RPDO_TIMERS_ENABLE | CO_CONFIG_TPDO_TIMERS_ENABLE \
                             | CO_CONFIG_PDO_SYNC_ENABLE | CO_CONFIG_PDO_OD_IO_ACCESS \
                             | CO_CONFIG_FLAG_OD_DYNAMIC)
#define CO_CONFIG_TIME      (0)
#define CO_CONFIG_LSS       (0)
#define CO_CONFIG_LEDS      (0)
#define CO_CONFIG_GFC       (0)
#define CO_CONFIG_SRDO      (0)
#define CO_CONFIG_GTW       (0)
#define CO_CONFIG_TRACE     (0)
#define CO_CONFIG_STORAGE   (0)

/* ---- basic types -------------------------------------------------------- */

#define CO_LITTLE_ENDIAN
#define CO_SWAP_16(x) x
#define CO_SWAP_32(x) x
#define CO_SWAP_64(x) x

typedef uint_fast8_t bool_t;
typedef float float32_t;
typedef double float64_t;

/* ---- received frame ----------------------------------------------------- */

/* Built by the driver from can_frame_t; ident carries the RTR bit in bit 11
 * (same encoding as CO_CANrx_t.ident / CO_CANtx_t.ident below). */
typedef struct {
    uint16_t ident;
    uint8_t DLC;
    uint8_t data[8];
} CO_CANrxMsg_t;

#define CO_CANrxMsg_readIdent(msg) ((uint16_t)((const CO_CANrxMsg_t*)(msg))->ident)
#define CO_CANrxMsg_readDLC(msg)   ((uint8_t)((const CO_CANrxMsg_t*)(msg))->DLC)
#define CO_CANrxMsg_readData(msg)  ((const uint8_t*)((const CO_CANrxMsg_t*)(msg))->data)

typedef struct {
    uint16_t ident;
    uint16_t mask;
    void* object;
    void (*CANrx_callback)(void* object, void* message);
} CO_CANrx_t;

/* ident layout: id[0..10] | DLC[11..14] | rtr[15] (see CO_CANtxBufferInit) */
typedef struct {
    uint32_t ident;
    uint8_t DLC;
    uint8_t data[8];
    volatile bool_t bufferFull;
    volatile bool_t syncFlag;
} CO_CANtx_t;

typedef struct {
    void* CANptr;
    CO_CANrx_t* rxArray;
    uint16_t rxSize;
    CO_CANtx_t* txArray;
    uint16_t txSize;
    uint16_t CANerrorStatus;
    volatile bool_t CANnormal;
    volatile bool_t useCANrxFilters;
    volatile bool_t bufferInhibitFlag;
    volatile bool_t firstCANtxMessage;
    volatile uint16_t CANtxCount;
    uint32_t errOld;
} CO_CANmodule_t;

typedef struct {
    void* addr;
    size_t len;
    uint8_t subIndexOD;
    uint8_t attr;
    void* addrNV;
} CO_storage_entry_t;

/* ---- critical sections -------------------------------------------------- */

/* The 40 kHz commutation interrupt is the "real-time thread": it pre-processes
 * frames and runs SYNC/RPDO/TPDO.  The main loop is the mainline thread and
 * runs NMT/SDO/EMCY/heartbeat.  Masking interrupts in the main loop therefore
 * excludes the RT thread.  Inside the ISR the same macros are a no-op cost of
 * a few cycles (PRIMASK is already set by the exception). */
uint32_t CO_LOCK_OD_enter(void);
void CO_LOCK_OD_exit(uint32_t primask);

#define CO_LOCK_OD(CAN_MODULE)   uint32_t co_od_primask_ = CO_LOCK_OD_enter()
#define CO_UNLOCK_OD(CAN_MODULE) CO_LOCK_OD_exit(co_od_primask_)

/* Fault reaction feeds the EMCY ring buffer from the ISR while the main loop
 * drains it. */
#define CO_LOCK_EMCY(CAN_MODULE)   uint32_t co_emcy_primask_ = CO_LOCK_OD_enter()
#define CO_UNLOCK_EMCY(CAN_MODULE) CO_LOCK_OD_exit(co_emcy_primask_)

/* CO_CANsend() -> can_send_frame(), which already protects the TX FIFO. */
#define CO_LOCK_CAN_SEND(CAN_MODULE)
#define CO_UNLOCK_CAN_SEND(CAN_MODULE)

/* ---- rx flag synchronisation (same core, single producer) ---------------- */

#define CO_MemoryBarrier() __sync_synchronize()
#define CO_FLAG_READ(rxNew) ((rxNew) != NULL)
#define CO_FLAG_SET(rxNew)                                                                                             \
    {                                                                                                                  \
        CO_MemoryBarrier();                                                                                            \
        rxNew = (void*)1L;                                                                                             \
    }
#define CO_FLAG_CLEAR(rxNew)                                                                                           \
    {                                                                                                                  \
        CO_MemoryBarrier();                                                                                            \
        rxNew = NULL;                                                                                                  \
    }

#ifdef __cplusplus
}
#endif

#endif /* CO_DRIVER_TARGET_H */
