/*
 * CO_driver_n32.c
 *
 * CANopenNode v4.1 CAN driver for the N32H473 FDCAN2 peripheral.
 *
 * Design notes:
 *  - Hardware acceptance is one "accept every standard frame" filter installed
 *    by can.c for CAN_PROT_CANOPEN.  Matching against the CO_CANrx_t array is
 *    done here in software (CANmodule->useCANrxFilters = false), exactly like
 *    CYBERBEAST accepts all extended frames and filters the destination in
 *    software.  Consequence: a PDO COB-ID remap (pre-operational) needs no
 *    message-RAM or peripheral reconfiguration.
 *  - TX is synchronous: can_send_frame() already protects the FDCAN TX FIFO
 *    with a short critical section.  A per-cycle budget bounds the worst-case
 *    time spent in the commutation interrupt; frames over budget are queued in
 *    the CO_CANtx_t buffers (same mechanism as a full hardware mailbox) and
 *    flushed at the start of the next cycles.
 *  - Frames are fetched by can_tx_rx() and handed here one at a time, so this
 *    file never touches the RX FIFO.
 */

#include "301/CO_driver.h"

#include "can.h"
#include "structs.h"
#include "hw_config.h"

#include "co_driver_n32.h"

#ifndef CANOPEN_TX_BUDGET
#define CANOPEN_TX_BUDGET   4u      /* frames per 25 us control cycle */
#endif

static uint8_t co_tx_budget;

/* PRIMASK save/restore, used by CO_LOCK_OD / CO_LOCK_EMCY.  Kept as functions
 * because the macros must be usable as plain statements in CANopenNode. */
uint32_t CO_LOCK_OD_enter(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

void CO_LOCK_OD_exit(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/* ---- module lifecycle --------------------------------------------------- */

void CO_CANsetConfigurationMode(void *CANptr)
{
    (void)CANptr;
    /* The peripheral is configured once by MX_CAN1_Init(); CANopen never
     * re-enters configuration mode (bit rate/COB-IDs are fixed per boot). */
}

void CO_CANsetNormalMode(CO_CANmodule_t *CANmodule)
{
    if (CANmodule != NULL) {
        CANmodule->CANnormal = true;
    }
}

CO_ReturnError_t CO_CANmodule_init(CO_CANmodule_t *CANmodule, void *CANptr,
                                   CO_CANrx_t rxArray[], uint16_t rxSize,
                                   CO_CANtx_t txArray[], uint16_t txSize,
                                   uint16_t CANbitRate)
{
    (void)CANbitRate;

    if ((CANmodule == NULL) || (rxArray == NULL) || (txArray == NULL)) {
        return CO_ERROR_ILLEGAL_ARGUMENT;
    }

    CANmodule->CANptr = CANptr;
    CANmodule->rxArray = rxArray;
    CANmodule->rxSize = rxSize;
    CANmodule->txArray = txArray;
    CANmodule->txSize = txSize;
    CANmodule->CANerrorStatus = 0;
    CANmodule->CANnormal = false;
    CANmodule->useCANrxFilters = false;
    CANmodule->bufferInhibitFlag = false;
    CANmodule->firstCANtxMessage = true;
    CANmodule->CANtxCount = 0u;
    CANmodule->errOld = 0u;

    for (uint16_t i = 0u; i < rxSize; i++) {
        rxArray[i].ident = 0u;
        rxArray[i].mask = 0xFFFFu;
        rxArray[i].object = NULL;
        rxArray[i].CANrx_callback = NULL;
    }
    for (uint16_t i = 0u; i < txSize; i++) {
        txArray[i].bufferFull = false;
    }

    co_tx_budget = CANOPEN_TX_BUDGET;
    return CO_ERROR_NO;
}

void CO_CANmodule_disable(CO_CANmodule_t *CANmodule)
{
    (void)CANmodule;
}

CO_ReturnError_t CO_CANrxBufferInit(CO_CANmodule_t *CANmodule, uint16_t index,
                                    uint16_t ident, uint16_t mask, bool_t rtr,
                                    void *object,
                                    void (*CANrx_callback)(void *object, void *message))
{
    if ((CANmodule == NULL) || (object == NULL) || (CANrx_callback == NULL)
        || (index >= CANmodule->rxSize)) {
        return CO_ERROR_ILLEGAL_ARGUMENT;
    }

    CO_CANrx_t *buffer = &CANmodule->rxArray[index];
    buffer->object = object;
    buffer->CANrx_callback = CANrx_callback;
    buffer->ident = (uint16_t)(ident & 0x07FFu);
    if (rtr) {
        buffer->ident |= 0x0800u;
    }
    buffer->mask = (uint16_t)((mask & 0x07FFu) | 0x0800u);
    return CO_ERROR_NO;
}

CO_CANtx_t *CO_CANtxBufferInit(CO_CANmodule_t *CANmodule, uint16_t index,
                               uint16_t ident, bool_t rtr, uint8_t noOfBytes,
                               bool_t syncFlag)
{
    if ((CANmodule == NULL) || (index >= CANmodule->txSize)) {
        return NULL;
    }

    CO_CANtx_t *buffer = &CANmodule->txArray[index];
    buffer->ident = ((uint32_t)ident & 0x07FFu)
                    | ((uint32_t)((uint32_t)noOfBytes & 0x0Fu) << 11u)
                    | (rtr ? 0x8000u : 0u);
    buffer->bufferFull = false;
    buffer->syncFlag = syncFlag;
    return buffer;
}

/* ---- transmit ----------------------------------------------------------- */

/* 延迟发送的暂存副本。CANopenNode 的 CO_TPDOsend() 不检查 bufferFull 就会用下一个
 * 快照覆写同一个 CO_CANtx_t，所以排队时必须把载荷拷出来，否则总线上会出现半旧
 * 半新的 TPDO（主站会解出一个错误的位置/速度）。下标 = buffer - txArray。 */
#define CO_TX_STAGE_N   16u

typedef struct {
    uint16_t ident;         /* 与 CO_CANtx_t 一致：DLC 在 bits 11..14 */
    uint8_t  valid;
    uint8_t  data[8];
} co_tx_stage_t;

static co_tx_stage_t co_tx_stage[CO_TX_STAGE_N];

static uint16_t co_tx_index(CO_CANmodule_t *CANmodule, const CO_CANtx_t *b)
{
    return (uint16_t)(b - &CANmodule->txArray[0]);
}

static bool co_hw_send_payload(CO_CANmodule_t *CANmodule, CO_CANtx_t *b,
                               const uint8_t *data)
{
    uint8_t len = (uint8_t)((b->ident >> 11u) & 0x0Fu);
    if (len > 8u) {
        return false;
    }
    if (!can_send_frame(b->ident & 0x07FFu, FDCAN_STANDARD_ID, data, len)) {
        return false;
    }
    b->bufferFull = false;
    CANmodule->bufferInhibitFlag = b->syncFlag;
    if (CANmodule->firstCANtxMessage) {
        CANmodule->firstCANtxMessage = false;
    }
    return true;
}

static bool co_hw_send(CO_CANmodule_t *CANmodule, CO_CANtx_t *b)
{
    return co_hw_send_payload(CANmodule, b, b->data);
}

/* Push queued frames out, at most CANOPEN_TX_BUDGET per cycle. */
static void co_tx_drain(CO_CANmodule_t *CANmodule)
{
    if ((CANmodule == NULL) || (CANmodule->CANtxCount == 0u)) {
        return;
    }

    CO_CANtx_t *b = &CANmodule->txArray[0];
    for (uint16_t i = CANmodule->txSize; (i > 0u) && (co_tx_budget > 0u); i--, b++) {
        if (!b->bufferFull) {
            continue;
        }
        uint16_t idx = co_tx_index(CANmodule, b);
        const uint8_t *payload = b->data;
        if ((idx < CO_TX_STAGE_N) && (co_tx_stage[idx].valid != 0u)) {
            payload = co_tx_stage[idx].data;
        }
        if (!co_hw_send_payload(CANmodule, b, payload)) {
            break;
        }
        if (idx < CO_TX_STAGE_N) {
            co_tx_stage[idx].valid = 0u;
        }
        CANmodule->CANtxCount--;
        co_tx_budget--;
    }
}

CO_ReturnError_t CO_CANsend(CO_CANmodule_t *CANmodule, CO_CANtx_t *buffer)
{
    CO_ReturnError_t err = CO_ERROR_NO;

    if ((CANmodule == NULL) || (buffer == NULL)) {
        return CO_ERROR_ILLEGAL_ARGUMENT;
    }

    if (buffer->bufferFull) {
        if (!CANmodule->firstCANtxMessage) {
            CANmodule->CANerrorStatus |= CO_CAN_ERRTX_OVERFLOW;
        }
        return CO_ERROR_TX_OVERFLOW;
    }

    if ((co_tx_budget > 0u) && (CANmodule->CANtxCount == 0u)) {
        if (co_hw_send(CANmodule, buffer)) {
            co_tx_budget--;
            return err;
        }
    }

    /* No budget or the FIFO is busy: queue it, the next cycles drain it.
     * 拷一份载荷到驱动的 staging 区（见 co_tx_stage 的注释）。 */
    uint16_t idx = co_tx_index(CANmodule, buffer);
    if (idx >= CO_TX_STAGE_N) {
        return CO_ERROR_TX_OVERFLOW;        /* 不会发生：TX 缓冲远少于 16 个 */
    }
    co_tx_stage[idx].ident = buffer->ident;
    co_tx_stage[idx].valid = 1u;
    for (uint8_t i = 0u; i < 8u; i++) {
        co_tx_stage[idx].data[i] = buffer->data[i];
    }
    buffer->bufferFull = true;
    CANmodule->CANtxCount++;
    return err;
}

void CO_CANclearPendingSyncPDOs(CO_CANmodule_t *CANmodule)
{
    uint32_t deleted = 0u;

    if (CANmodule == NULL) {
        return;
    }

    if (CANmodule->bufferInhibitFlag) {
        CANmodule->bufferInhibitFlag = false;
        deleted = 1u;
    }
    if (CANmodule->CANtxCount != 0u) {
        CO_CANtx_t *b = &CANmodule->txArray[0];
        for (uint16_t i = CANmodule->txSize; i > 0u; i--, b++) {
            if (b->bufferFull && b->syncFlag) {
                b->bufferFull = false;
                uint16_t idx = co_tx_index(CANmodule, b);
                if (idx < CO_TX_STAGE_N) {
                    co_tx_stage[idx].valid = 0u;
                }
                CANmodule->CANtxCount--;
                deleted = 2u;
            }
        }
    }
    if (deleted != 0u) {
        CANmodule->CANerrorStatus |= CO_CAN_ERRTX_PDO_LATE;
    }
}

/* ---- error status ------------------------------------------------------- */

void CO_CANmodule_process(CO_CANmodule_t *CANmodule)
{
    if (CANmodule == NULL) {
        return;
    }

    FDCAN_ErrorCounters ec;
    FDCAN_ProtocolStatus ps;
    FDCAN_GetErrorCounters(FDCAN2, &ec);
    FDCAN_GetProtocolStatus(FDCAN2, &ps);

    uint32_t err = ((uint32_t)ec.TxErrorCnt << 16) | ((uint32_t)ec.RxErrorCnt << 8)
                   | (uint32_t)(ps.BusOff ? 1u : 0u);
    if (CANmodule->errOld == err) {
        return;
    }
    CANmodule->errOld = err;

    uint16_t status = CANmodule->CANerrorStatus;
    if (ps.BusOff) {
        status |= CO_CAN_ERRTX_BUS_OFF;
    } else {
        status &= (uint16_t)~(CO_CAN_ERRTX_BUS_OFF | CO_CAN_ERRRX_WARNING | CO_CAN_ERRRX_PASSIVE
                              | CO_CAN_ERRTX_WARNING | CO_CAN_ERRTX_PASSIVE);
        if (ec.RxErrorCnt >= 128u) {
            status |= CO_CAN_ERRRX_WARNING | CO_CAN_ERRRX_PASSIVE;
        } else if (ec.RxErrorCnt >= 96u) {
            status |= CO_CAN_ERRRX_WARNING;
        }
        if (ec.TxErrorCnt >= 128u) {
            status |= CO_CAN_ERRTX_WARNING | CO_CAN_ERRTX_PASSIVE;
        } else if (ec.TxErrorCnt >= 96u) {
            status |= CO_CAN_ERRTX_WARNING;
        }
        if ((status & CO_CAN_ERRTX_PASSIVE) == 0u) {
            status &= (uint16_t)~CO_CAN_ERRTX_OVERFLOW;
        }
    }
    CANmodule->CANerrorStatus = status;
}

/* ---- per-cycle hooks called from canopen_glue.c ------------------------- */

void canopen_driver_begin_cycle(CO_CANmodule_t *CANmodule)
{
    co_tx_budget = CANOPEN_TX_BUDGET;
    co_tx_drain(CANmodule);
}

/* One received frame, already fetched by can_tx_rx(). */
void canopen_driver_rx(CO_CANmodule_t *CANmodule, const can_frame_t *f)
{
    if ((CANmodule == NULL) || (f == NULL) || f->is_remote) {
        return;
    }
    if (f->id_type != FDCAN_STANDARD_ID) {
        return;
    }

    CO_CANrxMsg_t msg;
    msg.ident = (uint16_t)(f->id & 0x07FFu);
    msg.DLC = (f->len > 8u) ? 8u : f->len;
    for (uint8_t i = 0u; i < msg.DLC; i++) {
        msg.data[i] = f->data[i];
    }

    CO_CANrx_t *buffer = &CANmodule->rxArray[0];
    for (uint16_t i = CANmodule->rxSize; i > 0u; i--, buffer++) {
        if (((msg.ident ^ buffer->ident) & buffer->mask) == 0u) {
            if (buffer->CANrx_callback != NULL) {
                buffer->CANrx_callback(buffer->object, &msg);
            }
            return;
        }
    }
}
