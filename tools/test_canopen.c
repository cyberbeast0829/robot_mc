/*
 * test_canopen.c
 *
 * Host regression for the CANopen bring-up.  Compiles the real CANopenNode
 * v4.1 sources with the firmware's CO_driver_target.h (same CO_CONFIG_*
 * trimming) plus the generated OD, and drives it through a stub CAN driver:
 *
 *   1. CO_new / CO_CANinit / CO_CANopenInit / CO_CANopenInitPDO succeed
 *   2. the node boots in pre-operational and emits the boot-up heartbeat
 *   3. expedited SDO upload of 0x1000 returns the device type
 *   4. expedited SDO download of 0x1017 stores and reads back
 *   5. NMT start switches the node to operational
 *   6. an unknown object aborts with 0x06020000
 *
 * It also catches OD/CO_CONFIG mismatches (CO_ERROR_OD_PARAMETERS), which is
 * the failure mode that would otherwise only show up at power-on.
 */

#include <stdio.h>
#include <string.h>

#include "CANopen.h"
#include "OD.h"
#include "timing.h"
#include "preference_writer.h"

/* Backing store for the configuration macros referenced by the generated OD
 * (canopen/od.json "ref" entries).  The firmware defines these in main.c. */
float __float_reg[128];
int __int_reg[256];
/* Backing store for the macros referenced by the generated OD that only exist
 * in firmware modules the host test does not build (timing.c). */
volatile IsrTiming isr_timing;
/* OD.c 的 0x200F 直接引用 can.c 的诊断变量，host 侧也要给存储。 */
uint8_t  can_diag_tec;
uint8_t  can_diag_rec;
uint8_t  can_diag_lec;
uint32_t can_diag_ep_events;
uint32_t can_diag_tx_aborted;
/* 0x2000:05..07 的 ref 条目：prefs / PRE_CALIBRATED 在固件里由 main.c 定义。 */
PreferenceWriter prefs;
uint8_t pre_calibrated_flag;
/* 0x2012 的 ref 条目：标定进度镜像，固件里由 calibration.c 定义。 */
uint8_t cal_status_state;
uint8_t cal_status_done_ordering;
uint8_t cal_status_done_encoder;
uint8_t cal_status_done_rl;

/* ---- stub CAN driver ---------------------------------------------------- */

#define TX_CAPTURE_MAX 16

typedef struct {
    uint16_t id;
    uint8_t len;
    uint8_t data[8];
} tx_capture_t;

static tx_capture_t tx_capture[TX_CAPTURE_MAX];
static int tx_count;

uint32_t CO_LOCK_OD_enter(void) { return 0u; }
void CO_LOCK_OD_exit(uint32_t primask) { (void)primask; }

void CO_CANsetConfigurationMode(void *CANptr) { (void)CANptr; }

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
    tx_count = 0;
    return CO_ERROR_NO;
}

void CO_CANmodule_disable(CO_CANmodule_t *CANmodule) { (void)CANmodule; }

CO_ReturnError_t CO_CANrxBufferInit(CO_CANmodule_t *CANmodule, uint16_t index,
                                    uint16_t ident, uint16_t mask, bool_t rtr,
                                    void *object,
                                    void (*CANrx_callback)(void *object, void *message))
{
    if ((CANmodule == NULL) || (object == NULL) || (CANrx_callback == NULL)
        || (index >= CANmodule->rxSize)) {
        return CO_ERROR_ILLEGAL_ARGUMENT;
    }
    CO_CANrx_t *b = &CANmodule->rxArray[index];
    b->object = object;
    b->CANrx_callback = CANrx_callback;
    b->ident = (uint16_t)(ident & 0x07FFu);
    if (rtr) {
        b->ident |= 0x0800u;
    }
    b->mask = (uint16_t)((mask & 0x07FFu) | 0x0800u);
    return CO_ERROR_NO;
}

CO_CANtx_t *CO_CANtxBufferInit(CO_CANmodule_t *CANmodule, uint16_t index,
                               uint16_t ident, bool_t rtr, uint8_t noOfBytes,
                               bool_t syncFlag)
{
    if ((CANmodule == NULL) || (index >= CANmodule->txSize)) {
        return NULL;
    }
    CO_CANtx_t *b = &CANmodule->txArray[index];
    b->ident = ((uint32_t)ident & 0x07FFu)
               | ((uint32_t)((uint32_t)noOfBytes & 0x0Fu) << 11u)
               | (rtr ? 0x8000u : 0u);
    b->bufferFull = false;
    b->syncFlag = syncFlag;
    return b;
}

CO_ReturnError_t CO_CANsend(CO_CANmodule_t *CANmodule, CO_CANtx_t *buffer)
{
    if ((CANmodule == NULL) || (buffer == NULL)) {
        return CO_ERROR_ILLEGAL_ARGUMENT;
    }
    if (buffer->bufferFull) {
        return CO_ERROR_TX_OVERFLOW;
    }
    uint8_t len = (uint8_t)((buffer->ident >> 11u) & 0x0Fu);
    if (len > 8u) {
        return CO_ERROR_ILLEGAL_ARGUMENT;
    }
    if (tx_count < TX_CAPTURE_MAX) {
        tx_capture[tx_count].id = (uint16_t)(buffer->ident & 0x07FFu);
        tx_capture[tx_count].len = len;
        memcpy(tx_capture[tx_count].data, buffer->data, len);
        tx_count++;
    }
    CANmodule->firstCANtxMessage = false;
    return CO_ERROR_NO;
}

void CO_CANclearPendingSyncPDOs(CO_CANmodule_t *CANmodule) { (void)CANmodule; }
void CO_CANmodule_process(CO_CANmodule_t *CANmodule) { (void)CANmodule; }

/* Software receive filter, same policy as Core/Src/CO_driver_n32.c */
typedef struct {
    uint16_t ident;
    uint8_t DLC;
    uint8_t data[8];
} rx_msg_t;

static void feed_frame(CO_CANmodule_t *m, uint16_t id, const uint8_t *data, uint8_t len)
{
    rx_msg_t msg;
    msg.ident = id;
    msg.DLC = len;
    memset(msg.data, 0, sizeof(msg.data));
    memcpy(msg.data, data, len);

    CO_CANrx_t *b = &m->rxArray[0];
    for (uint16_t i = m->rxSize; i > 0u; i--, b++) {
        if (((msg.ident ^ b->ident) & b->mask) == 0u) {
            if (b->CANrx_callback != NULL) {
                b->CANrx_callback(b->object, &msg);
            }
            return;
        }
    }
}

/* ---- helpers ------------------------------------------------------------ */

static int failures;

static void check(int cond, const char *what)
{
    if (!cond) {
        printf("FAIL: %s\n", what);
        failures++;
    }
}

static const tx_capture_t *find_tx(uint16_t id)
{
    for (int i = 0; i < tx_count; i++) {
        if (tx_capture[i].id == id) {
            return &tx_capture[i];
        }
    }
    return NULL;
}

static int32_t rsp_i32(const tx_capture_t *r)
{
    uint32_t v = (uint32_t)r->data[4] | ((uint32_t)r->data[5] << 8)
               | ((uint32_t)r->data[6] << 16) | ((uint32_t)r->data[7] << 24);
    return (int32_t)v;
}

static float rsp_f32(const tx_capture_t *r)
{
    float v;
    memcpy(&v, &r->data[4], sizeof(v));
    return v;
}

static void run_co(CO_t *co, uint32_t dt_us)
{
    (void)CO_process(co, false, dt_us, NULL);
}

/* Same sequence as canopen_glue.c: SYNC/RPDO/TPDO are processed right after a
 * frame arrives (dt = 0) and once per millisecond for the timers. */
static void run_rt(CO_t *co, uint32_t dt_us)
{
    bool_t sync_was = CO_process_SYNC(co, dt_us, NULL);
    CO_process_RPDO(co, sync_was, dt_us, NULL);
    CO_process_TPDO(co, sync_was, dt_us, NULL);
}

int main(void)
{
    uint32_t heap_used = 0u;
    uint32_t err_info = 0u;
    const uint8_t node = 1u;

    CO_t *co = CO_new(NULL, &heap_used);
    check(co != NULL, "CO_new");
    if (co == NULL) {
        return 1;
    }
    printf("CO_new: %u bytes\n", (unsigned)heap_used);

    check(CO_CANinit(co, NULL, 1000u) == CO_ERROR_NO, "CO_CANinit");

    CO_ReturnError_t err = CO_CANopenInit(co, NULL, NULL, OD, NULL, 0u, 500u, 1000u,
                                          500u, false, node, &err_info);
    if (err == CO_ERROR_OD_PARAMETERS) {
        printf("FAIL: CO_CANopenInit OD parameters, index 0x%X\n", (unsigned)err_info);
        failures++;
    } else {
        check(err == CO_ERROR_NO, "CO_CANopenInit");
    }

    err = CO_CANopenInitPDO(co, co->em, OD, node, &err_info);
    if (err == CO_ERROR_OD_PARAMETERS) {
        printf("FAIL: CO_CANopenInitPDO OD parameters, index 0x%X\n", (unsigned)err_info);
        failures++;
    } else {
        check(err == CO_ERROR_NO, "CO_CANopenInitPDO");
    }

    CO_CANsetNormalMode(co->CANmodule);

    /* 1) boot-up: pre-operational + one heartbeat with state 0x00 */
    run_co(co, 1000u);
    check(CO_NMT_getInternalState(co->NMT) == CO_NMT_PRE_OPERATIONAL, "boots pre-operational");
    const tx_capture_t *hb = find_tx((uint16_t)(0x700u + node));
    check(hb != NULL && hb->len == 1u && hb->data[0] == 0x00u, "boot-up heartbeat");

    /* 2) SDO upload 0x1000 -> device type 0x00020192 (little endian) */
    tx_count = 0;
    const uint8_t upload[] = {0x40u, 0x00u, 0x10u, 0x00u, 0u, 0u, 0u, 0u};
    feed_frame(co->CANmodule, (uint16_t)(0x600u + node), upload, sizeof(upload));
    run_co(co, 1000u);
    const tx_capture_t *rsp = find_tx((uint16_t)(0x580u + node));
    check(rsp != NULL && rsp->len == 8u, "SDO upload response");
    if (rsp != NULL) {
        check(rsp->data[0] == 0x43u, "SDO upload command specifier");
        check(rsp->data[1] == 0x00u && rsp->data[2] == 0x10u, "SDO upload index");
        uint32_t dev = (uint32_t)rsp->data[4] | ((uint32_t)rsp->data[5] << 8)
                       | ((uint32_t)rsp->data[6] << 16) | ((uint32_t)rsp->data[7] << 24);
        check(dev == 0x00020192u, "SDO upload device type value");
    }

    /* 3) SDO download 0x1017 = 250, then read it back from the OD */
    tx_count = 0;
    const uint8_t download[] = {0x2Bu, 0x17u, 0x10u, 0x00u, 0xFAu, 0x00u, 0u, 0u};
    feed_frame(co->CANmodule, (uint16_t)(0x600u + node), download, sizeof(download));
    run_co(co, 1000u);
    rsp = find_tx((uint16_t)(0x580u + node));
    check(rsp != NULL && rsp->data[0] == 0x60u, "SDO download ack");
    check(OD_RAM.x1017_producer_hb_time == 250u, "SDO download stored");

    /* 4) NMT start -> operational */
    tx_count = 0;
    const uint8_t nmt_start[] = {0x01u, node};
    feed_frame(co->CANmodule, 0x000u, nmt_start, sizeof(nmt_start));
    run_co(co, 1000u);
    check(CO_NMT_getInternalState(co->NMT) == CO_NMT_OPERATIONAL, "NMT start -> operational");

    /* 5) unknown object -> abort 0x06020000 */
    tx_count = 0;
    const uint8_t bad[] = {0x40u, 0x00u, 0x55u, 0x55u, 0u, 0u, 0u, 0u};
    feed_frame(co->CANmodule, (uint16_t)(0x600u + node), bad, sizeof(bad));
    run_co(co, 1000u);
    rsp = find_tx((uint16_t)(0x580u + node));
    check(rsp != NULL && rsp->data[0] == 0x80u, "SDO abort for unknown object");
    if (rsp != NULL && rsp->data[0] == 0x80u) {
        uint32_t abort = (uint32_t)rsp->data[4] | ((uint32_t)rsp->data[5] << 8)
                         | ((uint32_t)rsp->data[6] << 16) | ((uint32_t)rsp->data[7] << 24);
        check(abort == 0x06020000u, "SDO abort code 0x06020000");
    }

    /* 6) SDO upload of a CiA 402 object (0x6064, INT32) */
    tx_count = 0;
    const uint8_t up_pos[] = {0x40u, 0x64u, 0x60u, 0x00u, 0u, 0u, 0u, 0u};
    feed_frame(co->CANmodule, (uint16_t)(0x600u + node), up_pos, sizeof(up_pos));
    run_co(co, 1000u);
    rsp = find_tx((uint16_t)(0x580u + node));
    check(rsp != NULL && rsp->data[0] == 0x43u && rsp->data[1] == 0x64u && rsp->data[2] == 0x60u,
          "SDO upload 0x6064");

    /* 6b) 0x2012 标定状态镜像：ref 到 cal_status_*，读回必须跟着变量走 */
    cal_status_state = 2u;
    cal_status_done_ordering = 1u;
    cal_status_done_encoder = 1u;
    cal_status_done_rl = 0u;
    tx_count = 0;
    const uint8_t up_cal[] = {0x40u, 0x12u, 0x20u, 0x01u, 0u, 0u, 0u, 0u};
    feed_frame(co->CANmodule, (uint16_t)(0x600u + node), up_cal, sizeof(up_cal));
    run_co(co, 1000u);
    rsp = find_tx((uint16_t)(0x580u + node));
    check(rsp != NULL && rsp->data[0] == 0x4Fu && rsp->data[4] == 2u,
          "SDO upload 0x2012:01 反映标定状态");
    tx_count = 0;
    const uint8_t up_cal4[] = {0x40u, 0x12u, 0x20u, 0x04u, 0u, 0u, 0u, 0u};
    feed_frame(co->CANmodule, (uint16_t)(0x600u + node), up_cal4, sizeof(up_cal4));
    run_co(co, 1000u);
    rsp = find_tx((uint16_t)(0x580u + node));
    check(rsp != NULL && rsp->data[4] == 0u, "SDO upload 0x2012:04 反映 done_rl");
    /* 越界子索引：0x2012 只有 4 个子索引 */
    tx_count = 0;
    const uint8_t up_cal9[] = {0x40u, 0x12u, 0x20u, 0x09u, 0u, 0u, 0u, 0u};
    feed_frame(co->CANmodule, (uint16_t)(0x600u + node), up_cal9, sizeof(up_cal9));
    run_co(co, 1000u);
    rsp = find_tx((uint16_t)(0x580u + node));
    check(rsp != NULL && rsp->data[0] == 0x80u, "0x2012:09 -> SDO abort");

    /* 6c) encoder calibration diagnostics (0x2001, read-only refs) */
    __int_reg[5] = 1234; /* E_ZERO */
    __int_reg[4] = 5678; /* M_ZERO */
    __int_reg[0] = 1;    /* PHASE_ORDER */
    tx_count = 0;
    const uint8_t up_ez[] = {0x40u, 0x01u, 0x20u, 0x01u, 0u, 0u, 0u, 0u};
    feed_frame(co->CANmodule, (uint16_t)(0x600u + node), up_ez, sizeof(up_ez));
    run_co(co, 1000u);
    rsp = find_tx((uint16_t)(0x580u + node));
    check(rsp != NULL && rsp->data[0] == 0x43u, "SDO upload 0x2001:01");
    check(rsp != NULL && rsp_i32(rsp) == 1234, "0x2001:01 reads E_ZERO");
    tx_count = 0;
    const uint8_t up_mz[] = {0x40u, 0x01u, 0x20u, 0x02u, 0u, 0u, 0u, 0u};
    feed_frame(co->CANmodule, (uint16_t)(0x600u + node), up_mz, sizeof(up_mz));
    run_co(co, 1000u);
    rsp = find_tx((uint16_t)(0x580u + node));
    check(rsp != NULL && rsp_i32(rsp) == 5678, "0x2001:02 reads M_ZERO");
    tx_count = 0;
    const uint8_t up_po[] = {0x40u, 0x01u, 0x20u, 0x03u, 0u, 0u, 0u, 0u};
    feed_frame(co->CANmodule, (uint16_t)(0x600u + node), up_po, sizeof(up_po));
    run_co(co, 1000u);
    rsp = find_tx((uint16_t)(0x580u + node));
    check(rsp != NULL && rsp_i32(rsp) == 1, "0x2001:03 reads PHASE_ORDER");

    /* 6d) 0x2000:04 is the q-axis inductance, not L_D */
    __float_reg[11] = 1.0e-5f; /* L_D */
    __float_reg[12] = 2.0e-5f; /* L_Q */
    tx_count = 0;
    const uint8_t up_l[] = {0x40u, 0x00u, 0x20u, 0x04u, 0u, 0u, 0u, 0u};
    feed_frame(co->CANmodule, (uint16_t)(0x600u + node), up_l, sizeof(up_l));
    run_co(co, 1000u);
    rsp = find_tx((uint16_t)(0x580u + node));
    check(rsp != NULL && rsp_f32(rsp) == 2.0e-5f, "0x2000:04 reads L_Q");

    /* 6e) 0x2008 layout: current loop first, outer-loop gains after */
    __float_reg[2] = 2000.0f;  /* I_BW */
    __float_reg[25] = 20.0f;   /* POS_GAIN */
    __float_reg[26] = 12.5f;   /* VEL_GAIN */
    tx_count = 0;
    const uint8_t up_bw[] = {0x40u, 0x08u, 0x20u, 0x01u, 0u, 0u, 0u, 0u};
    feed_frame(co->CANmodule, (uint16_t)(0x600u + node), up_bw, sizeof(up_bw));
    run_co(co, 1000u);
    rsp = find_tx((uint16_t)(0x580u + node));
    check(rsp != NULL && rsp_f32(rsp) == 2000.0f, "0x2008:01 is current_loop_bw");
    tx_count = 0;
    const uint8_t up_vg[] = {0x40u, 0x08u, 0x20u, 0x06u, 0u, 0u, 0u, 0u};
    feed_frame(co->CANmodule, (uint16_t)(0x600u + node), up_vg, sizeof(up_vg));
    run_co(co, 1000u);
    rsp = find_tx((uint16_t)(0x580u + node));
    check(rsp != NULL && rsp_f32(rsp) == 12.5f, "0x2008:06 is velocity_loop_kp");
    tx_count = 0;
    const uint8_t up_pg[] = {0x40u, 0x08u, 0x20u, 0x08u, 0u, 0u, 0u, 0u};
    feed_frame(co->CANmodule, (uint16_t)(0x600u + node), up_pg, sizeof(up_pg));
    run_co(co, 1000u);
    rsp = find_tx((uint16_t)(0x580u + node));
    check(rsp != NULL && rsp_f32(rsp) == 20.0f, "0x2008:08 is position_loop_kp");
    /* derived current-loop gains are read-only */
    tx_count = 0;
    const uint8_t wr_kd[] = {0x23u, 0x08u, 0x20u, 0x02u, 0u, 0u, 0u, 0u};
    feed_frame(co->CANmodule, (uint16_t)(0x600u + node), wr_kd, sizeof(wr_kd));
    run_co(co, 1000u);
    rsp = find_tx((uint16_t)(0x580u + node));
    check(rsp != NULL && rsp->data[0] == 0x80u, "0x2008:02 write aborts");
    if (rsp != NULL && rsp->data[0] == 0x80u) {
        check(rsp_i32(rsp) == 0x06010002, "0x2008:02 abort is read-only");
    }
    /* 0x2008:01 is writable */
    tx_count = 0;
    uint8_t wr_bw[8] = {0x23u, 0x08u, 0x20u, 0x01u, 0u, 0u, 0u, 0u};
    float bw_new = 1500.0f;
    memcpy(&wr_bw[4], &bw_new, sizeof(bw_new));
    feed_frame(co->CANmodule, (uint16_t)(0x600u + node), wr_bw, sizeof(wr_bw));
    run_co(co, 1000u);
    rsp = find_tx((uint16_t)(0x580u + node));
    check(rsp != NULL && rsp->data[0] == 0x60u, "0x2008:01 SDO download ack");
    check(__float_reg[2] == bw_new, "0x2008:01 write reaches I_BW");

    /* 6f) 0x6091 is read-only; factor group 0x6093 is not implemented */
    tx_count = 0;
    const uint8_t wr_gear[] = {0x23u, 0x91u, 0x60u, 0x01u, 0x01u, 0u, 0u, 0u};
    feed_frame(co->CANmodule, (uint16_t)(0x600u + node), wr_gear, sizeof(wr_gear));
    run_co(co, 1000u);
    rsp = find_tx((uint16_t)(0x580u + node));
    check(rsp != NULL && rsp->data[0] == 0x80u, "0x6091:01 write aborts");
    if (rsp != NULL && rsp->data[0] == 0x80u) {
        check(rsp_i32(rsp) == 0x06010002, "0x6091:01 abort is read-only");
    }
    tx_count = 0;
    const uint8_t up_pf[] = {0x40u, 0x93u, 0x60u, 0x00u, 0u, 0u, 0u, 0u};
    feed_frame(co->CANmodule, (uint16_t)(0x600u + node), up_pf, sizeof(up_pf));
    run_co(co, 1000u);
    rsp = find_tx((uint16_t)(0x580u + node));
    check(rsp != NULL && rsp->data[0] == 0x80u, "0x6093 does not exist");
    if (rsp != NULL && rsp->data[0] == 0x80u) {
        check(rsp_i32(rsp) == 0x06020000, "0x6093 abort is no-object");
    }


    /* 7) default RPDO1 mapping: controlword (16) + modes of operation (8) +
     *    target position (32), applied on SYNC.  Produce known values first so
     *    TPDO1 content can be verified in the same exchange. */    OD_RAM.x6041_statusword = 0x0237u;
    OD_RAM.x6061_modes_of_operation_display = 8u;
    OD_RAM.x6064_position_actual_value = 0x11223344;
    OD_RAM.x607A_target_position = 0;
    tx_count = 0;
    const uint8_t rpdo1[] = {0x0Fu, 0x00u, 0x08u, 0x78u, 0x56u, 0x34u, 0x12u};
    feed_frame(co->CANmodule, (uint16_t)(0x200u + node), rpdo1, sizeof(rpdo1));
    const uint8_t sync[] = {0x00u};
    feed_frame(co->CANmodule, 0x080u, sync, 0u);
    run_rt(co, 1000u);
    check(OD_RAM.x6040_controlword == 0x000Fu, "RPDO1 -> 0x6040 on SYNC");
    check(OD_RAM.x6060_modes_of_operation == 8, "RPDO1 -> 0x6060 on SYNC");
    check(OD_RAM.x607A_target_position == 0x12345678, "RPDO1 -> 0x607A on SYNC");
    /* 短帧不能被当成 RPDO1 套用（长度不符时 CANopenNode 丢弃） */
    const uint8_t rpdo1_short[] = {0x06u, 0x00u, 0x08u};
    OD_RAM.x6040_controlword = 0;
    feed_frame(co->CANmodule, (uint16_t)(0x200u + node), rpdo1_short, sizeof(rpdo1_short));
    feed_frame(co->CANmodule, 0x080u, sync, 0u);
    run_rt(co, 1000u);
    check(OD_RAM.x6040_controlword == 0, "RPDO1 长度不符时丢弃");

    /* 8) TPDO1 (SYNC type) carries statusword + mode display + position, in
     *    mapping order and little endian */
    const tx_capture_t *tpdo1 = find_tx((uint16_t)(0x180u + node));
    check(tpdo1 != NULL, "TPDO1 transmitted on SYNC");
    if (tpdo1 != NULL) {
        check(tpdo1->len == 7u, "TPDO1 length 7");
        const uint8_t want[] = {0x37u, 0x02u, 0x08u, 0x44u, 0x33u, 0x22u, 0x11u};
        check(memcmp(tpdo1->data, want, sizeof(want)) == 0, "TPDO1 payload order");
    }

    if (failures == 0) {
        printf("test_canopen: all tests passed\n");
        return 0;
    }
    printf("test_canopen: %d failure(s)\n", failures);
    return 1;
}
