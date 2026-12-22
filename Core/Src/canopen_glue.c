/*
 * canopen_glue.c
 *
 * Wires CANopenNode into the firmware's protocol abstraction.
 *
 * Time base: controller.loop_count increments every 25 us in the commutation
 * interrupt, so it is a monotonic microsecond clock readable from both the ISR
 * and the main loop (unsigned wrap is handled by the delta arithmetic).
 */

#include "canopen_glue.h"

#include "CANopen.h"
#include "OD.h"
#include "canopen_app.h"
#include "cia402.h"
#include "co_driver_n32.h"
#include "main.h"
#include "structs.h"
#include "user_config.h"

#define CANOPEN_TIME_PER_CYCLE_US   25u
#define CANOPEN_FIRST_HB_MS         500u
#define CANOPEN_SDO_SRV_TIMEOUT_MS  1000u
#define CANOPEN_SDO_CLI_TIMEOUT_MS  500u

static CO_t *co;
static uint32_t co_time_prev_us;
static uint8_t co_state;        /* 0 = ready, otherwise an init failure code */
static volatile uint8_t co_cmd_lease;
/* ISR 收到 SYNC 就置位；TPDO 组包在主循环做（见 canopen_rx 的注释）。 */
static volatile uint8_t co_tpdo_pending;

static uint32_t co_now_us(void)
{
    return (uint32_t)controller.loop_count * CANOPEN_TIME_PER_CYCLE_US;
}

bool canopen_ready(void)
{
    return (co != NULL) && (co_state == 0u);
}

uint8_t canopen_state(void)
{
    return co_state;
}

bool canopen_take_cmd_lease(void)
{
    if (co_cmd_lease == 0u) {
        return false;
    }
    co_cmd_lease = 0u;
    return true;
}

void canopen_grant_cmd_lease(void)
{
    co_cmd_lease = 1u;
}

void canopen_emcy_report(uint16_t code, bool active)
{
    if (!canopen_ready()) {
        return;
    }
    /* Manufacturer error bit: reported through 0x1001 bit 0 (generic) and, when
     * CO_CONFIG_EM_PRODUCER is on, as an EMCY frame carrying the CiA 402 code. */
    const uint8_t bit = (uint8_t)(CO_EM_MANUFACTURER_START + 0x10u);
    if (active) {
        CO_errorReport(co->em, bit, code, 0u);
    } else {
        CO_errorReset(co->em, bit, 0u);
    }
}

static void co_nmt_changed(CO_NMT_internalState_t state)
{
    cia402_nmt_changed((uint8_t)state);
}

static void co_start(void)
{
    uint8_t node_id = (uint8_t)CAN_ID;

    co_state = 0u;
    /* 0 is the NMT broadcast address and >127 does not fit the 7-bit node
     * field, so an out-of-range config.can_id disables CANopen instead of
     * silently mis-addressing every frame. */
    if ((node_id == 0u) || (node_id > 127u)) {
        co_state = 1u;
        return;
    }

    uint32_t heap_used = 0u;
    co = CO_new(NULL, &heap_used);
    if (co == NULL) {
        co_state = 2u;
        return;
    }

    if (CO_CANinit(co, NULL, (uint16_t)(can_active_baud() / 1000u)) != CO_ERROR_NO) {
        co_state = 3u;
        return;
    }

    /* Start in Pre-operational and let the master issue NMT Start, as a normal
     * CANopen slave does.  Error register bits reported through 0x1001. */
    uint32_t err_info = 0u;
    if (CO_CANopenInit(co, NULL, NULL, OD, NULL, 0u, CANOPEN_FIRST_HB_MS,
                       CANOPEN_SDO_SRV_TIMEOUT_MS, CANOPEN_SDO_CLI_TIMEOUT_MS,
                       false, node_id, &err_info) != CO_ERROR_NO) {
        co_state = 4u;
        return;
    }
    if (CO_CANopenInitPDO(co, co->em, OD, node_id, &err_info) != CO_ERROR_NO) {
        co_state = 5u;
        return;
    }

    CO_CANsetNormalMode(co->CANmodule);
    co_time_prev_us = co_now_us();

    /* ⚠ CO_CANopenInit() → CO_NMT_init() 会 memset 掉 NMT，连带清掉 pFunctNMT，
     * 所以每次（重新）启动都要重新注册：CO_RESET_COMM 会再走一遍 co_start()，
     * 漏掉这一步的话 cia402_nmt_changed() 再也不会被调用，节点收到 NMT stop
     * 之后仍保持 operation-enabled、按旧目标继续跑。
     * initCallbackChanged() 会立刻用当前状态回调一次（INITIALIZING=0），
     * 正好把 CiA 402 状态机拉回 Switch-On-Disabled。 */
    CO_NMT_initCallbackChanged(co->NMT, co_nmt_changed);
}

void canopen_init(void)
{
    co_state = 6u;
    canopen_app_init();
    cia402_init();
    co_start();

    if (canopen_ready()) {
        myprintf("CANOPEN: node %u, %u kbit/s\r\n", (unsigned)CAN_ID,
                 (unsigned)(can_active_baud() / 1000u));
    } else {
        myprintf("CANOPEN: init failed (%u)\r\n", (unsigned)co_state);
    }
}

static bool canopen_is_rpdo(uint16_t cob)
{
    const uint32_t ids[4] = {
        OD_RAM.x1400_cob_id_used_by_rpdo.cob_id_used_by_rpdo,
        OD_RAM.x1401_cob_id_used_by_rpdo.cob_id_used_by_rpdo,
        OD_RAM.x1402_cob_id_used_by_rpdo.cob_id_used_by_rpdo,
        OD_RAM.x1403_cob_id_used_by_rpdo.cob_id_used_by_rpdo,
    };
    for (uint8_t i = 0; i < 4u; i++) {
        if (ids[i] & 0x80000000u) {
            continue;
        }
        if ((uint16_t)(ids[i] & 0x7FFu) == cob) {
            return true;
        }
    }
    return false;
}

void canopen_rx(const can_frame_t *f)
{
    if (!canopen_ready()) {
        return;
    }

    uint16_t cob = (uint16_t)(f->id & 0x7FFu);
    bool rt = (cob == (uint16_t)(OD_RAM.x1005_cob_id_sync & 0x7FFu));

    if (rt || canopen_is_rpdo(cob)) {
        /* A frame from the master is the command lease: only then may
         * controller.timeout be reset (see canopen_glue.h). */
        canopen_grant_cmd_lease();
    }

    canopen_driver_rx(co->CANmodule, f);

    if (rt) {
        /* SYNC 当拍只做"落命令"：RPDO 解包把控制字/目标立刻写进 command，
         * 指令延迟保持为零。dt = 0 让计时器停在 1 ms tick 里推进。
         *
         * ⚠ TPDO 组包**不要**放回这里，也不要放进 1 ms tick（两者都在 ISR）：
         * 台架实测 SYNC 当拍做完整条链会让 ISR 冲到 ~9000 拍（预算 6000），
         * 每次 SYNC 丢一个控制周期。组包改到主循环 canopen_poll()，代价是
         * TPDO 里的实测值最多晚一个主循环（~1 ms），指令方向不受影响。 */
        bool_t sync_was = CO_process_SYNC(co, 0u, NULL);
        CO_process_RPDO(co, sync_was, 0u, NULL);
        if (sync_was) {
            co_tpdo_pending = 1u;
        }
    }
}

void canopen_tick_1ms(void)
{
    if (!canopen_ready()) {
        return;
    }

    /* RPDO 在 ISR 里已经解包过了，这里的 sync_was 基本恒为 false（便宜）；
     * 保留这次调用是为了让 SYNC 的计数/超时窗口按真实时间推进。
     *
     * ⚠ cia402_rt() **不在**这里：它在中位使能时单次要 ~2 k 拍，而本 tick 也跑在
     * 40 kHz ISR 里，和运动控制律（run_fsm ~3.9 k 拍）撞在同一拍就会越过一拍预算
     * （台架实测 total_max 7431 > 6000）。它内部计时用 controller.loop_count 的
     * 差值算 dt，对调用频率不敏感，所以放到主循环 canopen_poll() 里跑。 */
    bool_t sync_was = CO_process_SYNC(co, 1000u, NULL);
    CO_process_RPDO(co, sync_was, 1000u, NULL);

    CO_CANmodule_process(co->CANmodule);
}

void canopen_poll(void)
{
    if (!canopen_ready()) {
        return;
    }

    uint32_t now = co_now_us();
    uint32_t dt = now - co_time_prev_us;
    co_time_prev_us = now;

    /* CiA 402 状态机 + 发布实测值。放主循环：内部 dt 由 controller.loop_count
     * 算出（rt_dt_ms = Δcycles / 40），与调用频率无关；指令落命令的路径
     * （CO_process_RPDO）仍在 ISR 里，所以 CSP/CSV 的同拍延迟不受影响。 */
    cia402_rt();

    /* TPDO 组包（SYNC 触发的按 syncWas 立刻发，事件定时器的按 dt 判）。
     * 必须排在 cia402_rt() 之后，帧里带的才是本次发布的实测值；放在主循环
     * 是为了不占 ISR 预算。取标志用临界区：ISR 在这两条语句之间置位会被写 0
     * 吞掉，下一次 SYNC 之前的 TPDO 就丢了。 */
    NVIC_DisableIRQ(PWM_ISR);
    bool_t sync_was = (co_tpdo_pending != 0u);
    co_tpdo_pending = 0u;
    NVIC_EnableIRQ(PWM_ISR);
    CO_process_TPDO(co, sync_was, dt, NULL);

    CO_NMT_reset_cmd_t reset = CO_process(co, false, dt, NULL);

    if (reset == CO_RESET_COMM) {
        co_start();
    } else if (reset == CO_RESET_APP) {
        /* 只有 NMT reset node (0x81) 会走到这里：安全停下后再复位整机。 */
        state.reboot_pending = 1;
    }

    cia402_slow();
}

/* ---- SLCAN bridge classification --------------------------------------- */

bool canopen_is_broadcast(const can_frame_t *f)
{
    if (f->id_type != FDCAN_STANDARD_ID) {
        return false;
    }
    /* NMT (node 0) and SYNC are addressed to every node. */
    return (f->id == CO_CAN_ID_NMT_SERVICE) || (f->id == CO_CAN_ID_SYNC);
}

bool canopen_is_for_me(const can_frame_t *f)
{
    if (f->id_type != FDCAN_STANDARD_ID) {
        return false;
    }

    uint32_t node = (uint32_t)CAN_ID;
    uint32_t id = f->id;

    if ((id == CO_CAN_ID_NMT_SERVICE) || (id == CO_CAN_ID_SYNC)) {
        return true;
    }
    if (id == (CO_CAN_ID_SDO_CLI + node)) {
        return true;
    }
    if (id == (CO_CAN_ID_EMERGENCY + node)) {
        return true;
    }

    const uint32_t rpdo[4] = {
        OD_RAM.x1400_cob_id_used_by_rpdo.cob_id_used_by_rpdo,
        OD_RAM.x1401_cob_id_used_by_rpdo.cob_id_used_by_rpdo,
        OD_RAM.x1402_cob_id_used_by_rpdo.cob_id_used_by_rpdo,
        OD_RAM.x1403_cob_id_used_by_rpdo.cob_id_used_by_rpdo,
    };
    for (uint32_t i = 0u; i < 4u; i++) {
        if ((rpdo[i] & 0x80000000u) == 0u) {   /* bit31 = PDO invalid */
            if ((rpdo[i] & 0x7FFu) == id) {
                return true;
            }
        }
    }
    return false;
}

/* ---- protocol table ----------------------------------------------------- */

static void co_proto_init(void)
{
    canopen_init();
}

static void co_proto_rx(const can_frame_t *f, bool from_bridge)
{
    (void)from_bridge;      /* SLCAN-injected frames behave exactly like bus frames */
    canopen_rx(f);
}

static bool co_proto_is_for_me(const can_frame_t *f)
{
    return canopen_is_for_me(f);
}

static bool co_proto_is_broadcast(const can_frame_t *f)
{
    return canopen_is_broadcast(f);
}

static void co_proto_tick_25us(void)
{
    if (co != NULL) {
        canopen_driver_begin_cycle(co->CANmodule);
    }
}

static void co_proto_tick_1ms(void)
{
    canopen_tick_1ms();
}

static void co_proto_poll(void)
{
    canopen_poll();
}

const can_protocol_t can_proto_canopen = {
    .id = CAN_PROT_CANOPEN,
    .init = co_proto_init,
    .rx = co_proto_rx,
    .is_for_me = co_proto_is_for_me,
    .is_broadcast = co_proto_is_broadcast,
    .tick_25us = co_proto_tick_25us,
    .tick_1ms = co_proto_tick_1ms,
    .poll = co_proto_poll,
};
