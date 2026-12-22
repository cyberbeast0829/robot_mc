/*
 * canopen_app.c
 *
 * Object-dictionary application layer (see canopen_app.h).
 *
 * 0x1010 / 0x1011 take the standard 32-bit signatures and are mapped onto the
 * firmware's own persistence:
 *   0x65766173 ("save") -> state.save_pending       (run_fsm_slow writes flash
 *                                                    once the gate drive is off)
 *   0x64616F6C ("load") -> state.reset_config_pending
 * 0x2010:00 is the vendor "delete the config pages" command (a VAR):
 *   0x53415245 ("ERAS") -> state.erase_config_pending (erase both pages + reboot)
 * 0x2011:00 is the vendor "run calibration" command (a VAR):
 *   0x494C4143 ("CALI") -> CALIBRATION_MODE (progress readable at 0x2012)
 * The value itself is still stored in the OD array (OD_writeOriginal), so a
 * master can read back what it wrote.
 */

#include "canopen_app.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "OD.h"
#include "can.h"
#include "foc.h"
#include "fsm.h"
#include "main.h"
#include "structs.h"
#include "user_config.h"

#define OD_SIGNATURE_SAVE   0x65766173u   /* "save" */
#define OD_SIGNATURE_LOAD   0x64616F6Cu   /* "load" */
#define OD_SIGNATURE_ERASE  0x53415245u   /* "ERAS" */
#define OD_SIGNATURE_CALIB  0x494C4143u   /* "CALI" */

static ODR_t od_write_save(OD_stream_t *stream, const void *buf, OD_size_t count,
                           OD_size_t *countWritten)
{
    ODR_t ret = OD_writeOriginal(stream, buf, count, countWritten);
    if ((ret != ODR_OK) || (count < 4u)) {
        return ret;
    }

    uint32_t signature;
    memcpy(&signature, buf, sizeof(signature));
    if (signature == OD_SIGNATURE_SAVE) {
        state.save_pending = 1;
    }
    return ret;
}

static ODR_t od_write_restore(OD_stream_t *stream, const void *buf, OD_size_t count,
                              OD_size_t *countWritten)
{
    ODR_t ret = OD_writeOriginal(stream, buf, count, countWritten);
    if ((ret != ODR_OK) || (count < 4u)) {
        return ret;
    }

    uint32_t signature;
    memcpy(&signature, buf, sizeof(signature));
    if (signature == OD_SIGNATURE_LOAD) {
        /* Restores defaults, saves and reboots (same as action.reset_config):
         * node id / bit rate only take effect on the next power-up. */
        state.reset_config_pending = 1;
    }
    return ret;
}

static ODR_t od_write_erase_config(OD_stream_t *stream, const void *buf, OD_size_t count,
                                   OD_size_t *countWritten)
{
    ODR_t ret = OD_writeOriginal(stream, buf, count, countWritten);
    if ((ret != ODR_OK) || (count < 4u)) {
        return ret;
    }

    uint32_t signature;
    memcpy(&signature, buf, sizeof(signature));
    if (signature == OD_SIGNATURE_ERASE) {
        /* 删除配置区（擦两页 + 重启）。门极开着时忽略：主站要先走 CiA 402
         * 失能流程，flash 擦写只在 run_fsm_slow() 里、门极关闭时执行。 */
        if (!controller.gate_drive_enabled) {
            state.save_status = 0;
            state.erase_config_pending = 1;
        }
    }
    return ret;
}

static ODR_t od_write_calibrate(OD_stream_t *stream, const void *buf, OD_size_t count,
                                OD_size_t *countWritten)
{
    ODR_t ret = OD_writeOriginal(stream, buf, count, countWritten);
    if ((ret != ODR_OK) || (count < 4u)) {
        return ret;
    }

    uint32_t signature;
    memcpy(&signature, buf, sizeof(signature));
    if (signature == OD_SIGNATURE_CALIB) {
        /* 进标定要求门极已关且停在菜单态（CiA 402 未使能）——和 endpoint 的
         * action.calibrate 同一前置条件。在线标定期间门极是开的，所以重复写
         * 会被这里挡掉，不会重入。 */
        if (!controller.gate_drive_enabled && (state.state == MENU_MODE)) {
            request_fsm_state(&state, CALIBRATION_MODE);
        }
    }
    return ret;
}

/* 0x2008 exposes the current loop together with the outer-loop gains.  The
 * derived current-loop gains live in `controller` (not in OD_RAM), so serve
 * them from here.  Writing the bandwidth clamps it like the endpoint setter
 * and retunes immediately; k/ki are read-only according to the OD access. */
static ODR_t od_read_loop_gains(OD_stream_t *stream, void *buf, OD_size_t count,
                                OD_size_t *countRead)
{
    float v;

    switch (stream->subIndex) {
    case 2u: v = controller.k_d; break;
    case 3u: v = controller.k_q; break;
    case 4u: v = controller.ki_d; break;
    case 5u: v = controller.ki_q; break;
    default:
        return OD_readOriginal(stream, buf, count, countRead);
    }
    if (count < sizeof(v)) {
        return ODR_TYPE_MISMATCH;
    }
    memcpy(buf, &v, sizeof(v));
    *countRead = sizeof(v);
    return ODR_OK;
}

static ODR_t od_write_loop_gains(OD_stream_t *stream, const void *buf, OD_size_t count,
                                 OD_size_t *countWritten)
{
    if (stream->subIndex == 1u) {
        float v;

        if (count != sizeof(v)) {
            return ODR_TYPE_MISMATCH;
        }
        memcpy(&v, buf, sizeof(v));
        if (!isfinite(v)) {
            return ODR_INVALID_VALUE;
        }
        if (v < 100.0f) { v = 100.0f; }
        if (v > 4000.0f) { v = 4000.0f; }
        I_BW = v;
        current_loop_retune(&controller);
        *countWritten = sizeof(v);
        return ODR_OK;
    }
    if ((stream->subIndex >= 2u) && (stream->subIndex <= 5u)) {
        return ODR_UNSUPP_ACCESS;
    }
    return OD_writeOriginal(stream, buf, count, countWritten);
}

static OD_extension_t od_ext_loop_gains;

void canopen_app_init(void)
{
    /* Identity: the chip UID's low 32 bits keep 0x1018 stable across reboots. */
    OD_RAM.x1018_vendor_id.serial_number = (uint32_t)board_serial_number();

    /* Software version string follows main.h instead of the OD default. */
    (void)snprintf(OD_RAM.x100A_manufacturer_sw_version,
                   sizeof(OD_RAM.x100A_manufacturer_sw_version),
                   "%u.%u.%u", (unsigned)FW_VERSION_MAJOR, (unsigned)FW_VERSION_MINOR,
                   (unsigned)FW_VERSION_REVISION);

    /* User units: one output-shaft revolution = CANOPEN_POS_UNITS increments.
     * 0x6091 stays 1:1 because the gear ratio is folded into the unit. */
    OD_RAM.x608F_encoder_increments.encoder_increments = (uint32_t)CANOPEN_POS_UNITS;
    OD_RAM.x608F_encoder_increments.motor_revolutions = 1u;

    /* Rated values used by the per-mille torque/current objects. */
    float rated_torque = CANOPEN_RATED_TORQUE;
    if (!(rated_torque > 0.0f)) {
        rated_torque = TORQUE_FS;
    }
    if (rated_torque > 0.0f) {
        OD_RAM.x6076_motor_rated_torque = (uint32_t)(rated_torque * 1000.0f);
    }
    OD_RAM.x6075_motor_rated_current = (uint32_t)(I_MAX * 1000.0f);

    /* Communication parameters are informational: they report what the
     * peripheral was configured with at boot. */
    OD_RAM.x200E_node_id.node_id = (uint8_t)CAN_ID;
    OD_RAM.x200E_node_id.baud_rate = can_active_baud();

    /* Write callbacks; reads keep the original behaviour so a master can read
     * back the stored signature. */
    OD_ext_H1010.object = NULL;
    OD_ext_H1010.read = OD_readOriginal;
    OD_ext_H1010.write = od_write_save;
    (void)OD_extension_init(OD_ENTRY_H1010, &OD_ext_H1010);

    OD_ext_H1011.object = NULL;
    OD_ext_H1011.read = OD_readOriginal;
    OD_ext_H1011.write = od_write_restore;
    (void)OD_extension_init(OD_ENTRY_H1011, &OD_ext_H1011);

    OD_ext_H2010.object = NULL;
    OD_ext_H2010.read = OD_readOriginal;
    OD_ext_H2010.write = od_write_erase_config;
    (void)OD_extension_init(OD_ENTRY_H2010, &OD_ext_H2010);

    OD_ext_H2011.object = NULL;
    OD_ext_H2011.read = OD_readOriginal;
    OD_ext_H2011.write = od_write_calibrate;
    (void)OD_extension_init(OD_ENTRY_H2011, &OD_ext_H2011);

    od_ext_loop_gains.object = NULL;
    od_ext_loop_gains.read = od_read_loop_gains;
    od_ext_loop_gains.write = od_write_loop_gains;
    (void)OD_extension_init(OD_ENTRY_H2008, &od_ext_loop_gains);
}
