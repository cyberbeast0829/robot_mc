/*
 * can_mit.c
 *
 * 原有 11-bit 标准帧协议（can_prot = 0，默认）。这是从
 * n32h47x_48x_it.c 的 can_tx_rx() 原样搬出来的处理体：帧格式、超时语义、
 * 特殊命令（0xFC/0xFD/0xFE/0xFF）都保持不变，只是接收缓冲换成了协议无关的
 * can_frame_t，发送走 can_send_legacy()。
 *
 * 协议规格见 can.h 的注释表。
 */

#include "can.h"
#include "can_cyberbeast.h"	/* 0x7/0x8/0x9/0xA 复用 CYBERBEAST 的限幅/状态更新 */
#include "structs.h"
#include "user_config.h"
#include "math_ops.h"

#include <string.h>

/* LEGACY 协议的所有多字节量都是小端（与 CYBERBEAST 的大端帧不同）。
 * 显式按字节组装，不依赖编译器/主机字节序。 */
static float legacy_get_f32(const uint8_t *p)
{
    uint32_t u = (uint32_t)p[0]
               | ((uint32_t)p[1] << 8)
               | ((uint32_t)p[2] << 16)
               | ((uint32_t)p[3] << 24);
    float v;
    memcpy(&v, &u, sizeof(v));
    return v;
}

static int16_t legacy_get_i16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static bool can_mit_is_for_me(const can_frame_t *f)
{
    return !f->is_remote
        && (f->id_type == FDCAN_STANDARD_ID)
        && ((f->id & 0x7Fu) == ((uint32_t)CAN_ID & 0x7Fu));
}

static void can_mit_rx(const can_frame_t *f, bool from_bridge)
{
    (void)from_bridge;

    /* 旧协议只走 11-bit 标准帧；CYBERBEAST 的扩展帧即使被同一过滤器收进来，
     * 也由协议层各自丢弃 */
    if (f->id_type != FDCAN_STANDARD_ID) { return; }
    if (f->is_remote) { return; }

    /* SLCAN 模式下硬件接受全部标准帧；这里必须自己按节点号过滤，否则别的节点
     * 的 opcode 7 帧会被当成 MOTOR_CMD。native 模式下硬件已经过滤过一次，
     * 这个比较只是一条指令。 */
    if ((f->id & 0x7Fu) != ((uint32_t)CAN_ID & 0x7Fu)) { return; }

    /* The 11-bit CAN ID is (opcode << 7) | node_id - see the table in can.h.
     * Malformed frames (wrong length, NaN floats) are ignored */
    uint32_t opcode = CAN_OPCODE(f->id);
    uint32_t dlc = f->len;
    int send_telemetry_reply = 0;
    float f_a, f_b;

    switch (opcode) {

    case CAN_OP_LEGACY:
        if (dlc == 8) {
            /* 转矩估计用 kt_eff（含 MTPA 的磁阻分量）；MTPA 关时等于 KT。
             * 12 位位域的范围仍是 I_MAX*KT*GR（pack_reply 里），那是**线上常量**，
             * 不能跟着 kt_eff 变 —— 凸极很强的电机在满力矩时这个老协议的字段会饱和，
             * 要精确读数请用 endpoint 的 telemetry.torque */
            pack_reply(&can_tx, CAN_ID, comm_encoder.angle_multiturn / GR, comm_encoder.velocity / GR,
                       controller.i_q_filt * controller.kt_eff * GR, controller.v_bus_filt);
            can_send_legacy(&can_tx);

            /* Check for special Commands: bytes 0-6 all 0xFF, command in byte 7 */
            int special = (f->data[0] & f->data[1] & f->data[2] & f->data[3]
                         & f->data[4] & f->data[5] & f->data[6]) == 0xFF;
            if (special && (f->data[7] == 0xFC)) {
                update_fsm(&state, MOTOR_CMD);
            } else if (special && (f->data[7] == 0xFD)) {
                update_fsm(&state, MENU_CMD);
            } else if (special && (f->data[7] == 0xFE)) {
                update_fsm(&state, ZERO_CMD);
            } else if (special && (f->data[7] == 0xFF)) {
                /* 旧协议的 DFU 特殊命令：不能在控制 ISR 里直接复位。
                 * 交给主循环，和 action.enter_dfu_mode / 菜单 'd' 走同一条
                 * 延迟复位路径（先关门极并把六路预驱输入拉低）。 */
                state.dfu_pending = 1;
            } else {
                unpack_cmd(f, controller.commands);           // Unpack commands
                controller.timeout = 0;                       // Reset timeout counter
            }
        } else if ((dlc == 2) && (f->data[0] == CAN_LEGACY_READ_VAR)) {
            /* Legacy single float read */
            pack_float_reply(&can_tx, f->data[1], can_read_variable(f->data[1]));
            can_send_legacy(&can_tx);
        } else if ((dlc == 3) && (f->data[0] == CAN_LEGACY_READ_VAR)) {
            /* Legacy float pair read */
            pack_float_pair_reply(&can_tx, can_read_variable(f->data[1]), can_read_variable(f->data[2]));
            can_send_legacy(&can_tx);
        }
        break;

    case CAN_OP_SET_PV:
        if ((dlc == 8) && can_unpack_two_floats(f, &f_a, &f_b)) {
            /* 软限位规则见 foc.h/foc.c 的 pos_cmd_limit()：界内钳到限位，
             * 界外放宽到当前位置（只能往界内给目标） */
            controller.p_des = pos_cmd_limit(f_a);
            controller.v_des = fast_fmaxf(fast_fminf(f_b, V_MAX), V_MIN);
            controller.timeout = 0;
            send_telemetry_reply = 1;
        }
        break;

    case CAN_OP_SET_GAINS:
        if ((dlc == 8) && can_unpack_two_floats(f, &f_a, &f_b)) {
            controller.kp = fast_fmaxf(fast_fminf(f_a, KP_MAX), KP_MIN);
            controller.kd = fast_fmaxf(fast_fminf(f_b, KD_MAX), KD_MIN);
            controller.timeout = 0;
            send_telemetry_reply = 1;
        }
        break;

    case CAN_OP_SET_TFF:
        if (dlc == 4) {
            f_a = legacy_get_f32(&f->data[0]);
            if (!isnan(f_a)) {
                controller.t_ff = fast_fmaxf(fast_fminf(f_a, TORQUE_FS), -TORQUE_FS);
                controller.timeout = 0;
                send_telemetry_reply = 1;
            }
        }
        break;

    case CAN_OP_SET_REPLY_FORMAT:
        /* Select which two variables come back in telemetry replies.
         * Stored in RAM - re-send after a power cycle.  Doesn't reset the
         * command timeout.  The reply acts as an ack, in the new format */
        if (dlc == 2) {
            can_tx.reply_var_a = f->data[0];
            can_tx.reply_var_b = f->data[1];
            send_telemetry_reply = 1;
        }
        break;

    case CAN_OP_READ_VARS:
        /* One-shot read of one or two variables.  Doesn't change the
         * configured reply format, and doesn't reset the command timeout -
         * telemetry polling shouldn't keep a stale command alive */
        if (dlc == 2) {
            pack_telemetry_reply(&can_tx, f->data[0], f->data[1]);
            can_send_legacy(&can_tx);
        } else if (dlc == 1) {
            pack_telemetry_reply(&can_tx, f->data[0], 0xFF);      // second slot reads back NaN
            can_send_legacy(&can_tx);
        }
        break;

    case CAN_OP_CONTROL:
        if (dlc == 1) {
            if (f->data[0] == CAN_CTRL_MOTOR_MODE) { update_fsm(&state, MOTOR_CMD); }
            else if (f->data[0] == CAN_CTRL_MENU_MODE) { update_fsm(&state, MENU_CMD); }
            else if (f->data[0] == CAN_CTRL_ZERO) { update_fsm(&state, ZERO_CMD); }
            else if (f->data[0] == CAN_CTRL_REBOOT) { state.reboot_pending = 1; }
            /* 恢复出厂：只置标志，flash 擦写由主循环在门极关闭时完成。
             * 门极还开着就直接忽略——主机要先发 MENU_MODE 停机。 */
            else if (f->data[0] == CAN_CTRL_RESET_CONFIG) {
                if (!controller.gate_drive_enabled) {
                    state.save_status = 0;
                    state.reset_config_pending = 1;
                }
            }
            else if (f->data[0] == CAN_CTRL_ERASE_CONFIG) {
                if (!controller.gate_drive_enabled) {
                    state.save_status = 0;
                    state.erase_config_pending = 1;
                }
            }
        }
        break;

    /* CSP / CSV / TORQUE / CURRENT：**LEGACY 全协议统一小端**，载荷与
     * CYBERBEAST 同名帧的字节布局相同但字节序不同（CYBERBEAST 是大端）。
     * 这里只把值解出来，限幅/状态更新复用 cb_apply_*_values()。应答仍按旧协议
     * 惯例回 pack_telemetry_reply()（默认 pos+vel）。 */
    case CAN_OP_POS_CONTROL:
        if (dlc == 8u) {
            float pos_deg = legacy_get_f32(&f->data[0]);
            float vel_rpm = (float)legacy_get_i16(&f->data[4]);
            float cur_a   = (float)legacy_get_i16(&f->data[6]) * 0.1f;
            if (cb_apply_pos_values(pos_deg, vel_rpm, cur_a)) {
                send_telemetry_reply = 1;
            }
        }
        break;

    case CAN_OP_VEL_CONTROL:
        if (dlc == 8u) {
            float vel_rpm = legacy_get_f32(&f->data[0]);
            float cur_a   = legacy_get_f32(&f->data[4]);
            if (cb_apply_vel_values(vel_rpm, cur_a)) {
                send_telemetry_reply = 1;
            }
        }
        break;

    case CAN_OP_TORQUE_CONTROL:
        if (dlc == 4u) {
            f_a = legacy_get_f32(&f->data[0]);
            if (!isnan(f_a)) {
                cb_apply_torque_frame(f_a * (float)GR);   /* 电机端 N·m → 输出端 */
                send_telemetry_reply = 1;
            }
        }
        break;

    case CAN_OP_CURRENT_CONTROL:
        if (dlc == 4u) {
            f_a = legacy_get_f32(&f->data[0]);
            if (!isnan(f_a)) {
                cb_apply_current_frame(f_a);              /* 电机端 A */
                send_telemetry_reply = 1;
            }
        }
        break;

    /* Unknown opcodes are ignored */
    }

    if (send_telemetry_reply) {
        pack_telemetry_reply(&can_tx, can_tx.reply_var_a, can_tx.reply_var_b);
        can_send_legacy(&can_tx);
    }
}

const can_protocol_t can_proto_legacy = {
    .id = CAN_PROT_LEGACY,
    .init = NULL,
    .rx = can_mit_rx,
    .is_for_me = can_mit_is_for_me,
    .is_broadcast = NULL,
    .tick_1ms = NULL,
    .poll = NULL,
};
