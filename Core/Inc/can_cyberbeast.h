/*
 * can_cyberbeast.h
 *
 * CYBERBEAST 协议（29-bit 扩展帧，兼容 Classic CAN 2.0 与 CAN FD）。
 * 协议细节见 docs/DEV.md 的 CAN 章节与 ODrive 仓库的
 * docs/cyberbeast-protocol.md。这里是设备侧的裁剪实现：单轴、无 CSP/CSV。
 */

#ifndef CAN_CYBERBEAST_H
#define CAN_CYBERBEAST_H

#include "can.h"

/* 29-bit ID 的 Dest / Source 字段（SLCAN 桥接判定“回给主机”用）。
 * 位定义在 can_cyberbeast.c 的 cb_make_id()，这里只暴露只读提取函数。 */
uint8_t cb_id_dest(uint32_t id);
uint8_t cb_id_source(uint32_t id);

/* SLCAN 桥接用它判断总线上是否真的有一个主站：没有主站时控制器 TX 只回显，
 * 不上总线（单节点台架不会因为心跳没人 ACK 而 bus-off）。 */
bool cb_bus_master_seen(void);
void cb_forget_bus_master(void);

/* 控制帧的“纯应用”部分（解码 + 限幅 + 写 controller），供 CYBERBEAST 与
 * 旧 11-bit 协议的 0x7/0x8/0x9/0xA 共用。返回 false 表示帧长度/NaN 不合法，
 * 调用方不要置 cb_mode / 不要回应答。 */
/* 已经解码好的值（与线上字节序无关），供 CYBERBEAST 与 LEGACY 小端帧复用
 * 同一套限幅/状态更新。 */
bool cb_apply_pos_values(float pos_deg, float vel_rpm, float cur_a);
bool cb_apply_vel_values(float vel_rpm, float cur_a);
void cb_apply_torque_frame(float tau_out);		// 输出端 N·m
void cb_apply_current_frame(float amps_motor);	// 电机端 A

#endif /* CAN_CYBERBEAST_H */
