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

#endif /* CAN_CYBERBEAST_H */
