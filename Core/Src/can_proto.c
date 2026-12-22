/*
 * can_proto.c
 *
 * CAN 协议分发。can_prot（config.can_prot）在开机时选定一张协议表；
 * 新协议只需增加一个 can_protocol_t 并在这里注册，不动硬件层。
 *
 * 调用位置：
 *   can_proto_init()  上电、硬件就绪之后（main.c）
 *   can_proto_rx()    40 kHz 控制中断，每个收到的帧一次
 *   can_proto_tick()  40 kHz 控制中断，内部产生 1 ms 时基（心跳/超时）
 *   can_proto_poll()  主循环（描述符流式发送这类慢活）
 */

#include "can.h"
#include "structs.h"

static const can_protocol_t *can_active_table = &can_proto_legacy;
static uint32_t can_tick_25us;

void can_proto_init(void)
{
    switch (can_active_prot()) {
    case CAN_PROT_CANOPEN:
        can_active_table = &can_proto_canopen;
        break;
    case CAN_PROT_CYBERBEAST:
        can_active_table = &can_proto_cyberbeast;
        break;
    default:
        can_active_table = &can_proto_legacy;
        break;
    }

    can_tick_25us = 0;
    if (can_active_table->init) { can_active_table->init(); }
}

void can_proto_rx(const can_frame_t *f, bool from_bridge)
{
    if (can_active_table->rx) { can_active_table->rx(f, from_bridge); }
}

bool can_proto_is_for_me(const can_frame_t *f)
{
    return can_active_table->is_for_me ? can_active_table->is_for_me(f) : false;
}

bool can_proto_is_broadcast(const can_frame_t *f)
{
    return can_active_table->is_broadcast ? can_active_table->is_broadcast(f) : false;
}

void can_proto_tick(void)
{
    /* 每个控制周期都跑（协议自己决定要不要干活）；CANopen 用它重置发送预算 */
    if (can_active_table->tick_25us) { can_active_table->tick_25us(); }

    /* 控制中断是精确的 25 us，40 次就是 1 ms */
    if (++can_tick_25us >= 40u) {
        can_tick_25us = 0;
        if (can_active_table->tick_1ms) { can_active_table->tick_1ms(); }
    }
}

void can_proto_poll(void)
{
    if (can_active_table->poll) { can_active_table->poll(); }
}
