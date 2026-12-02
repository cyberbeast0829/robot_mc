/*
 * slcan.h
 *
 * USB CDC ↔ CAN 的 SLCAN 桥接（CANable 2.0 兼容命令集）。
 *
 * 设计要点见 docs/DEV.md 的“USB / CANable”一节：
 *   - 只在 config.usb_proto == SLCAN（usb_proto_active() == USB_PROTO_SLCAN）时工作；
 *   - 本节点单播帧只本地投递，广播帧本地投递 + 上总线，其他节点帧上总线；
 *   - 控制器发给 SLCAN 主机的帧只回显，不上总线（避免单节点台架没有 ACK）；
 *   - 总线 RX 和控制器 TX 回显都进同一个接收环，主循环格式化后走 CDC EP1 IN。
 */

#ifndef SLCAN_H
#define SLCAN_H

#include <stdbool.h>
#include <stdint.h>

#include "can.h"
#include "slcan_codec.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 复位桥接状态（USB 复位 / 上电）。关闭通道、清空环和注入队列，不清计数器。 */
void slcan_reset(void);

/* 上电初始化：复位状态并清零计数器。 */
void slcan_init(void);

/* USB CDC OUT（EP3）收到一个字节，ISR 里只入环形缓冲。 */
void slcan_usb_rx_byte(uint8_t b);

/* 总线 RX（40 kHz ISR）：通道打开时把原始帧压入接收环。 */
void slcan_on_bus_rx(const can_frame_t *f);

/* 控制器 TX（can_send_frame 的钩子）：
 *   - 返回 true = 这一帧是发给 SLCAN 主机的，已经写进回显环，不要上总线；
 *   - 返回 false = 允许上总线；调用者在发送成功后再调 slcan_tx_echo()。
 */
bool slcan_tx_intercept(uint32_t id, uint32_t id_type, bool remote, bool fd, bool brs,
                        const uint8_t *data, uint8_t len);

/* 控制器 TX 上总线成功后回显给 SLCAN 主机。 */
void slcan_tx_echo(uint32_t id, uint32_t id_type, bool remote, bool fd, bool brs,
                   const uint8_t *data, uint8_t len);

/* 40 kHz ISR：取出一个“SLCAN 主机发往本节点”的帧。 */
bool slcan_take_injected(can_frame_t *f);

/* 40 kHz ISR：标记当前 can_proto_rx() 是 SLCAN 本地注入（legacy 应答判定用）。 */
void slcan_set_injecting_legacy(bool on);

/* 主循环：解析 USB 字节、执行命令、格式化接收环并发送。 */
void slcan_poll(void);

/* 只读状态/计数器（endpoint getter）。 */
int32_t  slcan_state(void);
int32_t  slcan_host_id(void);
uint32_t slcan_rx_frames(void);
uint32_t slcan_tx_frames(void);
uint32_t slcan_dropped(void);
uint32_t slcan_baud_reject(void);

#ifdef __cplusplus
}
#endif

#endif /* SLCAN_H */
