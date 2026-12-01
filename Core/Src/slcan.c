/*
 * slcan.c
 *
 * SLCAN（CANable 2.0）↔ CAN 桥接。
 *
 * 上下文：
 *   - slcan_usb_rx_byte() / slcan_on_bus_rx() / slcan_tx_* / slcan_take_injected()
 *     在中断上下文运行；只做环形缓冲的搬运。
 *   - slcan_poll() 在主循环运行：解析命令、格式化接收帧、发送 USB。
 *
 * 安全语义：
 *   - 本节点单播帧只本地投递（can_proto_rx），不上总线；
 *   - 本节点广播帧本地投递 + 上总线；
 *   - 其他节点帧上总线；
 *   - 控制器发给 SLCAN 主机的 TX 只回显、不上总线（通道打开且已从主机帧学到
 *     Source 时）；关闭通道后心跳回到总线，单节点没有 ACK 会累积 TEC。
 */

#include <stdio.h>
#include <string.h>

#include "slcan.h"
#include "slcan_codec.h"
#include "can.h"
#include "can_cyberbeast.h"
#include "user_config.h"
#include "main.h"
#include "usb.h"
#include "usb_conf.h"
#include "usb_pwr.h"

#define SLCAN_RX_RING_SIZE      32u
#define SLCAN_INJECT_RING_SIZE  8u
#define SLCAN_USB_RX_RING_SIZE  256u
#define SLCAN_TX_RING_SIZE      2048u
#define SLCAN_TX_CHUNK          63u

#define SLCAN_RX_MASK           (SLCAN_RX_RING_SIZE - 1u)
#define SLCAN_INJECT_MASK       (SLCAN_INJECT_RING_SIZE - 1u)
#define SLCAN_USB_RX_MASK       (SLCAN_USB_RX_RING_SIZE - 1u)
#define SLCAN_TX_MASK           (SLCAN_TX_RING_SIZE - 1u)

typedef char slcan_ring_size_check[(SLCAN_RX_RING_SIZE & SLCAN_RX_MASK) == 0u ? 1 : -1];
typedef char slcan_inject_size_check[(SLCAN_INJECT_RING_SIZE & SLCAN_INJECT_MASK) == 0u ? 1 : -1];
typedef char slcan_usb_rx_size_check[(SLCAN_USB_RX_RING_SIZE & SLCAN_USB_RX_MASK) == 0u ? 1 : -1];
typedef char slcan_tx_size_check[(SLCAN_TX_RING_SIZE & SLCAN_TX_MASK) == 0u ? 1 : -1];

extern volatile bool packet_sent;	/* usb_endp.c: EP1 IN 完成中断置位 */

static slcan_frame_t rx_ring[SLCAN_RX_RING_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;

static can_frame_t inject_ring[SLCAN_INJECT_RING_SIZE];
static volatile uint16_t inject_head;
static volatile uint16_t inject_tail;

static uint8_t usb_rx_ring[SLCAN_USB_RX_RING_SIZE];
static volatile uint16_t usb_rx_head;
static volatile uint16_t usb_rx_tail;

static uint8_t tx_ring[SLCAN_TX_RING_SIZE];
static uint16_t tx_head;
static uint16_t tx_tail;

static char line_buf[SLCAN_LINE_MAX];
static uint16_t line_len;
static bool line_overflow;

static volatile bool s_open;
static volatile bool s_listen;
static bool s_mode_listen;		/* M1 是“下一次 O 用监听模式” */
static uint8_t s_req_nominal;
static bool s_req_nominal_set;
static uint8_t s_req_data;
static bool s_req_data_set;

static volatile uint8_t s_host_id;
static volatile bool s_injecting_legacy;

static volatile uint32_t c_rx_frames;
static volatile uint32_t c_tx_frames;
static volatile uint32_t c_dropped;
static volatile uint32_t c_baud_reject;

/* ---- 环形缓冲 ---------------------------------------------------------- */

static bool rx_push(const slcan_frame_t *f)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	uint16_t next = (uint16_t)((rx_head + 1u) & SLCAN_RX_MASK);
	bool ok = (next != rx_tail);
	if (ok) {
		rx_ring[rx_head] = *f;
		rx_head = next;
	}
	__set_PRIMASK(primask);
	if (!ok) {
		c_dropped++;
	}
	return ok;
}

static bool rx_pop(slcan_frame_t *f)
{
	if (rx_tail == rx_head) {
		return false;
	}
	*f = rx_ring[rx_tail];
	rx_tail = (uint16_t)((rx_tail + 1u) & SLCAN_RX_MASK);
	return true;
}

static void usb_rx_push(uint8_t b)
{
	uint16_t next = (uint16_t)((usb_rx_head + 1u) & SLCAN_USB_RX_MASK);
	if (next == usb_rx_tail) {
		c_dropped++;
		return;
	}
	usb_rx_ring[usb_rx_head] = b;
	usb_rx_head = next;
}

static bool usb_rx_pop(uint8_t *b)
{
	if (usb_rx_tail == usb_rx_head) {
		return false;
	}
	*b = usb_rx_ring[usb_rx_tail];
	usb_rx_tail = (uint16_t)((usb_rx_tail + 1u) & SLCAN_USB_RX_MASK);
	return true;
}

static bool inject_push(const can_frame_t *f)
{
	uint16_t next = (uint16_t)((inject_head + 1u) & SLCAN_INJECT_MASK);
	if (next == inject_tail) {
		c_dropped++;
		return false;
	}
	inject_ring[inject_head] = *f;
	__asm volatile ("" ::: "memory");
	inject_head = next;
	return true;
}

static bool inject_pop(can_frame_t *f)
{
	if (inject_tail == inject_head) {
		return false;
	}
	*f = inject_ring[inject_tail];
	__asm volatile ("" ::: "memory");
	inject_tail = (uint16_t)((inject_tail + 1u) & SLCAN_INJECT_MASK);
	return true;
}

static uint16_t tx_count(void)
{
	return (uint16_t)((tx_head + SLCAN_TX_RING_SIZE - tx_tail) & SLCAN_TX_MASK);
}

static uint16_t tx_space(void)
{
	return (uint16_t)(SLCAN_TX_RING_SIZE - 1u - tx_count());
}

static bool tx_push(const uint8_t *data, uint16_t len)
{
	/* tx_ring 的应答生产者目前都在主循环（O/C/S、V/E、BEL）；这里仍关中断，
	 * 是为了和 USB reset 路径的 tx_clear() 以及未来可能的 ISR 生产者保持互斥。 */
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	bool ok = (len <= tx_space());
	if (ok) {
		for (uint16_t i = 0; i < len; i++) {
			tx_ring[tx_head] = data[i];
			tx_head = (uint16_t)((tx_head + 1u) & SLCAN_TX_MASK);
		}
	}
	__set_PRIMASK(primask);
	return ok;
}

static void tx_clear(void)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	tx_tail = tx_head;
	__set_PRIMASK(primask);
}

static void rx_clear(void)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	rx_tail = rx_head;
	inject_tail = inject_head;
	__set_PRIMASK(primask);
}

/* ---- 通道/命令状态 ------------------------------------------------------ */

void slcan_reset(void)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	rx_head = rx_tail = 0;
	inject_head = inject_tail = 0;
	usb_rx_head = usb_rx_tail = 0;
	tx_head = tx_tail = 0;
	line_len = 0;
	line_overflow = false;
	s_open = false;
	s_listen = false;
	s_mode_listen = false;
	s_host_id = 0;
	s_injecting_legacy = false;
	s_req_nominal = 0;
	s_req_nominal_set = false;
	s_req_data = 0;
	s_req_data_set = false;
	packet_sent = true;		/* 允许 slcan_poll 发第一包 */
	cb_forget_bus_master();
	__set_PRIMASK(primask);
}

void slcan_init(void)
{
	slcan_reset();
	c_rx_frames = 0;
	c_tx_frames = 0;
	c_dropped = 0;
	c_baud_reject = 0;
}

int32_t slcan_state(void)
{
	if ((usb_proto_active() != USB_PROTO_SLCAN) || !s_open) {
		return 0;
	}
	return s_listen ? 2 : 1;
}

int32_t slcan_host_id(void)
{
	return (int32_t)s_host_id;
}

uint32_t slcan_rx_frames(void)   { return c_rx_frames; }
uint32_t slcan_tx_frames(void)   { return c_tx_frames; }
uint32_t slcan_dropped(void)     { return c_dropped; }
uint32_t slcan_baud_reject(void) { return c_baud_reject; }

static uint32_t nominal_baud(uint8_t code)
{
	static const uint32_t table[10] = {
		10000u, 20000u, 50000u, 100000u, 125000u,
		250000u, 500000u, 750000u, 1000000u, 83333u
	};
	return (code < 10u) ? table[code] : 0u;
}

static bool baud_matches(void)
{
	if (can_is_fd()) {
		if (s_req_nominal_set && (nominal_baud(s_req_nominal) != CAN_FD_NOMINAL_BAUD)) {
			return false;
		}
		if (s_req_data_set && (s_req_data != 0u)) {
			uint32_t data_baud;
			switch (s_req_data) {
			case 2: data_baud = 2000000u; break;
			case 5: data_baud = 5000000u; break;
			default: return false;
			}
			if (data_baud != can_active_baud()) {
				return false;
			}
		}
	}
	else {
		if (s_req_nominal_set && (nominal_baud(s_req_nominal) != can_active_baud())) {
			return false;
		}
		/* Classic 帧没有数据域，Y 命令（FD 数据速率）对实际链路没有意义。
		 * 有些上位机（电机精灵等）不管是不是 FD 都会先发 Y2/Y5；把它当成
		 * 错误会让 O 直接 BEL，而 canable2-fw 是忽略的。这里同样忽略。 */
	}
	return true;
}

static void send_bell(void)
{
	static const uint8_t bell = 0x07u;
	if (!tx_push(&bell, 1u)) {
		c_dropped++;
	}
}

static void send_cr(void)
{
	static const uint8_t cr = '\r';
	if (!tx_push(&cr, 1u)) {
		c_dropped++;
	}
}

static void channel_open(bool listen)
{
	if (s_open) {
		s_listen = listen;
		return;
	}
	if (!baud_matches()) {
		c_baud_reject++;
		send_bell();
		return;
	}
	rx_clear();
	tx_clear();
	line_len = 0;
	line_overflow = false;
	s_host_id = 0;
	s_injecting_legacy = false;
	s_listen = listen;
	s_open = true;
}

static void channel_close(void)
{
	s_open = false;
	s_listen = false;
	s_host_id = 0;
	s_injecting_legacy = false;
	/* 新会话要重新走 S/Y：否则上一次工具留下的 Y2/Y5 会让下一次 O 一直 BEL
	 * （rmc 只发 S8，不重发 Y）。 */
	s_req_nominal = 0;
	s_req_nominal_set = false;
	s_req_data = 0;
	s_req_data_set = false;
	/* 主机走了：在再次看到总线主站之前，控制器 TX 只回显/丢弃，
	 * 不再往可能已经没有 ACK 节点的总线上发心跳。 */
	cb_forget_bus_master();
	rx_clear();
	tx_clear();
}

/* ---- ISR 入口 ---------------------------------------------------------- */

void slcan_usb_rx_byte(uint8_t b)
{
	if (usb_proto_active() != USB_PROTO_SLCAN) {
		return;
	}
	usb_rx_push(b);
}

void slcan_on_bus_rx(const can_frame_t *f)
{
	if ((usb_proto_active() != USB_PROTO_SLCAN) || !s_open) {
		return;
	}
	slcan_frame_t sf;
	sf.id = f->id;
	sf.id_type = (f->id_type == FDCAN_EXTENDED_ID) ? SLCAN_ID_EXT : SLCAN_ID_STD;
	sf.is_remote = f->is_remote;
	sf.is_fd = f->is_fd;
	sf.is_brs = f->is_brs;
	sf.len = (f->len > SLCAN_MAX_DATA) ? SLCAN_MAX_DATA : f->len;
	if (!sf.is_remote) {
		memcpy(sf.data, f->data, sf.len);
	}
	if (rx_push(&sf)) {
		c_rx_frames++;
	}
}

bool slcan_tx_intercept(uint32_t id, uint32_t id_type, bool remote, bool fd, bool brs,
                        const uint8_t *data, uint8_t len)
{
	if (usb_proto_active() != USB_PROTO_SLCAN) {
		return false;
	}

	/* 没有在总线上见过真主站：控制器 TX 只属于 USB 主机。通道开着就回显，
	 * 关着就丢弃 —— 绝不发到一个没人 ACK 的单节点总线（否则心跳很快把 TEC
	 * 顶到 bus-off，外部 CANable 再打开也收不到应答）。 */
	if ((can_active_prot() == CAN_PROT_CYBERBEAST) && !cb_bus_master_seen()) {
		if (s_open) {
			slcan_tx_echo(id, id_type, remote, fd, brs, data, len);
		}
		return true;
	}

	if (!s_open) {
		return false;
	}

	bool host_dest = false;
	if ((id_type == FDCAN_EXTENDED_ID) && (can_active_prot() == CAN_PROT_CYBERBEAST)
	    && (s_host_id != 0u)) {
		host_dest = (cb_id_dest(id) == s_host_id);
	}
	else if ((id_type == FDCAN_STANDARD_ID) && (can_active_prot() == CAN_PROT_LEGACY)
	         && s_injecting_legacy) {
		/* 旧协议没有源地址，can_mit_rx() 处理注入帧时产生的所有应答都属于
		 * 这个 SLCAN 主机。不能只认 ID == CAN_MASTER：telemetry 应答用的是
		 * (0xF<<7)|CAN_ID，漏掉它就会在单节点总线上无人 ACK → bus-off。 */
		host_dest = true;
	}

	if (!host_dest) {
		return false;
	}
	slcan_tx_echo(id, id_type, remote, fd, brs, data, len);
	return true;
}

void slcan_tx_echo(uint32_t id, uint32_t id_type, bool remote, bool fd, bool brs,
                   const uint8_t *data, uint8_t len)
{
	if ((usb_proto_active() != USB_PROTO_SLCAN) || !s_open) {
		return;
	}
	if (len > SLCAN_MAX_DATA) {
		len = SLCAN_MAX_DATA;
	}
	slcan_frame_t sf;
	sf.id = id;
	sf.id_type = (id_type == FDCAN_EXTENDED_ID) ? SLCAN_ID_EXT : SLCAN_ID_STD;
	sf.is_remote = remote ? 1u : 0u;
	sf.is_fd = fd ? 1u : 0u;
	sf.is_brs = brs ? 1u : 0u;
	uint8_t out_len = len;
	if (fd) {
		int padded = slcan_pad_len(len);
		if (padded < 0) {
			c_dropped++;
			return;
		}
		out_len = (uint8_t)padded;
	}
	sf.len = out_len;
	memset(sf.data, 0, sizeof(sf.data));
	if (!remote && (data != NULL)) {
		memcpy(sf.data, data, len);
	}
	if (rx_push(&sf)) {
		c_rx_frames++;
	}
}

bool slcan_take_injected(can_frame_t *f)
{
	if ((usb_proto_active() != USB_PROTO_SLCAN) || !s_open) {
		return false;
	}
	return inject_pop(f);
}

void slcan_set_injecting_legacy(bool on)
{
	s_injecting_legacy = on;
}

/* ---- 主机发来的帧 ------------------------------------------------------ */

static void handle_tx_frame(const slcan_frame_t *sf)
{
	if (!s_open || s_listen) {
		c_dropped++;
		return;
	}
	if (sf->is_fd && !can_is_fd()) {
		c_dropped++;
		return;
	}
	if (!sf->is_fd && (sf->len > 8u)) {
		c_dropped++;
		return;
	}

	can_frame_t f;
	memset(&f, 0, sizeof(f));
	f.id = sf->id;
	f.id_type = (sf->id_type == SLCAN_ID_EXT) ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
	f.len = sf->len;
	f.is_remote = sf->is_remote;
	f.is_fd = sf->is_fd;
	f.is_brs = sf->is_brs;
	if (!sf->is_remote) {
		memcpy(f.data, sf->data, sf->len);
	}

	/* CYBERBEAST 的 Source 是广播/应答目的地；从主机的任何帧里学会它，
	 * 后面控制器回给这个 Source 的帧就只回显、不上总线。 */
	if ((can_active_prot() == CAN_PROT_CYBERBEAST) && (f.id_type == FDCAN_EXTENDED_ID)) {
		uint8_t src = cb_id_source(f.id);
		if (src != 0u) {
			s_host_id = src;
		}
	}

	bool local = can_proto_is_for_me(&f);
	bool broadcast = can_proto_is_broadcast(&f);

	if (local) {
		if (!inject_push(&f)) {
			return;		/* inject_push 已经计数 */
		}
		c_tx_frames++;
		if (!broadcast) {
			return;		/* 本节点单播：只本地投递 */
		}
	}

	/* 其他节点 / 广播需要上总线。给控制器的应答/心跳留出 TX FIFO 余量。 */
	if (FDCAN_GetTxFifoFreeLevel(FDCAN2) <= 2u) {
		c_dropped++;
		return;
	}
	if (!can_send_frame_ex(f.id, f.id_type, f.is_remote, f.is_fd, f.is_brs, f.data, f.len)) {
		c_dropped++;
		return;
	}
	if (!local) {
		c_tx_frames++;
	}
}

/* ---- 主循环 ------------------------------------------------------------ */

static void exec_line(void)
{
	slcan_frame_t sf;
	uint8_t arg = 0;
	slcan_cmd_t cmd = slcan_decode(line_buf, line_len, &sf, &arg);
	line_len = 0;

	switch (cmd) {
	case SLCAN_CMD_TX:
		handle_tx_frame(&sf);
		break;
	case SLCAN_CMD_OPEN:
		channel_open(s_mode_listen);
		if (s_open) {
			send_cr();
		}
		break;
	case SLCAN_CMD_LISTEN:
		channel_open(true);
		if (s_open) {
			send_cr();
		}
		break;
	case SLCAN_CMD_CLOSE:
		channel_close();
		send_cr();
		break;
	case SLCAN_CMD_SET_NOMINAL:
		if (arg < 10u) {
			s_req_nominal = arg;
			s_req_nominal_set = true;
			if (s_open && !baud_matches()) {
				c_baud_reject++;
				channel_close();
				send_bell();
			}
			else {
				send_cr();
			}
		}
		else {
			send_bell();
		}
		break;
	case SLCAN_CMD_SET_DATA:
		if ((arg == 0u) || (arg == 2u) || (arg == 5u)) {
			s_req_data = arg;
			s_req_data_set = true;
			if (s_open && !baud_matches()) {
				c_baud_reject++;
				channel_close();
				send_bell();
			}
			else {
				send_cr();
			}
		}
		else {
			send_bell();
		}
		break;
	case SLCAN_CMD_MODE:
		s_mode_listen = (arg != 0u);
		if (s_open) {
			s_listen = s_mode_listen;
		}
		send_cr();
		break;
	case SLCAN_CMD_AUTO_RETX:
		/* 自动重发是 FDCAN 的全局配置（CCCR.DAR），运行期不能逐帧改；
		 * 默认就是开，A1 是空操作，A0 也忽略。 */
		send_cr();
		break;
	case SLCAN_CMD_VERSION: {
		char v[32];
		int n = snprintf(v, sizeof(v), "V%u.%u.%u\r",
		                 (unsigned)FW_VERSION_MAJOR, (unsigned)FW_VERSION_MINOR,
		                 (unsigned)FW_VERSION_REVISION);
		if ((n > 0) && !tx_push((const uint8_t *)v, (uint16_t)n)) {
			c_dropped++;
		}
		break;
	}
	case SLCAN_CMD_ERROR: {
		char e[24];
		uint32_t err = (FDCAN2->ECR & 0xFFFFu) | ((FDCAN2->PSR & 0x7u) << 16);
		int n = snprintf(e, sizeof(e), "E%08lX\r", (unsigned long)err);
		if ((n > 0) && !tx_push((const uint8_t *)e, (uint16_t)n)) {
			c_dropped++;
		}
		break;
	}
	case SLCAN_CMD_NONE:
		break;
	case SLCAN_CMD_BAD:
	default:
		c_dropped++;
		break;
	}
}

void slcan_poll(void)
{
	if (usb_proto_active() != USB_PROTO_SLCAN) {
		return;
	}

	/* 1. 主机 → 命令行。限制每次主循环处理的行数，避免大量输入挤占 FOC。 */
	uint8_t lines = 0;
	uint8_t b;
	while ((lines < 16u) && usb_rx_pop(&b)) {
		if ((b == '\r') || (b == '\n')) {
			if (line_overflow) {
				line_overflow = false;
				line_len = 0;
				c_dropped++;
			}
			else if (line_len > 0u) {
				exec_line();
				lines++;
			}
			continue;
		}
		if ((b < 0x20u) || (b > 0x7Eu)) {
			continue;
		}
		if (line_len < (uint16_t)(sizeof(line_buf) - 1u)) {
			line_buf[line_len++] = (char)b;
		}
		else {
			line_overflow = true;
		}
	}

	/* 2. 接收环 → ASCII 发送环。一帧一帧编码，环满就留到下一次。 */
	uint8_t frames = 0;
	slcan_frame_t sf;
	while ((frames < 32u) && rx_pop(&sf)) {
		char out[SLCAN_LINE_MAX + 1];
		size_t n = slcan_encode(&sf, out, sizeof(out));
		if ((n == 0u) || !tx_push((const uint8_t *)out, (uint16_t)n)) {
			c_dropped++;
			break;
		}
		frames++;
	}

	/* 3. USB CDC IN：一次只挂一个包，EP1 IN 完成中断把 packet_sent 置回 1。 */
	if (bDeviceState != CONFIGURED) {
		tx_clear();
		packet_sent = true;
		return;
	}
	if (packet_sent && (tx_tail != tx_head)) {
		uint16_t n = tx_count();
		uint16_t contig = (uint16_t)(SLCAN_TX_RING_SIZE - tx_tail);
		if (n > contig) {
			n = contig;
		}
		if (n > SLCAN_TX_CHUNK) {
			n = SLCAN_TX_CHUNK;
		}
		packet_sent = false;
		USB_Send_DATA(&tx_ring[tx_tail], (uint8_t)n, ENDP1);
		tx_tail = (uint16_t)((tx_tail + n) & SLCAN_TX_MASK);
	}
}
