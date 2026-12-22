/**
  ******************************************************************************
  * @file    can.c
  * @brief   This file provides code for the configuration
  *          of the CAN instances.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2021 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "can.h"

/* USER CODE BEGIN 0 */
#include <string.h>
#include "hw_config.h"
#include "user_config.h"
#include "math_ops.h"
#include "structs.h"
#include "slcan.h"
/* USER CODE END 0 */

uint32_t FDCAN_ram[512]; // 消息缓冲 RAM（512 words = 2 KB）。FD 布局：8×64B Rx + 8×64B Tx
                         // + 1 个标准或扩展滤波器 ≈ 291 words，仍有余量
FDCAN_MsgRamType Node_msg;

FDCAN_InitType hcan1;    // 由 MX_CAN1_Init() 按 CAN_PROT / CAN_BAUD 填好

/* 本板 FDCAN 内核时钟：RCC_FDCAN_PLLSRC_DIV6 于 240 MHz PLL → 40 MHz */
#define FDCAN_CLK_HZ            40000000u

/* 当前真正生效的物理层/协议。开机时由 CAN_PROT/CAN_BAUD 决定一次：消息 RAM
 * 布局、滤波器、NBTP/DBTP 都依赖它，所以写入参数只在下次上电生效。 */
static uint8_t  can_prot_running = CAN_PROT_LEGACY;
static uint32_t can_baud_running = 500000u;
static bool     can_fd_running   = false;

static const uint8_t DLCtoBytes[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

/* 仲裁域时序：40 个时间量子/位，prescaler = 40 MHz / (40 × baud)。
 * 1M→1、500k→2、250k→4、125k→8 …；采样点由 MX_CAN1_Init 按协议选
 * （旧协议 34/5 = 87.5%，CYBERBEAST 31/8 = 80%）。 */
static bool can_nominal_timing(uint32_t baud, uint32_t *prescaler){
        uint32_t denom = baud*40u;
        if((denom == 0u) || ((FDCAN_CLK_HZ % denom) != 0u)){return false;}
        uint32_t p = FDCAN_CLK_HZ/denom;
        if((p < 1u) || (p > 512u)){return false;}
        *prescaler = p;
        return true;
}

/* 数据域时序。40 MHz 只能精确产生少数几档，超出表就退回 Classic 1M 并让
 * system.can_fd 如实报告 0（不做“看起来是 FD、其实没跑起来”的静默降级）。 */
static bool can_data_timing(uint32_t baud, uint32_t *p, uint32_t *t1, uint32_t *t2, uint32_t *sjw){
        switch(baud){
        case 2000000u: *p = 1; *t1 = 15; *t2 = 4; *sjw = 1; return true;        // 20 tq, 80 %
        case 4000000u: *p = 1; *t1 = 7;  *t2 = 2; *sjw = 1; return true;        // 10 tq, 80 %
        case 5000000u: *p = 1; *t1 = 5;  *t2 = 2; *sjw = 1; return true;        //  8 tq, 75 %
        default: return false;
        }
}

/* CAN1 init function */
void MX_CAN1_Init(void)
{
  GPIO_InitType GPIO_InitStructure;
  uint32_t prescaler, data_prescaler = 1, data_tseg1 = 15, data_tseg2 = 4, data_sjw = 1;

  RCC_ConfigFDCANPllClk(RCC_FDCAN_PLLSRC_DIV6); // 6分频，240M / 6 = 40M
  RCC_ConfigFDCANClksrc(RCC_FDCAN_CLKSRC_PLL);

  RCC_EnableAPB1PeriphClk(RCC_APB1_PERIPH_FDCAN2, ENABLE);
  RCC_EnableAPB1PeriphReset(RCC_APB1_PERIPH_FDCAN2);
  RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_AFIO, ENABLE);
  RCC_EnableAHB1PeriphClk(RCC_AHB_PERIPHEN_GPIOB, ENABLE);

  GPIO_InitStructure.Pin       = CAN_RX_Pin;
  GPIO_InitStructure.GPIO_Mode  = GPIO_MODE_INPUT;
  GPIO_InitStructure.GPIO_Alternate = GPIO_AF_FDCAN2_RX;
  GPIO_InitStructure.GPIO_Pull  = GPIO_PULL_UP;
  GPIO_InitStructure.GPIO_Current = GPIO_DC_12mA;
  GPIO_InitStructure.GPIO_Slew_Rate = GPIO_SLEW_RATE_FAST;
  GPIO_InitPeripheral(CAN_RX_GPIO_Port, &GPIO_InitStructure);

  GPIO_InitStructure.Pin        = CAN_TX_Pin;
  GPIO_InitStructure.GPIO_Alternate = GPIO_AF_FDCAN2_TX;
  GPIO_InitStructure.GPIO_Mode  = GPIO_MODE_AF_PP;
  GPIO_InitPeripheral(CAN_TX_GPIO_Port, &GPIO_InitStructure);

  /* ---- 由持久化参数决定物理层 ----
   * 该函数在 config_apply_defaults()/preference_writer_load() 之后调用，
   * 否则读到的是默认值而不是客户配置。 */
  can_prot_running = (CAN_PROT == CAN_PROT_CYBERBEAST) ? CAN_PROT_CYBERBEAST
                   : ((CAN_PROT == CAN_PROT_CANOPEN) ? CAN_PROT_CANOPEN : CAN_PROT_LEGACY);
  can_baud_running = (CAN_BAUD >= 50000) ? (uint32_t)CAN_BAUD : 500000u;
  /* CANopen is Classic-only (CiA 301); the legacy 8-byte protocol does not
   * use FD either.  Only CYBERBEAST may run the data phase faster than 1 M. */
  if((can_prot_running != CAN_PROT_CYBERBEAST) && (can_baud_running > CAN_FD_BAUD_THRESHOLD)){
          can_baud_running = CAN_FD_NOMINAL_BAUD;
  }

  /* can_baud 在 FD 下是**数据域**速率：先决定物理层，再算仲裁域时序。
   * （不能把 5M 当仲裁速率去做 40 MHz/(40×baud) 的整除检查——那会永远失败。） */
  can_fd_running = false;
  if(can_baud_running > CAN_FD_BAUD_THRESHOLD){
          if(can_data_timing(can_baud_running, &data_prescaler, &data_tseg1, &data_tseg2, &data_sjw)){
                  can_fd_running = true;
          }
          else{
                  /* 数据域速率不在 2M/4M/5M 表里 → 退回 Classic 1M，
                   * 由 system.can_fd = 0 如实反映 */
                  can_baud_running = CAN_FD_NOMINAL_BAUD;
          }
  }

  uint32_t nominal_baud = can_fd_running ? CAN_FD_NOMINAL_BAUD : can_baud_running;
  if(!can_nominal_timing(nominal_baud, &prescaler)){
          can_baud_running = 500000u;
          can_fd_running = false;
          (void)can_nominal_timing(can_baud_running, &prescaler);
  }

  hcan1.FrameFormat       = can_fd_running ? FDCAN_FRAME_FD_BRS : FDCAN_FRAME_CLASSIC;
  hcan1.Mode              = FDCAN_MODE_NORMAL;
  hcan1.Prescaler         = prescaler;
  hcan1.SyncJumpWidth     = 2;
  /* 旧协议与 CANopen 都保持 87.5% 采样点（CiA 301 推荐），不改变已在跑的客户总线；
   * CYBERBEAST 用 Vector/CiA 推荐的 80%（31/8，与 ODrive 参考实现一致）。 */
  hcan1.TimeSeg1          = (can_prot_running == CAN_PROT_CYBERBEAST) ? 31u : 34u;
  hcan1.TimeSeg2          = (can_prot_running == CAN_PROT_CYBERBEAST) ? 8u : 5u;
  hcan1.DataPrescaler     = data_prescaler;
  hcan1.DataSyncJumpWidth = data_sjw;
  hcan1.DataTimeSeg1      = data_tseg1;
  hcan1.DataTimeSeg2      = data_tseg2;
  hcan1.MsgRamStrAddr     = (uint32_t)FDCAN_ram;
  hcan1.MsgRamOffset      = 0;
  hcan1.pMsgInfo          = &Node_msg;
  /* 滤波器元素个数必须与 can_rx_init() 实际写入的元素匹配：FDCAN_InitMsgRam()
   * 用它们计算消息 RAM 布局，并且 LSS/LSE = 0 时写进去的滤波器元素不会生效。
   * SLCAN 模式需要标准 + 扩展各一个“全接受”元素，否则标准远程帧会被
   * GFC.RRFS=0（只接受匹配滤波器的远程帧）挡掉。 */
  bool slcan_mode = (usb_proto_active() == USB_PROTO_SLCAN);
  hcan1.StdFilterSize     = slcan_mode ? 1 : ((can_prot_running == CAN_PROT_CYBERBEAST) ? 0 : 1);
  hcan1.ExtFilterSize     = slcan_mode ? 1 : ((can_prot_running == CAN_PROT_CYBERBEAST) ? 1 : 0);
  hcan1.RxFifo0Size       = 8;
  hcan1.RxFifo0DataSize   = can_fd_running ? FDCAN_DATA_BYTES_64 : FDCAN_DATA_BYTES_8;
  hcan1.RxFifo1Size       = 0;
  hcan1.RxFifo1DataSize   = FDCAN_DATA_BYTES_8;
  hcan1.RxBufferSize      = 0;
  hcan1.RxBufferDataSize  = FDCAN_DATA_BYTES_8;
  hcan1.TxBufferSize      = 0;
  hcan1.TxBufferDataSize  = can_fd_running ? FDCAN_DATA_BYTES_64 : FDCAN_DATA_BYTES_8;
  hcan1.TxFifoQueueSize   = 8;
  hcan1.TxFifoQueueMode   = FDCAN_TX_FIFO_MODE;
  hcan1.TxEventSize       = 0;
  /* 自动重发必须打开（CCCR.DAR = 0）：DAR = 1 时一帧只要没被应答就不会重发，
   * 上位机侧速率不匹配/暂时没上线时，TEC 很快涨到 255 → bus-off，之后连收都不收。 */
  hcan1.AutoRetransmission = ENABLE;
  hcan1.TransmitPause      = DISABLE;
  hcan1.ProtocolException  = ENABLE;

  FDCAN_DeInit(FDCAN2);

  FDCAN_Init(FDCAN2, &hcan1);

  /* CAN FD 数据域很快（5M 时 1 tq = 25 ns），收发器环回延迟（典型 100~250 ns）
   * 已经吃掉一个位时间里剩下的采样裕量。M_CAN 的解决方式是 TDC：发送端把
   * 自己评估 ACK / 位错误的采样点往后推 TDCO 个数据域 tq。
   * 不开它时（2026-11-03 台架）5M 完全不通：can_tec = 248、can_rec = 0，
   * 适配器一帧都收不到，而同一套代码 2M（20 tq，裕量 2.5 倍）一切正常。
   * 默认值与 ODrive 参考实现 / canable2-fw 一致：offset = filter = 数据域 tseg1。
   * DBTP/TDCR 只能在 init 模式写，所以必须放在 FDCAN_Init() 之后、FDCAN_Start() 之前。 */
  if(can_fd_running){
          int tdc = CAN_TDC;
          if(tdc < 0){tdc = (int)hcan1.DataTimeSeg1;}      /* -1 = 自动 */
          if(tdc > 31){tdc = 31;}
          if(tdc > 0){
                  FDCAN_ConfigTxDelayCompensation(FDCAN2, (uint32_t)tdc, (uint32_t)tdc);
                  FDCAN_EnableTxDelayCompensation(FDCAN2);
          }
  }

  FDCAN_ConfigTSPrescaler(FDCAN2, FDCAN_TIMESTAMP_PRESC_16);
  FDCAN_Config_TS(FDCAN2, FDCAN_TIMESTAMP_DISABLE);

  /* RX 由 40 kHz 控制中断轮询（can_rx_fetch），FDCAN 中断源保持关闭，
   * 所以这里也不去动 NVIC（main.c 的优先级表里 CAN_ISR 只是占位）。 */

  can_rx_init();          // 滤波器
  FDCAN_Start(FDCAN2);    // 收帧从 40 kHz 控制中断轮询
}

/* USER CODE BEGIN 1 */

/* M_CAN 的 bus-off 恢复：硬件在 bus-off 时置 CCCR.INIT 并等待软件退出。
 * 序列 = 确保 INIT=1 -> 清 INIT（TEC/REC 归零、重新参与仲裁）。
 * 只写 CCCR，不碰消息 RAM（FDCAN_Stop() 会重写滤波/缓冲区，不能在中断里用）。
 * 10 ms 节流：总线真的坏掉时不要每 25 us 重启一次。 */
uint8_t  can_diag_tec;
uint8_t  can_diag_rec;
uint8_t  can_diag_lec;
uint32_t can_diag_ep_events;
uint32_t can_diag_tx_aborted;

/* 置 INIT 再清掉：TEC/REC 归零、挂起的发送请求丢弃、RX FIFO 保留。 */
static void can_restart_controller(void){
	FDCAN2->CCCR |= FDCAN_CCCR_INIT;
	/* 等硬件确认 INIT 最多 32 拍（2 个 CAN 时钟量级）；**不要**写成上千次的
	 * 忙等——这一句在 25 us 中断里，长等待会直接吃掉一整拍（台架实测
	 * total_max 6931 > 6000，丢拍）。没确认到就放弃，10 ms 后再试。 */
	for(uint32_t i = 0; i < 32u; i++){
		if((FDCAN2->CCCR & FDCAN_CCCR_INIT) != 0u){
			FDCAN2->CCCR &= ~FDCAN_CCCR_INIT;
			break;
		}
	}
}

void can_busoff_service(void){
	static uint16_t bo_wait = 0;		// bus-off 的 10 ms 节流
	static uint16_t sample_gate = 0;	// 诊断/错误被动路径的 10 ms 节流
	static uint16_t abort_cool = 0;		// 取消之后的 10 ms 冷却，给栈重发机会
	static uint16_t no_tx_ticks = 0;	// 连续"队列非空却一帧没发出去"的 10 ms 节拍数
	static uint8_t  tec_prev = 0u;
	static uint8_t  ep_active = 0u;		// 用于只记一次"进入错误被动"

	/* bus-off 保持原来的语义：进入的那一拍立即处理，之后 10 ms 一次。 */
	if((FDCAN2->PSR & FDCAN_PSR_BO) != 0u){
		if(bo_wait != 0u){
			bo_wait--;
			return;
		}
		bo_wait = 400u;					// 400 * 25 us = 10 ms
		can_restart_controller();
		no_tx_ticks = 0;
		return;
	}
	bo_wait = 0;

	if(sample_gate != 0u){
		sample_gate--;
		return;
	}
	sample_gate = 400u;

	can_diag_tec = (uint8_t)(FDCAN2->ECR & FDCAN_ECR_TEC);
	can_diag_rec = (uint8_t)((FDCAN2->ECR & FDCAN_ECR_REC) >> 8);
	can_diag_lec = (uint8_t)(FDCAN2->PSR & FDCAN_PSR_LEC);

	/* 自动重发（CCCR.DAR=0，必须开）在没有对端应答时会把同一帧永远重发，8 个 TX
	 * 槽占满后 FDCAN_AddMsgToTxFifoQ() 恒返回 ERROR ⇒ 应答/TPDO/心跳全都进不了
	 * 硬件队列，主机看就是"节点死掉"，只有复位能恢复（台架实测：TEC=128、
	 * TXBRP=0xFF、TXBTO=0、EMCY 0x8120）。
	 *
	 * ⚠ 判据是"连续 2 s 一帧都没成功发出去、且队列里还有请求"，不是"TEC>127"。
	 * 错误被动的节点只要对端还在应答，帧照样发得出去，TEC 每成功一帧减 1、自己
	 * 就回落了；无条件取消会把栈排进来的每一帧（含 SDO 应答）都掐掉，节点变成
	 * 永久哑巴、TEC 也永远降不下来（台架实测：ep_events/tx_aborted 每秒各涨十几，
	 * TEC 卡在 135，SDO 完全不应答）。也不能用 TXBTO 判进展——它是"每缓冲一位"的
	 * 完成标志，缓冲被重新占用时又清零，稳态下经常读回 0，会误取消。
	 *
	 * ⚠ 只置/清 CCCR.INIT 没有用（台架实测：TEC 与 TXBRP 一直不变）——INIT 只中止
	 * 当前帧，挂起的请求留在 TXBRP 里继续等，队列依旧满；必须写 TXBCR。FIFO 模式
	 * 下 TXBCR 每次只取消队首那个元素，所以 10 ms 后若仍卡住会再取消一次。 */
	if(can_diag_tec < tec_prev){
		no_tx_ticks = 0;				// 有帧发成功了
	}else if(FDCAN2->TXBRP != 0u){
		if(no_tx_ticks < 0xFFFFu){
			no_tx_ticks++;
		}
	}else{
		no_tx_ticks = 0;				// 队列空着，不算卡住
	}
	tec_prev = can_diag_tec;

	if(can_diag_tec > 127u){
		if(!ep_active){
			ep_active = 1u;
			can_diag_ep_events++;
		}
		if(abort_cool != 0u){
			abort_cool--;
		}else if(no_tx_ticks >= CAN_TX_STUCK_TICKS){
			uint32_t pending = FDCAN2->TXBRP & 0xFFu;
			FDCAN2->TXBCR = pending;		// 请求取消
			FDCAN2->TXBCF = pending;		// 清"已取消"完成标志
			uint32_t n = 0u, m = pending;
			while(m != 0u){
				m &= m - 1u;
				n++;
			}
			can_diag_tx_aborted += n;
			no_tx_ticks = 0u;
			abort_cool = 100u;				// 1 s 内不再取消，让栈重发
		}
	}else{
		ep_active = 0u;
		abort_cool = 0u;
	}
}

/* USER CODE END 1 */

/* 安装当前协议的验收滤波器。
 * 旧协议：标准 (mask) 滤波器，M_CAN 语义 (RxID & FilterID2) == (FilterID1 & FilterID2)。
 * 11 位 ID 是 (opcode<<7)|node_id，只掩低 7 位就等于“接受本节点所有 opcode”。
 * CYBERBEAST：29 位扩展帧，Dest 可能是本节点、位掩码广播或 0xFF 全局广播。
 * 掩码过滤器无法同时表达这三种情况，所以硬件接受全部扩展帧（掩码 0），
 * Dest 由软件过滤。1M FD 下满总线约 2k 帧/s，而 40 kHz 轮询可消化 40k 帧/s。 */
void can_rx_init(void)
{
	FDCAN_FilterType filter;
	memset(&filter, 0, sizeof(filter));
	filter.FilterIndex  = 0;
	filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
	filter.FilterType   = FDCAN_FILTER_MASK;

	if(usb_proto_active() == USB_PROTO_SLCAN){
		/* 标准 + 扩展各一个全接受元素。GFC.RRFS/RRFE=0 时远程帧仍要过滤波器，
		 * 没有这两个元素标准远程帧会被硬件直接丢掉。 */
		filter.IdType    = FDCAN_STANDARD_ID;
		filter.FilterID1 = 0;
		filter.FilterID2 = 0;
		FDCAN_ConfigFilter(FDCAN2, &filter);
		filter.FilterIndex = 0;
		filter.IdType    = FDCAN_EXTENDED_ID;
		filter.FilterID1 = 0;
		filter.FilterID2 = 0;
		FDCAN_ConfigFilter(FDCAN2, &filter);
	}
	else if(can_prot_running == CAN_PROT_LEGACY){
		filter.IdType    = FDCAN_STANDARD_ID;
		filter.FilterID1 = CAN_ID & 0x7F;       // this node's ID, in the 11-bit standard ID field
		filter.FilterID2 = 0x7F;                // match the 7 node ID bits; opcode bits are "don't care"
		FDCAN_ConfigFilter(FDCAN2, &filter);
	}
	else if(can_prot_running == CAN_PROT_CANOPEN){
		/* CANopen: 硬件接受全部标准帧，COB-ID 判定在 CO_driver_n32.c 里用
		 * CO_CANrx_t 的 ident/mask 做（useCANrxFilters = 0）。这样预操作阶段
		 * 改 PDO 的 COB-ID 不需要重编程消息 RAM。 */
		filter.IdType    = FDCAN_STANDARD_ID;
		filter.FilterID1 = 0;
		filter.FilterID2 = 0;
		FDCAN_ConfigFilter(FDCAN2, &filter);
	}
	else{
		filter.IdType    = FDCAN_EXTENDED_ID;
		filter.FilterID1 = 0;                   // accept every extended frame ...
		filter.FilterID2 = 0;                   // ... mask 0 = all bits "don't care"
		FDCAN_ConfigFilter(FDCAN2, &filter);
	}

	/* SLCAN 模式要把总线上所有帧（标准/扩展/远程）转给主机，所以不匹配的帧
	 * 也要落进 FIFO0；native 模式保持原来的严格过滤。
	 * 注意：SLCAN 模式下 legacy 协议靠 can_mit_rx() 里的软件节点号过滤兜底。 */
	if(usb_proto_active() == USB_PROTO_SLCAN){
		FDCAN_ConfigGlobalFilter(FDCAN2, FDCAN_ACCEPT_STD_IN_RX_FIFO0,
		  FDCAN_ACCEPT_EXT_IN_RX_FIFO0, FDCAN_FILTER_STD_REMOTE, FDCAN_FILTER_EXT_REMOTE);
	}
	else{
		/* Reject frames that do not match (and all remote frames).  Without this the
		 * M_CAN default (ANFS = 00) accepts non-matching standard frames into FIFO 0,
		 * which would make the filter above a no-op. */
		FDCAN_ConfigGlobalFilter(FDCAN2, FDCAN_REJECT_STD, FDCAN_REJECT_EXT,
		  FDCAN_REJECT_STD_REMOTE, FDCAN_REJECT_EXT_REMOTE);
	}
}

void can_tx_init(CANTxMessage *msg){
  msg->tx_header.IdType = FDCAN_STANDARD_ID;
  msg->tx_header.ErrorState = FDCAN_ESI_PASSIVE;
  msg->tx_header.BitRateSwitch = FDCAN_BRS_OFF;
  msg->tx_header.FDFormat = FDCAN_CLASSIC_CAN;
  msg->tx_header.TxEventFifo = FDCAN_NO_TX_EVENTS;
  msg->tx_header.MsgMarker = 0x55;
  msg->tx_header.TxFrameType = FDCAN_DATA_FRAME;
	msg->tx_header.DataLength = 7 << FDCAN_ELEMENT_DLC_OFFSET; 			// message size of 7 byte
	msg->tx_header.ID = CAN_MASTER;  // recipient CAN ID
  msg->reply_var_a = CAN_VAR_POSITION;	// default telemetry reply until CAN_OP_SET_REPLY_FORMAT changes it
	msg->reply_var_b = CAN_VAR_VELOCITY;
}

/* ---- 帧收发（协议无关） ------------------------------------------------ */

uint8_t can_active_prot(void){return can_prot_running;}
bool can_is_fd(void){return can_fd_running;}
uint32_t can_active_baud(void){return can_baud_running;}

/* 字节数 → DLC 编码（只有 0..8, 12, 16, 20, 24, 32, 48, 64 是合法长度） */
static uint32_t dlc_from_len(uint8_t len){
        if(len <= 8u){return (uint32_t)len << FDCAN_ELEMENT_DLC_OFFSET;}
        if(len <= 12u){return FDCAN_DLC_BYTES_12;}
        if(len <= 16u){return FDCAN_DLC_BYTES_16;}
        if(len <= 20u){return FDCAN_DLC_BYTES_20;}
        if(len <= 24u){return FDCAN_DLC_BYTES_24;}
        if(len <= 32u){return FDCAN_DLC_BYTES_32;}
        if(len <= 48u){return FDCAN_DLC_BYTES_48;}
        return FDCAN_DLC_BYTES_64;
}

/* 发一帧到总线（不做 SLCAN 回显/抑制）。
 * FD 模式下所有帧都用 FD 格式（与 ODrive 一致）；remote/fd/brs 由调用者决定。
 * ⚠ Classic 模式下必须拒绝 >8 字节：Tx FIFO 元素只有 8 字节，硬塞 64 字节
 * 会踩坏消息 RAM。 */
bool can_send_frame_ex(uint32_t id, uint32_t id_type, bool remote, bool fd, bool brs,
                       const uint8_t *data, uint8_t len){
        if(len > CAN_MAX_FRAME_BYTES){return false;}
        if(fd && !can_fd_running){return false;}
        if(!fd && (len > 8u)){return false;}
        if(remote && (fd || (len > 8u))){return false;}

        FDCAN_TxHeaderType h;
        memset(&h, 0, sizeof(h));
        h.IdType        = id_type;
        h.ID            = id;
        h.TxFrameType   = remote ? FDCAN_REMOTE_FRAME : FDCAN_DATA_FRAME;
        h.ErrorState    = FDCAN_ESI_PASSIVE;
        h.TxEventFifo   = FDCAN_NO_TX_EVENTS;
        h.MsgMarker     = 0x55;
        h.DataLength    = dlc_from_len(len);
        h.FDFormat      = fd ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
        h.BitRateSwitch = (fd && brs) ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
        /* 发送路径现在有两个上下文：控制帧的应答/心跳在 40 kHz 中断里，
         * SDO 应答和描述符流式发送在主循环（cb_poll / cb_defer 队列）。
         * FDCAN_AddMsgToTxFifoQ() 是"读 PutIndex → 往消息 RAM 拷贝 → 置 TXBAR"，
         * 主循环在拷贝途中被控制中断抢占时，两边会用同一个 PutIndex，副帧
         * 被踩坏或整帧丢失（不重发，主站只能超时重试）。临界区只有十几条
         * 指令，对中断延迟的影响 < 0.5 µs。 */
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        bool ok = FDCAN_AddMsgToTxFifoQ(FDCAN2, &h, (uint8_t *)data) == SUCCESS;
        __set_PRIMASK(primask);
        return ok;
}

/* 控制器自己的 TX（应答/遥测/心跳/SDO/描述符）走这里：
 *   - SLCAN 打开且目标是 SLCAN 主机 → 只回显，不上总线；
 *   - 否则上总线，成功后回显一份给 SLCAN 主机（等价于外部适配器在总线上看到它）。 */
bool can_send_frame(uint32_t id, uint32_t id_type, const uint8_t *data, uint8_t len){
        bool fd = can_fd_running;
        bool brs = can_fd_running && (len > 8u);
        /* native 模式不要为两个 hook 付调用开销（40 kHz 中断的余量很小） */
        bool slcan = (usb_proto_active() == USB_PROTO_SLCAN);
        if(slcan && slcan_tx_intercept(id, id_type, false, fd, brs, data, len)){
                return true;
        }
        bool ok = can_send_frame_ex(id, id_type, false, fd, brs, data, len);
        if(ok && slcan){
                slcan_tx_echo(id, id_type, false, fd, brs, data, len);
        }
        return ok;
}

/* 旧协议用：把 CANTxMessage 里配好的 ID/DLC 发出去 */
bool can_send_legacy(CANTxMessage *msg){
        uint8_t len = DLCtoBytes[msg->tx_header.DataLength >> FDCAN_ELEMENT_DLC_OFFSET];
        return can_send_frame(msg->tx_header.ID, FDCAN_STANDARD_ID, msg->data, len);
}

/* 从 Rx FIFO0 取一帧。返回 false = 没有待处理帧。 */
bool can_rx_fetch(can_frame_t *f){
        FDCAN_RxHeaderType h;
        /* 每个控制周期都会走这一句，所以直接读 RXF0S 的 F0FL 字段而不是调用
         * FDCAN_GetRxFifoFillLevel()（跨 TU 调用 ≈ 15 个周期，而结果就是
         * `FDCAN2->RXF0S & FDCAN_RXF0S_F0FL`）。空 FIFO 是常见路径。 */
        if((FDCAN2->RXF0S & FDCAN_RXF0S_F0FL) == 0u){return false;}
        if(FDCAN_GetRxMsg(FDCAN2, FDCAN_RX_FIFO0, &h, f->data) != SUCCESS){return false;}
        bool remote = (h.RxFrameType != FDCAN_DATA_FRAME);
        /* native 模式保持原来的行为；SLCAN 模式需要把远程帧也转给主机 */
        if(remote && (usb_proto_active() != USB_PROTO_SLCAN)){return false;}
        f->id        = h.ID;
        f->id_type   = h.IdType;
        f->is_remote = remote ? 1u : 0u;
        f->is_fd     = (h.FDFormat == FDCAN_FD_CAN) ? 1u : 0u;
        f->is_brs    = (h.BitRateSwitch == FDCAN_BRS_ON) ? 1u : 0u;
        f->len       = DLCtoBytes[h.DataLength >> FDCAN_ELEMENT_DLC_OFFSET];
        if(f->len > CAN_MAX_FRAME_BYTES){f->len = CAN_MAX_FRAME_BYTES;}
        if(remote){f->is_fd = 0u; f->is_brs = 0u;}
        return true;
}

/// CAN Reply Packet Structure ///
/// 16 bit position, between -4*pi and 4*pi
/// 12 bit velocity, between -30 and + 30 rad/s
/// 12 bit current, between -40 and 40;
/// CAN Packet is 7 8-bit words (DLC = 7)
/// Formatted as follows.  For each quantity, bit 0 is LSB
/// 0: [position[15-8]]
/// 1: [position[7-0]]
/// 2: [velocity[11-4]]
/// 3: [velocity[3-0], current[11-8]]
/// 4: [current[7-0]]
void pack_reply(CANTxMessage *msg, uint8_t id, float p, float v, float t, float vb){
    int p_int = float_to_uint(p, P_MIN, P_MAX, 16);
    int v_int = float_to_uint(v, V_MIN, V_MAX, 12);
    int t_int = float_to_uint(t, -(I_MAX+SENSE_BUFFER)*KT*GR, (I_MAX+SENSE_BUFFER)*KT*GR, 12);
    int vb_int = float_to_uint(vb, VB_MIN, VB_MAX, 8);
    msg->tx_header.ID = CAN_MASTER;
    msg->tx_header.DataLength = 7 << FDCAN_ELEMENT_DLC_OFFSET;
    msg->data[0] = id;
    msg->data[1] = p_int>>8;
    msg->data[2] = p_int&0xFF;
    msg->data[3] = v_int>>4;
    msg->data[4] = ((v_int&0xF)<<4) + (t_int>>8);
    msg->data[5] = t_int&0xFF;
    msg->data[6] = vb_int;
    }

/// CAN Command Packet Structure ///
/// 16 bit position command, between -4*pi and 4*pi
/// 12 bit velocity command, between -30 and + 30 rad/s
/// 12 bit kp, between 0 and 500 N-m/rad
/// 12 bit kd, between 0 and 100 N-m*s/rad
/// 12 bit feed forward torque, between -TORQUE_FS and +TORQUE_FS
/// （config.mit_tau_max，默认 5 N·m；0 时退回 I_MAX*KT*GR）
/// CAN Packet is 8 8-bit words
/// Formatted as follows.  For each quantity, bit 0 is LSB
/// 0: [position[15-8]]
/// 1: [position[7-0]]
/// 2: [velocity[11-4]]
/// 3: [velocity[3-0], kp[11-8]]
/// 4: [kp[7-0]]
/// 5: [kd[11-4]]
/// 6: [kd[3-0], torque[11-8]]
/// 7: [torque[7-0]]
void unpack_cmd(const can_frame_t *f, float *commands){// ControllerStruct * controller){
        int p_int = (f->data[0]<<8)|f->data[1];
        int v_int = (f->data[2]<<4)|(f->data[3]>>4);
        int kp_int = ((f->data[3]&0xF)<<8)|f->data[4];
        int kd_int = (f->data[5]<<4)|(f->data[6]>>4);
        int t_int = ((f->data[6]&0xF)<<8)|f->data[7];

        commands[0] = uint_to_float(p_int, P_MIN, P_MAX, 16);
        commands[1] = uint_to_float(v_int, V_MIN, V_MAX, 12);
        commands[2] = uint_to_float(kp_int, KP_MIN, KP_MAX, 12);
        commands[3] = uint_to_float(kd_int, KD_MIN, KD_MAX, 12);
        commands[4] = uint_to_float(t_int, -TORQUE_FS, TORQUE_FS, 12);
    //myprintf("Received   ");
    //myprintf("%.3f  %.3f  %.3f  %.3f  %.3f   %.3f", controller->p_des, controller->v_des, controller->kp, controller->kd, controller->t_ff, controller->i_q_ref);
    //myprintf("\n\r");
    }

/// Float Variable Read Reply ///
/// Response to a CAN_OP_READ_VAR request
/// 0:   [CAN ID]
/// 1:   [variable ID]
/// 2-5: [float32, little-endian]
void pack_float_reply(CANTxMessage *msg, uint8_t var_id, float value){
    msg->tx_header.ID = CAN_MASTER;
    msg->tx_header.DataLength = 6 << FDCAN_ELEMENT_DLC_OFFSET;
    msg->data[0] = CAN_ID;
    msg->data[1] = var_id;
    memcpy(&msg->data[2], &value, sizeof(float));	// Cortex-M4 is little-endian
    }

/// Float Variable Pair Read Reply ///
/// Response to a 3-byte CAN_OP_READ_VAR request: two variables in one frame.
/// 0-3: [float32_a, little-endian]
/// 4-7: [float32_b, little-endian]
/// No room for the CAN_ID/var_id echo - the master matches replies to requests by order
void pack_float_pair_reply(CANTxMessage *msg, float value_a, float value_b){
    msg->tx_header.ID = CAN_MASTER;
    msg->tx_header.DataLength = 8 << FDCAN_ELEMENT_DLC_OFFSET;
    memcpy(&msg->data[0], &value_a, sizeof(float));
    memcpy(&msg->data[4], &value_b, sizeof(float));
    }

/// Telemetry Reply ///
/// Reply to the ID-opcode protocol (opcodes 1-5): two variables as float32.
/// Sent with ID = (CAN_OP_TELEMETRY<<7) | CAN_ID, so the master identifies
/// the sender from the ID bits and the full payload carries data.
/// 0-3: [float32 var_a, little-endian]
/// 4-7: [float32 var_b, little-endian]
void pack_telemetry_reply(CANTxMessage *msg, uint8_t var_a, uint8_t var_b){
    float value_a = can_read_variable(var_a);
    float value_b = can_read_variable(var_b);
    msg->tx_header.ID = (CAN_OP_TELEMETRY<<7) | CAN_ID;
    msg->tx_header.DataLength = 8 << FDCAN_ELEMENT_DLC_OFFSET;
    memcpy(&msg->data[0], &value_a, sizeof(float));
    memcpy(&msg->data[4], &value_b, sizeof(float));
    }

/// Unpack two float32s from a command frame ///
/// Returns 0 (and leaves the outputs unusable) if either is NaN,
/// so garbage frames can't inject NaN into the control loop
int can_unpack_two_floats(const can_frame_t *f, float *a, float *b){
    /* LEGACY 所有多字节量统一小端；按字节组装，避免依赖主机字节序 */
    uint32_t ua = (uint32_t)f->data[0]
                | ((uint32_t)f->data[1] << 8)
                | ((uint32_t)f->data[2] << 16)
                | ((uint32_t)f->data[3] << 24);
    uint32_t ub = (uint32_t)f->data[4]
                | ((uint32_t)f->data[5] << 8)
                | ((uint32_t)f->data[6] << 16)
                | ((uint32_t)f->data[7] << 24);
    memcpy(a, &ua, sizeof(float));
    memcpy(b, &ub, sizeof(float));
    return !(isnan(*a) || isnan(*b));
    }

/// Look up a variable by ID for the float read protocol ///
/// Called from the commutation interrupt, so everything here must be fast
float can_read_variable(uint8_t var_id){
    switch(var_id){
        case CAN_VAR_POSITION:		return comm_encoder.angle_multiturn/GR;
        case CAN_VAR_VELOCITY:		return comm_encoder.velocity/GR;
        case CAN_VAR_I_Q:			return controller.i_q_filt;
        case CAN_VAR_I_D:			return controller.i_d_filt;
        case CAN_VAR_TORQUE:		return controller.i_q_filt*controller.kt_eff*GR;
        case CAN_VAR_V_BUS:			return controller.v_bus_filt;
        case CAN_VAR_V_Q:			return controller.v_q;
        case CAN_VAR_V_D:			return controller.v_d;
        case CAN_VAR_I_A:			return controller.i_a;
        case CAN_VAR_I_B:			return controller.i_b;
        case CAN_VAR_I_C:			return controller.i_c;
        case CAN_VAR_THETA_ELEC:	return comm_encoder.elec_angle;
        case CAN_VAR_FW_INT:		return controller.fw_int;
        case CAN_VAR_FAULT:			return (float)controller.fault;

        /* Read-only config and status.  All plain register/struct loads, so this
         * costs the interrupt nothing beyond the wider jump table */
        case CAN_VAR_P_MAX:			return P_MAX;
        case CAN_VAR_V_MAX:			return V_MAX;
        case CAN_VAR_KP_MAX:		return KP_MAX;
        case CAN_VAR_KD_MAX:		return KD_MAX;
        case CAN_VAR_I_MAX:			return I_MAX;
        case CAN_VAR_KT:			return KT;
        case CAN_VAR_GR:			return GR;
        case CAN_VAR_CAN_TIMEOUT:	return (float)CAN_TIMEOUT;
        /* 老协议的版本变量是 float32，编码成 major + 0.01*minor（本版 2.3.0 → 2.03，
         * minor 占百分位，0..99；见 main.h 的 _Static_assert）。
         * 完整版本（含 revision）读 endpoint system.fw_version_* */
        case CAN_VAR_VERSION:		return (float)FW_VERSION_MAJOR + 0.01f*(float)FW_VERSION_MINOR;
        case CAN_VAR_MODE:			return (float)state.state;

        /* Bus health, read straight from the FDCAN error counter / protocol
         * status registers (ECR: TEC[7:0], REC[14:8]; PSR: LEC[2:0]) */
        case CAN_VAR_CAN_TEC:		return (float)(FDCAN2->ECR & FDCAN_ECR_TEC);
        case CAN_VAR_CAN_REC:		return (float)((FDCAN2->ECR & FDCAN_ECR_REC) >> 8);
        case CAN_VAR_CAN_LEC:		return (float)(FDCAN2->PSR & FDCAN_PSR_LEC);

        default:					return NAN;		// unknown ID reads back NaN
        }
    }

/* USER CODE END 1 */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
