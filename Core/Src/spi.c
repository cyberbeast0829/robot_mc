/**
  ******************************************************************************
  * @file    spi.c
  * @brief   This file provides code for the configuration
  *          of the SPI instances.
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
#include "spi.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* KTH7823 SPI 手册第 5 节：通信模式为 mode3（CPOL = 1，CPHA = 1）。
 * 之前是 mode0（SCK 空闲低、第一个边沿采样），编码器的 MISO 是在 SCK 下降沿
 * 更新的，用 mode0 会在"采样沿 = 数据更新沿"上抢跑，抓到的 16 位帧会随机
 * 整体移一位（表现为高位跳变）。改成 mode3 后采样沿（上升沿）落在数据位中间。
 *
 * 本板（N32H473）把主、副编码器分到两条 SPI：
 *   主编码器 = SPI3（APB1 = 60 MHz），PRESCALER_8  -> 7.5 MHz
 *   副编码器 = SPI1（APB2 = 120 MHz），PRESCALER_16 -> 7.5 MHz
 * 两个都保持在 KTH7823 的 10 MHz 上限以内，且帧长一致（~2.13 us），
 * 这样主编码器在 40 kHz 中断里"先发起、做别的、再收"的时序假设不变。 */
SPI_InitType hspi3 = {
  .DataDirection         = SPI_DIR_DOUBLELINE_FULLDUPLEX,
  .SpiMode               = SPI_MODE_MASTER,
  .DataLen               = SPI_DATA_SIZE_16BITS,
  .CLKPOL                = SPI_CLKPOL_HIGH,
  .CLKPHA                = SPI_CLKPHA_SECOND_EDGE,
  .NSS                   = SPI_NSS_SOFT,
  .BaudRatePres          = SPI_BR_PRESCALER_8,		// SPI3: 60 MHz / 8 = 7.5 MHz
  .FirstBit              = SPI_FB_MSB,
  .CRCPoly               = 10,
};

SPI_InitType hspi1 = {
  .DataDirection         = SPI_DIR_DOUBLELINE_FULLDUPLEX,
  .SpiMode               = SPI_MODE_MASTER,
  .DataLen               = SPI_DATA_SIZE_16BITS,
  .CLKPOL                = SPI_CLKPOL_HIGH,
  .CLKPHA                = SPI_CLKPHA_SECOND_EDGE,
  .NSS                   = SPI_NSS_SOFT,
  .BaudRatePres          = SPI_BR_PRESCALER_16,		// SPI1: 120 MHz / 16 = 7.5 MHz
  .FirstBit              = SPI_FB_MSB,
  .CRCPoly               = 10,
};

/* 主编码器 SPI3 初始化（40 kHz 中断里读，DMA1_CH3=TX / DMA1_CH4=RX）
 *
 * 主编码器：PC3 = SPI3_SCK(AF2)、PA0 = SPI3_MISO(AF12)、PC1 = SPI3_MOSI(AF1)，
 * 片选 PD1（软件 GPIO）。这三个脚的 AF 号各不相同，必须分开配置。
 * DMA 用 DMA1 的空闲通道（CH1/CH2 已被 ADC2/ADC3 占用）；本 SDK 的
 * DMA_RequestRemap() 是"任意请求映射到任意通道"，所以把 SPI3_TX/RX 挂到 CH3/CH4。 */
void MX_SPI3_Init(void)
{
  GPIO_InitType GPIO_InitStructure;
  DMA_InitType DMA_InitStructure;

  RCC_EnableAHBPeriphClk(RCC_AHB_PERIPHEN_DMA1, ENABLE);
  RCC_EnableAPB1PeriphClk(RCC_APB1_PERIPH_SPI3, ENABLE);
  RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_AFIO, ENABLE);
  RCC_EnableAHB1PeriphClk(RCC_AHB_PERIPHEN_GPIOA | RCC_AHB_PERIPHEN_GPIOC | RCC_AHB_PERIPHEN_GPIOD, ENABLE);

  GPIO_InitStruct(&GPIO_InitStructure);
  GPIO_InitStructure.GPIO_Mode      = GPIO_MODE_AF_PP;
  GPIO_InitStructure.GPIO_Pull      = GPIO_NO_PULL;
  GPIO_InitStructure.GPIO_Current   = GPIO_DC_12mA;
  GPIO_InitStructure.GPIO_Slew_Rate = GPIO_SLEW_RATE_FAST;

  // PC3 --> SPI3_SCK (AF2)
  GPIO_InitStructure.Pin            = SPI_SCK_Pin;
  GPIO_InitStructure.GPIO_Alternate = GPIO_AF_SPI3_SCK_PC3;
  GPIO_InitPeripheral(SPI_SCK_GPIO_Port, &GPIO_InitStructure);
  // PC1 --> SPI3_MOSI (AF1)
  GPIO_InitStructure.Pin            = SPI_MOSI_Pin;
  GPIO_InitStructure.GPIO_Alternate = GPIO_AF_SPI3_MOSI_PC1;
  GPIO_InitPeripheral(SPI_MOSI_GPIO_Port, &GPIO_InitStructure);
  // PA0 --> SPI3_MISO (AF12)
  GPIO_InitStructure.Pin            = SPI_MISO_Pin;
  GPIO_InitStructure.GPIO_Alternate = GPIO_AF_SPI3_MISO_PA0;
  GPIO_InitPeripheral(SPI_MISO_GPIO_Port, &GPIO_InitStructure);

  // PD1 --> 主编码器片选
  GPIO_InitStructure.Pin            = ENC_SPI_NSS_Pin;
  GPIO_InitStructure.GPIO_Mode      = GPIO_MODE_OUTPUT_PP;
  GPIO_InitPeripheral(ENC_SPI_NSS_GPIO_Port, &GPIO_InitStructure);
  GPIO_WriteBits(ENC_SPI_NSS_GPIO_Port, ENC_SPI_NSS_Pin, Bit_SET);

  /* 整个结构体必须先初始化，不能只赋值下面用到的字段：DMA_Init() 还会把
   * BURST_BYPASS / BURST_MODE / BURST_LEN 三个字段写进 CHCFG 的 burst 位，
   * 并把 BURST_BYPASS 写进整个 DMAy 共享的 BURSTEN 寄存器。漏了这句时这三个
   * 字段是栈上的残留值（复位后 SRAM 里上一次运行/上电内容，随镜像和上电过程
   * 变化），一旦残留值把 burst 模式打开、burst 长度又不是 single，那么
   * 每帧只有 1 个半字的 SPI 传输永远凑不满一次 burst —— 通道不搬运数据、
   * TC 标志永不置位，ps_warmup 的等待循环就把启动流程卡死。
   * adc.c 的 DMA 配置一直有这句，spi.c 之前漏了。 */
  DMA_StructInit(&DMA_InitStructure);
  DMA_InitStructure.MemAddr        = (uint32_t)0; // 会被应用赋值
  DMA_InitStructure.BufSize        = 0; // 会被应用赋值
  DMA_InitStructure.PeriphInc      = DMA_PERIPH_INC_DISABLE;
  DMA_InitStructure.MemoryInc      = DMA_MEM_INC_ENABLE;
  DMA_InitStructure.PeriphDataSize = DMA_PERIPH_DATA_WIDTH_HALFWORD;
  DMA_InitStructure.MemDataSize    = DMA_MEM_DATA_WIDTH_HALFWORD;
  DMA_InitStructure.CircularMode   = DMA_MODE_NORMAL;
  DMA_InitStructure.Priority       = DMA_PRIORITY_MEDIUM;
  DMA_InitStructure.Mem2Mem        = DMA_M2M_DISABLE;
  DMA_InitStructure.BURST_BYPASS   = DMA_BURST_BYPASS_DISABLE;
  DMA_InitStructure.BURST_MODE     = DMA_BURST_MODE_ALMOST;
  DMA_InitStructure.BURST_LEN      = DMA_BURST_LEN_SINGLE;

  DMA_DeInit(DMA1_CH3);
  DMA_InitStructure.PeriphAddr     = (uint32_t)&SPI3->DAT;
  DMA_InitStructure.Direction      = DMA_DIR_PERIPH_DST;	// TX: 内存 -> SPI3
  DMA_Init(DMA1_CH3, &DMA_InitStructure);
  DMA_RequestRemap(DMA_REMAP_SPI3_I2S3_TX, DMA1_CH3, ENABLE);

  DMA_DeInit(DMA1_CH4);
  DMA_InitStructure.Direction      = DMA_DIR_PERIPH_SRC;	// RX: SPI3 -> 内存
  DMA_Init(DMA1_CH4, &DMA_InitStructure);
  DMA_RequestRemap(DMA_REMAP_SPI3_I2S3_RX, DMA1_CH4, ENABLE);

  DMA_EnableChannel(DMA1_CH3, DISABLE);
  DMA_EnableChannel(DMA1_CH4, DISABLE);

  SPI_Init(SPI3, &hspi3);
  SPI_SSOutputEnable(SPI3, DISABLE);
  SPI_I2S_EnableDma(SPI3, SPI_I2S_DMA_TX | SPI_I2S_DMA_RX, ENABLE);
  SPI_Enable(SPI3, ENABLE);
}

/* 副编码器 SPI1 初始化（齿轮式双编，只在主循环读，DMA2_CH2=TX / DMA2_CH1=RX）
 *
 * 本板上这组脚就是旧固件里主编码器用的 PB3/PB4/PB5，片选 PA15（软件 GPIO）。
 * PA15/PB3/PB4 是 JTAG 复用脚，必须先关 JTAG（保留 SWD）才能当普通脚用。 */
void MX_SPI1_Init(void)
{

  GPIO_InitType GPIO_InitStructure;
  DMA_InitType DMA_InitStructure;
  // NVIC_InitType NVIC_InitStructure;   // CAN RX is polled from the commutation ISR, no SPI interrupt is used

  // Enable peripheral clocks
  RCC_EnableAHBPeriphClk(RCC_AHB_PERIPHEN_DMA2, ENABLE);
  RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_SPI1, ENABLE);
  RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_AFIO, ENABLE);
  RCC_EnableAHB1PeriphClk(RCC_AHB_PERIPHEN_GPIOA | RCC_AHB_PERIPHEN_GPIOB, ENABLE);

  // 将JTAG禁用掉，否则PA15，PB3，PB4将无法正常用于SPI1
  GPIO_ConfigPinRemap(GPIOA_PORT_SOURCE, GPIO_PIN_SOURCE0, GPIO_RMP_SWJ_SWD);

  // PB3 --> SPI1_SCK
  // PB4 --> SPI1_MISO
  // PB5 --> SPI1_MOSI
  GPIO_InitStructure.Pin        = SEC_SPI_SCK_Pin | SEC_SPI_MISO_Pin | SEC_SPI_MOSI_Pin;
  GPIO_InitStructure.GPIO_Mode  = GPIO_MODE_AF_PP;
  GPIO_InitStructure.GPIO_Pull  = GPIO_NO_PULL;
  GPIO_InitStructure.GPIO_Current = GPIO_DC_12mA;
  GPIO_InitStructure.GPIO_Alternate  = GPIO_AF_SPI1_SCK_PB3; // GPIO_AF_SPI1_MISO_PB4/GPIO_AF_SPI1_MOSI_PB5
  GPIO_InitStructure.GPIO_Slew_Rate = GPIO_SLEW_RATE_FAST;
  GPIO_InitPeripheral(SEC_SPI_GPIO_Port, &GPIO_InitStructure);

  // PA15 --> 副编码器片选
  GPIO_InitStructure.Pin        = SEC_ENC_SPI_NSS_Pin;
  GPIO_InitStructure.GPIO_Slew_Rate = GPIO_SLEW_RATE_FAST;
  GPIO_InitStructure.GPIO_Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitPeripheral(SEC_ENC_SPI_NSS_GPIO_Port, &GPIO_InitStructure);
  GPIO_WriteBits(SEC_ENC_SPI_NSS_GPIO_Port, SEC_ENC_SPI_NSS_Pin, Bit_SET);

  /* 整个结构体必须先初始化（原因见 MX_SPI3_Init 的同一段注释） */
  DMA_StructInit(&DMA_InitStructure);

  DMA_DeInit(DMA2_CH2);
  DMA_InitStructure.PeriphAddr     = (uint32_t)&SPI1->DAT;
  DMA_InitStructure.MemAddr        = (uint32_t)0; // 会被应用赋值
  DMA_InitStructure.Direction      = DMA_DIR_PERIPH_DST;
  DMA_InitStructure.BufSize        = 0; // 会被应用赋值
  DMA_InitStructure.PeriphInc      = DMA_PERIPH_INC_DISABLE;
  DMA_InitStructure.MemoryInc      = DMA_MEM_INC_ENABLE;
  DMA_InitStructure.PeriphDataSize = DMA_PERIPH_DATA_WIDTH_HALFWORD;
  DMA_InitStructure.MemDataSize    = DMA_MEM_DATA_WIDTH_HALFWORD;
  DMA_InitStructure.CircularMode   = DMA_MODE_NORMAL;
  DMA_InitStructure.Priority       = DMA_PRIORITY_MEDIUM;
  DMA_InitStructure.Mem2Mem        = DMA_M2M_DISABLE;
  DMA_InitStructure.BURST_BYPASS   = DMA_BURST_BYPASS_DISABLE;
  DMA_InitStructure.BURST_MODE     = DMA_BURST_MODE_ALMOST;
  DMA_InitStructure.BURST_LEN      = DMA_BURST_LEN_SINGLE;
  DMA_Init(DMA2_CH2, &DMA_InitStructure);
  DMA_RequestRemap(DMA_REMAP_SPI1_TX, DMA2_CH2, ENABLE);

  DMA_DeInit(DMA2_CH1);
  DMA_InitStructure.Direction      = DMA_DIR_PERIPH_SRC;
  DMA_Init(DMA2_CH1, &DMA_InitStructure);
  DMA_RequestRemap(DMA_REMAP_SPI1_RX, DMA2_CH1, ENABLE);

  DMA_EnableChannel(DMA2_CH2, DISABLE);
  DMA_EnableChannel(DMA2_CH1, DISABLE);

  SPI_Init(SPI1, &hspi1);

  SPI_SSOutputEnable(SPI1, DISABLE);

  SPI_I2S_EnableDma(SPI1, SPI_I2S_DMA_TX | SPI_I2S_DMA_RX, ENABLE);

  SPI_Enable(SPI1, ENABLE);

}

/* ---- 主编码器（SPI3 + DMA1_CH3/CH4）------------------------------------
 * 这几个函数名沿用旧接口（ps_warmup/ps_start_read/ps_finish_sample 调它们），
 * 但底层现在指向 SPI3 与 DMA1 的 CH3(TX)/CH4(RX)。对应的 TC 标志在
 * DMA1->INTSTS 的 TC3/TC4（见 position_sensor.c 的 ps_tc*）。 */
void SPI_Transmit_DMA(uint8_t *txBuf, uint16_t bufLen)
{
  DMA_SetCurrDataCounter(DMA1_CH3, bufLen);

  DMA1_CH3->MADDR = (uint32_t)txBuf;
  DMA_EnableChannel(DMA1_CH3, ENABLE);
}

void SPI_Receive_DMA(uint8_t *rxBuf, uint16_t bufLen)
{
  DMA_SetCurrDataCounter(DMA1_CH4, bufLen);

  DMA1_CH4->MADDR = (uint32_t)rxBuf;
  DMA_EnableChannel(DMA1_CH4, ENABLE);
}

void SPI_StopTransmit_DMA()
{
  DMA_EnableChannel(DMA1_CH3, DISABLE);
}

void SPI_StopReceive_DMA()
{
  DMA_EnableChannel(DMA1_CH4, DISABLE);
}

/* ---- 副编码器（SPI1 + DMA2_CH2/CH1）------------------------------------ */
void SPI_Sec_Transmit_DMA(uint8_t *txBuf, uint16_t bufLen)
{
  DMA_SetCurrDataCounter(DMA2_CH2, bufLen);

  DMA2_CH2->MADDR = (uint32_t)txBuf;
  DMA_EnableChannel(DMA2_CH2, ENABLE);
}

void SPI_Sec_Receive_DMA(uint8_t *rxBuf, uint16_t bufLen)
{
  DMA_SetCurrDataCounter(DMA2_CH1, bufLen);

  DMA2_CH1->MADDR = (uint32_t)rxBuf;
  DMA_EnableChannel(DMA2_CH1, ENABLE);
}

void SPI_Sec_StopTransmit_DMA()
{
  DMA_EnableChannel(DMA2_CH2, DISABLE);
}

void SPI_Sec_StopReceive_DMA()
{
  DMA_EnableChannel(DMA2_CH1, DISABLE);
}

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
