/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   This file provides code for the configuration
  *          of all used GPIO pins.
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
#include "gpio.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/* 把六路预驱输入主动拉低。
 *
 * 预驱输入脚在 PWM 模式下是 ATIM1 的复用输出；进入 DFU / OpenBootloader
 * 前必须确保它们都是低电平，否则引导程序里引脚的默认/复用状态可能误开
 * 上桥臂或下桥臂。复位会把 GPIO 恢复成默认输入，所以这个函数既在软复位
 * 前的等待窗口调用，也要在 Jump_To_BOOT() 切完时钟、跳 ROM DFU 之前再调
 * 一次；OpenBootloader 自己的 GPIO_Init 也必须把同样的六脚拉低。
 *
 * 分两步切换，保证全程没有高电平毛刺：
 *   1. 先切成带内部下拉的输入，解除 ATIM1 的复用驱动（切输入前保持
 *      AFSEL 仍是原来的 ATIM1 复用值，避免中途误选 AF0）；
 *   2. 把输出锁存写 0，再切成推挽输出，主动驱动低电平。
 * 调用方必须已经关闭 ATIM1 的 MOE/break（或定时器尚未初始化）。
 */
void gate_driver_pins_pull_low(void)
{
  GPIO_InitType GPIO_InitStructure;

  /* Jump_To_BOOT() 的 SetSysClockToHSI() 会 RCC_DeInit()，GPIO 时钟需要重开 */
  RCC_EnableAHB1PeriphClk(RCC_AHB_PERIPHEN_GPIOA | RCC_AHB_PERIPHEN_GPIOB, ENABLE);

  GPIO_InitStruct(&GPIO_InitStructure);
  GPIO_InitStructure.GPIO_Mode = GPIO_MODE_INPUT;
  GPIO_InitStructure.GPIO_Pull = GPIO_PULL_DOWN;
  GPIO_InitStructure.GPIO_Current = GPIO_DC_2mA;
  GPIO_InitStructure.GPIO_Slew_Rate = GPIO_SR_SLOW_SLEW;

  GPIO_InitStructure.Pin = GHS_U_Pin | GHS_V_Pin | GHS_W_Pin;
  GPIO_InitStructure.GPIO_Alternate = GPIO_AF_ATIM1_CH1_PA8;
  GPIO_InitPeripheral(GHS_GPIO_Port, &GPIO_InitStructure);
  GPIO_InitStructure.Pin = GLS_U_Pin;
  GPIO_InitStructure.GPIO_Alternate = GPIO_AF_ATIM1_CH1N_PB13;
  GPIO_InitPeripheral(GLS_U_GPIO_Port, &GPIO_InitStructure);
  GPIO_InitStructure.Pin = GLS_V_Pin | GLS_W_Pin;
  GPIO_InitStructure.GPIO_Alternate = GPIO_AF_ATIM1_CH2N_PB14;
  GPIO_InitPeripheral(GLS_VW_GPIO_Port, &GPIO_InitStructure);

  GPIO_ResetBits(GHS_GPIO_Port, GHS_U_Pin | GHS_V_Pin | GHS_W_Pin);
  GPIO_ResetBits(GLS_U_GPIO_Port, GLS_U_Pin);
  GPIO_ResetBits(GLS_VW_GPIO_Port, GLS_V_Pin | GLS_W_Pin);

  GPIO_InitStructure.GPIO_Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStructure.GPIO_Pull = GPIO_NO_PULL;
  GPIO_InitStructure.GPIO_Alternate = GPIO_NO_AF;
  GPIO_InitStructure.Pin = GHS_U_Pin | GHS_V_Pin | GHS_W_Pin;
  GPIO_InitPeripheral(GHS_GPIO_Port, &GPIO_InitStructure);
  GPIO_InitStructure.Pin = GLS_U_Pin;
  GPIO_InitPeripheral(GLS_U_GPIO_Port, &GPIO_InitStructure);
  GPIO_InitStructure.Pin = GLS_V_Pin | GLS_W_Pin;
  GPIO_InitPeripheral(GLS_VW_GPIO_Port, &GPIO_InitStructure);
}

/** Configure pins as
        * Analog
        * Input
        * Output
        * EVENT_OUT
        * EXTI
*/
void MX_GPIO_Init(void)
{

  GPIO_InitType GPIO_InitStructure;

  RCC_EnableAHB1PeriphClk(RCC_AHB_PERIPHEN_GPIOB | RCC_AHB_PERIPHEN_GPIOC, ENABLE);
  RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_AFIO, ENABLE);

  /* 先把六路预驱输入拉低，直到 MX_TIM1_Init() 把它们交给 ATIM1。
   * CBL89 上旧宏 MUX1(PB15)=GLS_W、RM_EN(PB14)=GLS_V，绝不能再当普通
   * GPIO 输出拉高（原 RM_EN 在这里被 SetBits，会误触发下桥臂 V）。 */
  gate_driver_pins_pull_low();

  GPIO_InitStruct(&GPIO_InitStructure);

  GPIO_InitStructure.Pin        = MUX2_Pin;
  GPIO_InitStructure.GPIO_Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStructure.GPIO_Pull  = GPIO_NO_PULL;
  GPIO_InitStructure.GPIO_Current = GPIO_DC_2mA;
  GPIO_InitStructure.GPIO_Slew_Rate = GPIO_SR_SLOW_SLEW;
  GPIO_InitPeripheral(MUX2_GPIO_Port, &GPIO_InitStructure);
  GPIO_SetBits(MUX2_GPIO_Port, MUX2_Pin);

  GPIO_InitStructure.Pin        = LED_Pin;
  GPIO_InitPeripheral(LED_GPIO_Port, &GPIO_InitStructure);

  GPIO_ResetBits(LED_GPIO_Port, LED_Pin);
}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
