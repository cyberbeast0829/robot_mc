/**
  ******************************************************************************
  * @file    spi.h
  * @brief   This file contains all the function prototypes for
  *          the spi.c file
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __SPI_H__
#define __SPI_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern SPI_InitType hspi1;		// 副编码器（齿轮式双编，SPI1）
extern SPI_InitType hspi3;		// 主换向编码器（SPI3）

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_SPI1_Init(void);
void MX_SPI3_Init(void);

void SPI_Transmit_DMA(uint8_t *txBuf, uint16_t bufLen);
void SPI_Receive_DMA(uint8_t *rxBuf, uint16_t bufLen);
void SPI_StopTransmit_DMA();
void SPI_StopReceive_DMA();

/* 副编码器（SPI1 + DMA2），只在主循环用 */
void SPI_Sec_Transmit_DMA(uint8_t *txBuf, uint16_t bufLen);
void SPI_Sec_Receive_DMA(uint8_t *rxBuf, uint16_t bufLen);
void SPI_Sec_StopTransmit_DMA();
void SPI_Sec_StopReceive_DMA();

/* USER CODE BEGIN Prototypes */

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __SPI_H__ */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
