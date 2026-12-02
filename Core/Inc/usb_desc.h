/*****************************************************************************
 * Copyright (c) 2019, Nations Technologies Inc.
 *
 * All rights reserved.
 * ****************************************************************************
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * - Redistributions of source code must retain the above copyright notice,
 * this list of conditions and the disclaimer below.
 *
 * Nations' name may not be used to endorse or promote products derived from
 * this software without specific prior written permission.
 *
 * DISCLAIMER: THIS SOFTWARE IS PROVIDED BY NATIONS "AS IS" AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NON-INFRINGEMENT ARE
 * DISCLAIMED. IN NO EVENT SHALL NATIONS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA,
 * OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
 * LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
 * NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 * ****************************************************************************/

/**
 * @file usb_desc.h
 * @author Nations
 * @version v1.0.0
 *
 * @copyright Copyright (c) 2019, Nations Technologies Inc. All rights reserved.
 */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USB_DESC_H
#define __USB_DESC_H

/* Includes ------------------------------------------------------------------*/
/* Exported types ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/
/* Exported macro ------------------------------------------------------------*/
/* Exported define -----------------------------------------------------------*/
#define USB_DEVICE_DESCRIPTOR_TYPE              0x01
#define USB_CONFIGURATION_DESCRIPTOR_TYPE       0x02
#define USB_STRING_DESCRIPTOR_TYPE              0x03
#define USB_INTERFACE_DESCRIPTOR_TYPE           0x04
#define USB_ENDPOINT_DESCRIPTOR_TYPE            0x05
#define USB_INTERFACE_ASSOCIATION_DESCRIPTOR_TYPE 0x0B

#define VIRTUAL_COM_PORT_DATA_SIZE              64
#define VIRTUAL_COM_PORT_INT_SIZE               8

#define VIRTUAL_COM_PORT_SIZ_DEVICE_DESC        18
/* 9 (config) + 8 + 35 (CDC: comm+data) + 8 + 23 (vendor) */
#define VIRTUAL_COM_PORT_SIZ_CONFIG_DESC        106
#define VIRTUAL_COM_PORT_SIZ_STRING_LANGID      4
#define VIRTUAL_COM_PORT_SIZ_STRING_VENDOR      22
#define VIRTUAL_COM_PORT_SIZ_STRING_PRODUCT     38    /* "CyberBeast CANable" = 18 chars */
#define VIRTUAL_COM_PORT_SIZ_STRING_SERIAL      50    /* UID: 24 hex chars * 2 + 2 */
#define VIRTUAL_COM_PORT_SIZ_STRING_COM_INTFC   48
#define VIRTUAL_COM_PORT_SIZ_STRING_NATIVE_INTFC 62
#define VIRTUAL_COM_PORT_SIZ_STRING_COM_INTFC_ABBR 18
#define VIRTUAL_COM_PORT_SIZ_STRING_NATIVE_INTFC_ABBR 22

#define STANDARD_ENDPOINT_DESC_SIZE             0x09

/* Exported functions ------------------------------------------------------- */
extern const uint8_t Virtual_Com_Port_DeviceDescriptor[VIRTUAL_COM_PORT_SIZ_DEVICE_DESC];
extern const uint8_t Virtual_Com_Port_ConfigDescriptor[VIRTUAL_COM_PORT_SIZ_CONFIG_DESC];

extern const uint8_t Virtual_Com_Port_StringLangID[VIRTUAL_COM_PORT_SIZ_STRING_LANGID];
extern const uint8_t Virtual_Com_Port_StringVendor[VIRTUAL_COM_PORT_SIZ_STRING_VENDOR];
extern const uint8_t Virtual_Com_Port_StringProduct[VIRTUAL_COM_PORT_SIZ_STRING_PRODUCT];
extern uint8_t Virtual_Com_Port_StringSerial[VIRTUAL_COM_PORT_SIZ_STRING_SERIAL];
extern uint8_t Virtual_Com_Port_StringComIntfc[VIRTUAL_COM_PORT_SIZ_STRING_COM_INTFC];
extern uint8_t Virtual_Com_Port_StringNativeIntfc[VIRTUAL_COM_PORT_SIZ_STRING_NATIVE_INTFC];
extern uint8_t Virtual_Com_Port_StringComIntfcAbbr[VIRTUAL_COM_PORT_SIZ_STRING_COM_INTFC_ABBR];
extern uint8_t Virtual_Com_Port_StringNativeIntfcAbbr[VIRTUAL_COM_PORT_SIZ_STRING_NATIVE_INTFC_ABBR];

/* 用芯片 96 位 UID 生成 24 位十六进制序列号；必须在 USB_Init() 之前调用。 */
void Virtual_Com_Port_BuildSerial(void);

#endif /* __USB_DESC_H */

