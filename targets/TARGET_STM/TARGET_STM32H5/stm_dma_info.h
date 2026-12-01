/* mbed Microcontroller Library
 * Copyright (c) 2016-2024 STMicroelectronics
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef MBED_OS_STM_DMA_INFO_H
#define MBED_OS_STM_DMA_INFO_H

#include "cmsis.h"
#include "stm_dma_utils.h"

// STM32h5 devices.
// On this device, the DMA channels may be chosen arbitrarily.

/// Mapping from SPI index to DMA link info for Tx
static const DMALinkInfo SPITxDMALinks[] = {
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_SPI1_TX},
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_SPI2_TX},
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_SPI3_TX}
#if defined (SPI4)
        ,{MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_SPI4_TX}
#endif
#if defined (SPI5)
        ,{MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA2_REQUEST_SPI5_TX}
#endif
#if defined (SPI6)
        ,{MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA2_REQUEST_SPI6_TX}
#endif
};

/// Mapping from SPI index to DMA link info for Rx
static const DMALinkInfo SPIRxDMALinks[] = {
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_SPI1_RX},
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_SPI2_RX},
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_SPI3_RX} // was SPI3_TX (HOREICH, 2026-12-01)
#if defined (SPI4)
        ,{MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_SPI4_RX}
#endif
#if defined (SPI5)
        ,{MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA2_REQUEST_SPI5_RX}
#endif
#if defined (SPI6)
        ,{MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA2_REQUEST_SPI6_RX}
#endif
};

/// Mapping from OSPI index to DMA link info
#ifdef OCTOSPI1
static const DMALinkInfo OSPIDMALinks[] = {
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA2_REQUEST_OCTOSPI1},
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA2_REQUEST_OCTOSPI1},
};
#endif

/// Mapping from UART index (get_uart_index(): USART1-3, UART4-5, USART6, UART7-9, LPUART1) to DMA link info for Tx (serial_dma_api.h)
static const DMALinkInfo UARTTxDMALinks[] = {
#if defined(USART1_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_USART1_TX},
#endif
#if defined(USART2_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_USART2_TX},
#endif
#if defined(USART3_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_USART3_TX},
#endif
#if defined(UART4_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_UART4_TX},
#endif
#if defined(UART5_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_UART5_TX},
#endif
#if defined(USART6_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_USART6_TX},
#endif
#if defined(UART7_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_UART7_TX},
#endif
#if defined(UART8_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_UART8_TX},
#endif
#if defined(UART9_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_UART9_TX},
#endif
#if defined(LPUART1_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_LPUART1_TX},
#endif
};

/// Mapping from UART index (get_uart_index(): USART1-3, UART4-5, USART6, UART7-9, LPUART1) to DMA link info for Rx (serial_dma_api.h)
static const DMALinkInfo UARTRxDMALinks[] = {
#if defined(USART1_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_USART1_RX},
#endif
#if defined(USART2_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_USART2_RX},
#endif
#if defined(USART3_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_USART3_RX},
#endif
#if defined(UART4_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_UART4_RX},
#endif
#if defined(UART5_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_UART5_RX},
#endif
#if defined(USART6_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_USART6_RX},
#endif
#if defined(UART7_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_UART7_RX},
#endif
#if defined(UART8_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_UART8_RX},
#endif
#if defined(UART9_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_UART9_RX},
#endif
#if defined(LPUART1_BASE)
        {MBED_ANY_GPDMA_MODULE, MBED_ANY_DMA_CHANNEL, GPDMA1_REQUEST_LPUART1_RX},
#endif
};

#endif //MBED_OS_STM_DMA_INFO_H
