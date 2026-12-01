# Copyright (c) 2026 HOREICH GmbH
# SPDX-License-Identifier: Apache-2.0
# STM32H5E4/E5/F4/F5: one RAM bank SRAM1..SRAM5 (1.5 MB, 0x20000000), flash 4 MB
if(${MBED_TOOLCHAIN} STREQUAL "GCC_ARM")
    mbed_set_linker_script(mbed-stm32h5e5xj STM32H5Ex_STM32H5Fx.ld)
    mbed_set_linker_script(mbed-stm32h5f4xj STM32H5Ex_STM32H5Fx.ld)
endif()
