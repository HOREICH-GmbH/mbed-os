# Copyright (c) 2026 HOREICH GmbH. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

if(${MBED_TOOLCHAIN} STREQUAL "GCC_ARM")
    set(STARTUP_FILE TOOLCHAIN_GCC_ARM/startup_stm32h5f4xx.S)
endif()

add_library(mbed-stm32h5f4xj INTERFACE)

target_sources(mbed-stm32h5f4xj
    INTERFACE
        ${STARTUP_FILE}
)

target_include_directories(mbed-stm32h5f4xj
    INTERFACE
        .
)

target_link_libraries(mbed-stm32h5f4xj INTERFACE mbed-stm32h5)
