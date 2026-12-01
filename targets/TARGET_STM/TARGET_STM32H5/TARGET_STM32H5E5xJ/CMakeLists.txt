# Copyright (c) 2026 HOREICH GmbH. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

add_subdirectory(TARGET_NUCLEO_H5E5ZJ EXCLUDE_FROM_ALL)

if(${MBED_TOOLCHAIN} STREQUAL "GCC_ARM")
    set(STARTUP_FILE TOOLCHAIN_GCC_ARM/startup_stm32h5e5xx.S)
endif()

add_library(mbed-stm32h5e5xj INTERFACE)

target_sources(mbed-stm32h5e5xj
    INTERFACE
        ${STARTUP_FILE}
)

target_include_directories(mbed-stm32h5e5xj
    INTERFACE
        .
)

target_link_libraries(mbed-stm32h5e5xj INTERFACE mbed-stm32h5)
