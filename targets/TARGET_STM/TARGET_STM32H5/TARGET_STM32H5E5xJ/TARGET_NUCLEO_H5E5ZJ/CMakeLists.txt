# Copyright (c) 2026 ARM Limited. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

add_library(mbed-nucleo-h5e5zj INTERFACE)

target_sources(mbed-nucleo-h5e5zj
    INTERFACE
        PeripheralPins.c
)

target_include_directories(mbed-nucleo-h5e5zj
    INTERFACE
        .
)

target_link_libraries(mbed-nucleo-h5e5zj INTERFACE mbed-stm32h5e5xj)
