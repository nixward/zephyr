# SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(settings_benchmark)

target_sources(app PRIVATE src/main.c)

if(CONFIG_ARCH_POSIX)
  # The simulated clock does not advance while code runs: time with the host clock
  target_sources(native_simulator INTERFACE src/host_clock.c)
endif()
