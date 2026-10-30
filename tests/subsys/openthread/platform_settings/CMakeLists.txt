# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(openthread_platform_settings_test)

zephyr_library_include_directories(
  ${ZEPHYR_BASE}/../modules/lib/openthread/include
  ${ZEPHYR_BASE}/modules/openthread/include
  ${ZEPHYR_BASE}/modules/openthread/platform
)

target_sources(app PRIVATE
  src/main.c
  ${ZEPHYR_BASE}/modules/openthread/platform/settings.c
)
