# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.20.0)

# App-local DT bindings (app,timed-flash)
list(APPEND DTS_ROOT ${CMAKE_CURRENT_SOURCE_DIR})

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(ot_router_capacity)

if(DEFINED BSIM_COMPONENTS_PATH)
  zephyr_include_directories(
    ${BSIM_COMPONENTS_PATH}/libUtilv1/src/
    ${BSIM_COMPONENTS_PATH}/libPhyComv1/src/
  )
endif()

target_sources(app PRIVATE src/main.c)
target_sources_ifdef(CONFIG_APP_TIMED_FLASH app PRIVATE src/timed_flash.c)

if(CONFIG_APP_SETTINGS_PROBE)
  target_sources(app PRIVATE src/settings_probe.c)
  # Intercept OpenThread platform settings calls (OT core -> Zephyr platform)
  foreach(fn otPlatSettingsGet otPlatSettingsSet otPlatSettingsAdd otPlatSettingsDelete)
    zephyr_ld_options(-Wl,--wrap=${fn})
  endforeach()
endif()
