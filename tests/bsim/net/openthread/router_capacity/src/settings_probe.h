/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <stdint.h>

enum probe_op { PROBE_GET, PROBE_SET, PROBE_ADD, PROBE_DEL, PROBE_OP_COUNT };

struct probe_stats {
	uint32_t count;
	uint32_t max_us;
	uint64_t total_us;
};

#if defined(CONFIG_APP_TIMED_FLASH)
void timed_flash_flush(void);
#else
static inline void timed_flash_flush(void) {}
#endif

#if defined(CONFIG_APP_SETTINGS_PROBE)
void settings_probe_dump(void);
#else
static inline void settings_probe_dump(void) {}
#endif
