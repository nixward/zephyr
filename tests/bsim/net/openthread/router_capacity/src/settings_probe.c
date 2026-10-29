/*
 * Times every OpenThread platform settings call via -Wl,--wrap.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <openthread/instance.h>
#include <openthread/platform/settings.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "settings_probe.h"

LOG_MODULE_REGISTER(settings_probe, LOG_LEVEL_INF);

otError __real_otPlatSettingsGet(otInstance *aInstance, uint16_t aKey, int aIndex,
				 uint8_t *aValue, uint16_t *aValueLength);
otError __real_otPlatSettingsSet(otInstance *aInstance, uint16_t aKey,
				 const uint8_t *aValue, uint16_t aValueLength);
otError __real_otPlatSettingsAdd(otInstance *aInstance, uint16_t aKey,
				 const uint8_t *aValue, uint16_t aValueLength);
otError __real_otPlatSettingsDelete(otInstance *aInstance, uint16_t aKey, int aIndex);

static struct probe_stats stats[PROBE_OP_COUNT];
static uint64_t last_dump_total_us;
static const char *const names[PROBE_OP_COUNT] = {"get", "set", "add", "del"};

#if defined(CONFIG_ARCH_POSIX)
#include <nsi_hw_scheduler.h>
static uint64_t now_us(void)
{
	return nsi_hws_get_time();
}
#else
static uint64_t now_us(void)
{
	return k_cyc_to_us_floor64(k_cycle_get_64());
}
#endif

static void done(enum probe_op op, uint64_t start, uint16_t key, otError err)
{
	uint32_t us;
	struct probe_stats *s = &stats[op];

	timed_flash_flush();
	us = (uint32_t)(now_us() - start);

	s->count++;
	s->total_us += us;
	s->max_us = MAX(s->max_us, us);
	if (us >= CONFIG_APP_SETTINGS_PROBE_LOG_US) {
		LOG_WRN("SLOW %s key=0x%04x %u us err=%d", names[op], key, us, err);
	}
}

otError __wrap_otPlatSettingsGet(otInstance *i, uint16_t k, int idx, uint8_t *v,
				 uint16_t *l)
{
	uint64_t s;
	otError e;

	timed_flash_flush();
	s = now_us();
	e = __real_otPlatSettingsGet(i, k, idx, v, l);
	done(PROBE_GET, s, k, e);
	return e;
}

otError __wrap_otPlatSettingsSet(otInstance *i, uint16_t k, const uint8_t *v,
				 uint16_t l)
{
	uint64_t s;
	otError e;

	timed_flash_flush();
	s = now_us();
	e = __real_otPlatSettingsSet(i, k, v, l);
	done(PROBE_SET, s, k, e);
	return e;
}

otError __wrap_otPlatSettingsAdd(otInstance *i, uint16_t k, const uint8_t *v,
				 uint16_t l)
{
	uint64_t s;
	otError e;

	timed_flash_flush();
	s = now_us();
	e = __real_otPlatSettingsAdd(i, k, v, l);
	done(PROBE_ADD, s, k, e);
	return e;
}

otError __wrap_otPlatSettingsDelete(otInstance *i, uint16_t k, int idx)
{
	uint64_t s;
	otError e;

	timed_flash_flush();
	s = now_us();
	e = __real_otPlatSettingsDelete(i, k, idx);
	done(PROBE_DEL, s, k, e);
	return e;
}

void settings_probe_dump(void)
{
	uint64_t sum_us = 0;

	for (int op = 0; op < PROBE_OP_COUNT; op++) {
		const struct probe_stats *s = &stats[op];

		sum_us += s->total_us;
		LOG_INF("STATS %s n=%u avg=%u us max=%u us total=%llu us", names[op],
			s->count, s->count ? (uint32_t)(s->total_us / s->count) : 0,
			s->max_us, s->total_us);
	}
	LOG_INF("STATS step delta_us=%llu total_us=%llu", sum_us - last_dump_total_us,
		sum_us);
	last_dump_total_us = sum_us;
}
