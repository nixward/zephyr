/*
 * OpenThread router capacity test.
 * Router: logs each change in child count plus settings timing stats.
 * MTD:    logs time-to-attach, or a timeout failure.
 * Output lines prefixed "RESULT" are parsed by run_bsim.sh.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <stdio.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <openthread.h>
#include <openthread/thread.h>
#if defined(CONFIG_OPENTHREAD_FTD)
#include <openthread/thread_ftd.h>
#endif

#include "settings_probe.h"

LOG_MODULE_REGISTER(ot_capacity, LOG_LEVEL_INF);

#define POLL_MS 50

static const char *role_str(otDeviceRole r)
{
	return otThreadDeviceRoleToString(r);
}

#if defined(CONFIG_APP_ROLE_ROUTER)
static void preload_settings(void)
{
#if defined(CONFIG_APP_SETTINGS_PRELOAD_COUNT) && (CONFIG_APP_SETTINGS_PRELOAD_COUNT > 0)
	uint8_t buf[CONFIG_APP_SETTINGS_PRELOAD_SIZE];
	char key[20];
	int64_t t0;
	int err;

	err = settings_subsys_init();
	if (err) {
		LOG_ERR("settings_subsys_init failed: %d", err);
		return;
	}

	t0 = k_uptime_get();
	for (int i = 0; i < CONFIG_APP_SETTINGS_PRELOAD_COUNT; i++) {
		memset(buf, (uint8_t)(0xA0U ^ (uint8_t)i), sizeof(buf));
		snprintf(key, sizeof(key), "pre/%04d", i);
		err = settings_save_one(key, buf, sizeof(buf));
		if (err) {
			LOG_ERR("preload %s failed: %d", key, err);
			break;
		}
	}
	LOG_INF("RESULT router preloaded count=%d size=%d ms=%lld",
		CONFIG_APP_SETTINGS_PRELOAD_COUNT,
		CONFIG_APP_SETTINGS_PRELOAD_SIZE,
		k_uptime_get() - t0);
#endif
}

static int child_count(otInstance *ot)
{
	int n = 0;
	otChildInfo info;
	uint16_t max = otThreadGetMaxAllowedChildren(ot);

	for (uint16_t i = 0; i < max; i++) {
		if (otThreadGetChildInfoByIndex(ot, i, &info) == OT_ERROR_NONE &&
		    info.mIsStateRestoring == false) {
			n++;
		}
	}
	return n;
}

static void run(otInstance *ot)
{
	otDeviceRole last_role = OT_DEVICE_ROLE_DISABLED;
	int last_children = -1;

	openthread_mutex_lock();
	preload_settings();
	openthread_mutex_unlock();

	while (true) {
		otDeviceRole role;
		int children;

		openthread_mutex_lock();
		role = otThreadGetDeviceRole(ot);
		children = child_count(ot);
		openthread_mutex_unlock();

		if (role != last_role) {
			LOG_INF("RESULT router role=%s t=%lld",
				role_str(role), k_uptime_get());
			last_role = role;
		}
		if (children != last_children) {
			LOG_INF("RESULT router children=%d t=%lld",
				children, k_uptime_get());
			settings_probe_dump();
			last_children = children;
		}
		k_msleep(POLL_MS);
	}
}
#else
#if defined(CONFIG_SOC_SERIES_BSIM_NRFXX)
#include "bsim_args_runner.h"

static unsigned int mtd_device_nbr(void)
{
	return bsim_args_get_global_device_nbr();
}

static uint32_t join_delay_ms(void)
{
	/* Device 0 is the router; MTD n joins at base + (n - 1) * stagger. */
	unsigned int n = mtd_device_nbr();

	return CONFIG_APP_JOIN_DELAY_MS +
	       (n > 0 ? n - 1 : 0) * CONFIG_APP_JOIN_STAGGER_MS;
}
#else
static unsigned int mtd_device_nbr(void)
{
	return 1;
}

static uint32_t join_delay_ms(void)
{
	return CONFIG_APP_JOIN_DELAY_MS;
}
#endif

static int64_t attach_start_ms;
static int64_t parent_resp_ms = -1;

static void on_parent_response(otThreadParentResponseInfo *info, void *ctx)
{
	ARG_UNUSED(info);
	ARG_UNUSED(ctx);

	if (parent_resp_ms < 0) {
		parent_resp_ms = k_uptime_get() - attach_start_ms;
		LOG_INF("RESULT mtd parent_resp ms=%lld", parent_resp_ms);
	}
}

static void run(otInstance *ot)
{
	uint32_t delay = join_delay_ms();
	int err;
	int64_t start;
	bool attached = false;
	bool detaching = false;
	bool reported_timeout = false;

	LOG_INF("RESULT mtd join_delay ms=%u", delay);
	k_msleep(delay);
	openthread_mutex_lock();
	attach_start_ms = k_uptime_get();
	otThreadRegisterParentResponseCallback(ot, on_parent_response, NULL);
	err = openthread_run();
	openthread_mutex_unlock();

	if (err) {
		LOG_ERR("RESULT mtd openthread_run failed err=%d", err);
		return;
	}

	start = attach_start_ms;

	while (true) {
		otDeviceRole role;
		int64_t dt;

		openthread_mutex_lock();
		role = otThreadGetDeviceRole(ot);
		openthread_mutex_unlock();
		dt = k_uptime_get() - start;

		if (!attached && !detaching && role == OT_DEVICE_ROLE_CHILD) {
			LOG_INF("RESULT mtd attached ms=%lld parent_resp_ms=%lld",
				dt, parent_resp_ms);
			attached = true;
			if (IS_ENABLED(CONFIG_APP_ODD_MTD_DETACH) &&
			    (mtd_device_nbr() & 1U) != 0U) {
				k_msleep(POLL_MS * 2);
				openthread_mutex_lock();
				(void)otThreadDetachGracefully(ot, NULL, NULL);
				openthread_mutex_unlock();
				detaching = true;
			}
		} else if (detaching && attached && role != OT_DEVICE_ROLE_CHILD) {
			LOG_INF("RESULT mtd odd_detached role=%s ms=%lld",
				role_str(role), dt);
			attached = false;
		} else if (!detaching && attached && role != OT_DEVICE_ROLE_CHILD) {
			LOG_WRN("RESULT mtd detached role=%s ms=%lld",
				role_str(role), dt);
			attached = false;
		} else if (!attached && !detaching && !reported_timeout &&
			   dt > CONFIG_APP_ATTACH_TIMEOUT_MS) {
			LOG_ERR("RESULT mtd timeout ms=%lld parent_resp_ms=%lld",
				dt, parent_resp_ms);
			reported_timeout = true;
		}
		k_msleep(POLL_MS);
	}
}
#endif

int main(void)
{
	otInstance *ot = openthread_get_default_instance();

	LOG_INF("ot_capacity start (%s)",
		IS_ENABLED(CONFIG_APP_ROLE_ROUTER) ? "router" : "mtd");
	run(ot);
	return 0;
}
