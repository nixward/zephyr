/*
 * Copyright (c) 2018 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "settings_test.h"
#include "settings/settings_fcb.h"
#include <misc/printk.h>

static struct flash_sector settings_fcb_area[CONFIG_SETTINGS_FCB_NUM_AREAS + 1];

static struct settings_fcb config_init_settings_fcb = {
	.cf_fcb.f_magic = CONFIG_SETTINGS_FCB_MAGIC,
	.cf_fcb.f_sectors = settings_fcb_area,
};

void test_config_write_retry_after_compress(void)
{
	int rc;
	int i;
	u32_t val32_prev;
	u32_t cnt = CONFIG_SETTINGS_FCB_NUM_AREAS + 1;

	rc = flash_area_get_sectors(DT_FLASH_AREA_STORAGE_ID, &cnt,
				    settings_fcb_area);
	if (rc != 0 && rc != -ENOMEM) {
		k_panic();
	}

	config_init_settings_fcb.cf_fcb.f_sector_cnt = cnt;

	config_wipe_srcs();
	config_wipe_fcb(settings_fcb_area, ARRAY_SIZE(settings_fcb_area));

	rc = settings_fcb_src(&config_init_settings_fcb);
	zassert_true(rc == 0, "can't register FCB as configuration source");

	rc = settings_fcb_dst(&config_init_settings_fcb);
	zassert_true(rc == 0,
		     "can't register FCB as configuration destination");

	rc = settings_save();
	zassert_true(rc == 0, "fcb write error");

	val32 = 0;

	for (i = 0; i < (48 * 184); i++) {
		rc = settings_save_one("hello/val32", &val32, sizeof(val32));
		zassert_true(rc == 0, "fcb write error");
		printk("val32=%u\n", val32);
		val32_prev = val32;

		rc = settings_load();
		zassert_true(rc == 0, "fs redout error");
		zassert_true(val32 == val32_prev, "write retry missed");

		val32++;
	}
}

