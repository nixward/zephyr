/* Copyright (c) 2024 BayLibre SAS
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/ztest.h>
#include <errno.h>
#include <stdio.h>
#include <zephyr/settings/settings.h>
#include <zephyr/kvss/zms.h>
#include <settings/settings_zms.h>
#include <settings_priv.h>

ZTEST(settings_functional, test_setting_storage_get)
{
	int rc;
	void *storage;
	uint32_t data = 0xdeadbeefu;

	rc = settings_storage_get(&storage);
	zassert_equal(0, rc, "Can't fetch storage reference (err=%d)", rc);
	zassert_not_null(storage, "Null reference.");

	rc = zms_write((struct zms_fs *)storage, 512, &data, sizeof(data));
	zassert_true(rc >= 0, "Can't write ZMS entry (err=%d).", rc);
}

struct cache_test_loader_ctx {
	uint32_t count;
	bool seen[64];
};

static int cache_test_direct_loader(const char *key, size_t len, settings_read_cb read_cb,
				    void *cb_arg, void *param)
{
	struct cache_test_loader_ctx *ctx = (struct cache_test_loader_ctx *)param;
	int idx = -1;
	uint32_t val = 0;
	int rc;

	if (sscanf(key, "k%02d", &idx) == 1 && idx >= 0 && idx < 64) {
		rc = read_cb(cb_arg, &val, sizeof(val));
		zassert_equal(rc, sizeof(val), "Failed to read setting value for %s", key);
		zassert_equal(val, (uint32_t)idx, "Value mismatch for %s: got %u, expected %u",
			      key, val, idx);
		ctx->seen[idx] = true;
	}
	ctx->count++;
	return 0;
}

struct cleanup_keys {
	char names[32][64];
	uint32_t count;
};

static int collect_keys_cb(const char *key, size_t len, settings_read_cb read_cb,
			   void *cb_arg, void *param)
{
	struct cleanup_keys *ctx = (struct cleanup_keys *)param;

	if (ctx->count < 32) {
		strncpy(ctx->names[ctx->count], key, sizeof(ctx->names[0]) - 1);
		ctx->names[ctx->count][sizeof(ctx->names[0]) - 1] = '\0';
		ctx->count++;
	}
	return 0;
}

static void wipe_all_settings(void)
{
	struct cleanup_keys ctx;

	do {
		ctx.count = 0;
		(void)settings_load_subtree_direct(NULL, collect_keys_cb, &ctx);
		for (uint32_t i = 0; i < ctx.count; i++) {
			(void)settings_delete(ctx.names[i]);
		}
	} while (ctx.count > 0);
}

ZTEST(settings_functional, test_zms_ll_cache_partial_and_overflow)
{
	char name[32];
	int rc;
	struct cache_test_loader_ctx ctx;
	bool expected_present[64] = {false};
	uint32_t cache_size = 0;
	uint32_t num_items;
	uint32_t expected_count;
#if defined(CONFIG_SETTINGS_ZMS_LL_CACHE)
	struct settings_zms *cf;
#endif

	settings_subsys_init();

	/* Wipe previous tests' leftover settings so we have known clean cache state */
	wipe_all_settings();

#if defined(CONFIG_SETTINGS_ZMS_LL_CACHE)
	cache_size = CONFIG_SETTINGS_ZMS_LL_CACHE_SIZE;
	cf = CONTAINER_OF(settings_save_dst, struct settings_zms, cf_store);
	zassert_equal(cf->ll_cache_next, 0, "Cache should be empty after wipe");
#endif

	/* Choose num_items to ensure cache overflows and partial list in cache */
	num_items = cache_size > 0 ? (cache_size + 10) : 15;
	zassert_true(num_items <= 50, "num_items exceeds test buffer limit");

	/* Step 1: Save items to overflow the linked-list cache */
	for (uint32_t i = 0; i < num_items; i++) {
		snprintf(name, sizeof(name), "ll_test/k%02u", i);
		uint32_t val = i;

		rc = settings_save_one(name, &val, sizeof(val));
		zassert_equal(rc, 0, "settings_save_one failed for %s (rc=%d)", name, rc);
		expected_present[i] = true;
	}

#if defined(CONFIG_SETTINGS_ZMS_LL_CACHE)
	zassert_equal(cf->ll_cache_next, cache_size,
		      "Cache should be completely full (overflowed)");
	zassert_false(cf->ll_has_changed, "Cache should not be dirty after saves");
#endif

	/* Verify all items load correctly when cache is full and partial in flash */
	memset(&ctx, 0, sizeof(ctx));
	rc = settings_load_subtree_direct("ll_test", cache_test_direct_loader, &ctx);
	zassert_equal(rc, 0, "settings_load_subtree_direct failed");
	zassert_equal(ctx.count, num_items, "Expected %u items, got %u", num_items, ctx.count);
	for (uint32_t i = 0; i < num_items; i++) {
		zassert_true(ctx.seen[i], "Item %u was not loaded", i);
	}

	/* Step 2: Delete an item in the middle of the cache (e.g., index 3) */
	snprintf(name, sizeof(name), "ll_test/k%02u", 3);
	rc = settings_delete(name);
	zassert_equal(rc, 0, "settings_delete failed for %s", name);
	expected_present[3] = false;

#if defined(CONFIG_SETTINGS_ZMS_LL_CACHE)
	if (cache_size > 3) {
		zassert_equal(cf->ll_cache_next, cache_size - 1,
			      "Cache should have shrunk by 1 on in-place delete");
	}
	zassert_false(cf->ll_has_changed,
		      "ll_has_changed must remain false on in-place cache delete");
#endif

	memset(&ctx, 0, sizeof(ctx));
	rc = settings_load_subtree_direct("ll_test", cache_test_direct_loader, &ctx);
	zassert_equal(rc, 0);
	zassert_equal(ctx.count, num_items - 1);
	for (uint32_t i = 0; i < num_items; i++) {
		zassert_equal(ctx.seen[i], expected_present[i],
			      "Mismatch for item %u after middle delete", i);
	}

	/* Step 3: Delete HEAD's immediate successor (index 0, first cached element) */
	snprintf(name, sizeof(name), "ll_test/k%02u", 0);
	rc = settings_delete(name);
	zassert_equal(rc, 0, "settings_delete failed for %s", name);
	expected_present[0] = false;

#if defined(CONFIG_SETTINGS_ZMS_LL_CACHE)
	zassert_false(cf->ll_has_changed,
		      "ll_has_changed must remain false on head cache delete");
#endif

	memset(&ctx, 0, sizeof(ctx));
	rc = settings_load_subtree_direct("ll_test", cache_test_direct_loader, &ctx);
	zassert_equal(rc, 0);
	zassert_equal(ctx.count, num_items - 2);
	for (uint32_t i = 0; i < num_items; i++) {
		zassert_equal(ctx.seen[i], expected_present[i],
			      "Mismatch for item %u after head delete", i);
	}

	/* Step 4: Delete an item BEYOND the cache (in flash only, e.g. num_items - 4) */
	expected_count = num_items - 2;
	if (num_items > cache_size) {
		uint32_t beyond_idx = num_items - 4;

		snprintf(name, sizeof(name), "ll_test/k%02u", beyond_idx);
		rc = settings_delete(name);
		zassert_equal(rc, 0, "settings_delete failed for %s", name);
		expected_present[beyond_idx] = false;
		expected_count--;

#if defined(CONFIG_SETTINGS_ZMS_LL_CACHE)
		zassert_false(cf->ll_has_changed,
			      "ll_has_changed must remain false on beyond-cache delete");
#endif

		memset(&ctx, 0, sizeof(ctx));
		rc = settings_load_subtree_direct("ll_test", cache_test_direct_loader, &ctx);
		zassert_equal(rc, 0);
		zassert_equal(ctx.count, expected_count);
		for (uint32_t i = 0; i < num_items; i++) {
			zassert_equal(ctx.seen[i], expected_present[i],
				      "Mismatch for item %u after beyond-cache delete", i);
		}
	}

	/* Step 5: Delete the very LAST element in flash (tail, where next_hash == 0) */
	uint32_t tail_idx = num_items - 1;

	snprintf(name, sizeof(name), "ll_test/k%02u", tail_idx);
	rc = settings_delete(name);
	zassert_equal(rc, 0, "settings_delete failed for tail %s", name);
	expected_present[tail_idx] = false;
	expected_count--;

#if defined(CONFIG_SETTINGS_ZMS_LL_CACHE)
	zassert_false(cf->ll_has_changed,
		      "ll_has_changed must remain false on tail delete");
#endif

	memset(&ctx, 0, sizeof(ctx));
	rc = settings_load_subtree_direct("ll_test", cache_test_direct_loader, &ctx);
	zassert_equal(rc, 0);
	zassert_equal(ctx.count, expected_count);
	for (uint32_t i = 0; i < num_items; i++) {
		zassert_equal(ctx.seen[i], expected_present[i],
			      "Mismatch for item %u after tail delete", i);
	}

	/* Step 6: Save NEW items after deletes (tests contiguous append guard) */
	uint32_t new_idx1 = 58;
	uint32_t new_idx2 = 59;

	snprintf(name, sizeof(name), "ll_test/k%02u", new_idx1);
	rc = settings_save_one(name, &new_idx1, sizeof(new_idx1));
	zassert_equal(rc, 0);
	expected_present[new_idx1] = true;

	snprintf(name, sizeof(name), "ll_test/k%02u", new_idx2);
	rc = settings_save_one(name, &new_idx2, sizeof(new_idx2));
	zassert_equal(rc, 0);
	expected_present[new_idx2] = true;

	memset(&ctx, 0, sizeof(ctx));
	rc = settings_load_subtree_direct("ll_test", cache_test_direct_loader, &ctx);
	zassert_equal(rc, 0);
	for (uint32_t i = 0; i < 64; i++) {
		zassert_equal(ctx.seen[i], expected_present[i],
			      "Mismatch for item %u after append", i);
	}

	/* Cleanup: Delete all created test settings */
	wipe_all_settings();
}

static int delete_during_load_even_cb(const char *key, size_t len, settings_read_cb read_cb,
				      void *cb_arg, void *param)
{
	struct cache_test_loader_ctx *ctx = (struct cache_test_loader_ctx *)param;
	char full_name[32];
	uint32_t val = 0U;
	int32_t idx = -1;
	ssize_t read_rc;
	int32_t rc;

	ARG_UNUSED(len);

	if ((sscanf(key, "k%02d", &idx) == 1) && (idx >= 0) && (idx < 64)) {
		read_rc = read_cb(cb_arg, &val, sizeof(val));
		zassert_equal(read_rc, (ssize_t)sizeof(val),
			      "Failed to read setting value for %s", key);
		zassert_equal(val, (uint32_t)idx,
			      "Value mismatch for %s: got %u, expected %d", key, val, idx);
		ctx->seen[idx] = true;

		if ((idx % 2) == 0) {
			snprintf(full_name, sizeof(full_name), "ll_del/k%02d", idx);
			rc = settings_delete(full_name);
			zassert_equal(rc, 0, "settings_delete failed for %s (%d)", full_name, rc);
		}
	}
	ctx->count++;
	return 0;
}

static int delete_during_load_all_cb(const char *key, size_t len, settings_read_cb read_cb,
				     void *cb_arg, void *param)
{
	struct cache_test_loader_ctx *ctx = (struct cache_test_loader_ctx *)param;
	char full_name[32];
	uint32_t val = 0U;
	int32_t idx = -1;
	ssize_t read_rc;
	int32_t rc;

	ARG_UNUSED(len);

	if ((sscanf(key, "k%02d", &idx) == 1) && (idx >= 0) && (idx < 64)) {
		read_rc = read_cb(cb_arg, &val, sizeof(val));
		zassert_equal(read_rc, (ssize_t)sizeof(val),
			      "Failed to read setting value for %s", key);
		zassert_equal(val, (uint32_t)idx,
			      "Value mismatch for %s: got %u, expected %d", key, val, idx);
		ctx->seen[idx] = true;

		snprintf(full_name, sizeof(full_name), "ll_del/k%02d", idx);
		rc = settings_delete(full_name);
		zassert_equal(rc, 0, "settings_delete failed for %s (%d)", full_name, rc);
	}
	ctx->count++;
	return 0;
}

ZTEST(settings_functional, test_zms_ll_cache_delete_during_load)
{
	const uint32_t num_items = 12U;
	struct cache_test_loader_ctx ctx;
#if defined(CONFIG_SETTINGS_ZMS_LL_CACHE)
	struct settings_zms *cf;
#endif
	char name[32];
	uint32_t idx;
	int32_t rc;

	settings_subsys_init();
	wipe_all_settings();

	for (idx = 0U; idx < num_items; idx++) {
		snprintf(name, sizeof(name), "ll_del/k%02u", idx);
		rc = settings_save_one(name, &idx, sizeof(idx));
		zassert_equal(rc, 0, "settings_save_one failed for %s (%d)", name, rc);
	}

	/* Pass 1: Delete even entries mid-load and verify no odd entries are skipped */
	memset(&ctx, 0, sizeof(ctx));
	rc = settings_load_subtree_direct("ll_del", delete_during_load_even_cb, &ctx);
	zassert_equal(rc, 0, "settings_load_subtree_direct failed (%d)", rc);
	zassert_equal(ctx.count, num_items, "Expected %u visited items, got %u",
		      num_items, ctx.count);
	for (idx = 0U; idx < num_items; idx++) {
		zassert_true(ctx.seen[idx], "Item %u was skipped during mid-load delete", idx);
	}

#if defined(CONFIG_SETTINGS_ZMS_LL_CACHE)
	cf = CONTAINER_OF(settings_save_dst, struct settings_zms, cf_store);
	zassert_false(cf->ll_has_changed, "ll_has_changed must remain false after mid-load delete");
#endif

	/* Pass 2: Delete remaining odd entries mid-load */
	memset(&ctx, 0, sizeof(ctx));
	rc = settings_load_subtree_direct("ll_del", delete_during_load_all_cb, &ctx);
	zassert_equal(rc, 0, "settings_load_subtree_direct failed (%d)", rc);
	zassert_equal(ctx.count, num_items / 2U, "Expected %u remaining items, got %u",
		      num_items / 2U, ctx.count);
	for (idx = 0U; idx < num_items; idx++) {
		zassert_equal(ctx.seen[idx], (idx % 2U) == 1U,
			      "Unexpected visibility for item %u on pass 2", idx);
	}

#if defined(CONFIG_SETTINGS_ZMS_LL_CACHE)
	zassert_false(cf->ll_has_changed, "ll_has_changed must remain false after pass 2");
	zassert_equal(cf->ll_cache_next, 0U, "Cache should be empty after deleting all entries");
#endif

	/* Pass 3: Confirm empty subtree */
	memset(&ctx, 0, sizeof(ctx));
	rc = settings_load_subtree_direct("ll_del", cache_test_direct_loader, &ctx);
	zassert_equal(rc, 0, "settings_load_subtree_direct failed (%d)", rc);
	zassert_equal(ctx.count, 0U, "Expected 0 remaining items, got %u", ctx.count);
}

ZTEST(settings_functional, test_zms_ll_cache_lazy_refill)
{
	struct cache_test_loader_ctx ctx;
	uint32_t cache_size = 0U;
#if defined(CONFIG_SETTINGS_ZMS_LL_CACHE)
	struct settings_zms *cf;
#endif
	uint32_t num_items;
	char name[32];
	uint32_t idx;
	int32_t rc;

	settings_subsys_init();
	wipe_all_settings();

#if defined(CONFIG_SETTINGS_ZMS_LL_CACHE)
	cache_size = CONFIG_SETTINGS_ZMS_LL_CACHE_SIZE;
	cf = CONTAINER_OF(settings_save_dst, struct settings_zms, cf_store);
#endif

	num_items = (cache_size > 0U) ? (cache_size + 10U) : 16U;
	zassert_true(num_items <= 50U, "num_items exceeds test buffer limit");

	for (idx = 0U; idx < num_items; idx++) {
		snprintf(name, sizeof(name), "ll_refill/k%02u", idx);
		rc = settings_save_one(name, &idx, sizeof(idx));
		zassert_equal(rc, 0, "settings_save_one failed for %s (%d)", name, rc);
	}

	/* Delete 4 entries inside the cached prefix to shrink ll_cache_next */
	for (idx = 0U; idx < 4U; idx++) {
		snprintf(name, sizeof(name), "ll_refill/k%02u", idx * 2U);
		rc = settings_delete(name);
		zassert_equal(rc, 0, "settings_delete failed for %s (%d)", name, rc);
	}

#if defined(CONFIG_SETTINGS_ZMS_LL_CACHE)
	zassert_false(cf->ll_has_changed, "ll_has_changed must remain false");
	zassert_equal(cf->ll_cache_next, cache_size - 4U,
		      "Expected cache to shrink to %u, got %u", cache_size - 4U, cf->ll_cache_next);
#endif

	/* Full traversal lazily refills cf->ll_cache back to full capacity */
	memset(&ctx, 0, sizeof(ctx));
	rc = settings_load_subtree_direct("ll_refill", cache_test_direct_loader, &ctx);
	zassert_equal(rc, 0, "settings_load_subtree_direct failed (%d)", rc);
	zassert_equal(ctx.count, num_items - 4U, "Expected %u items, got %u",
		      num_items - 4U, ctx.count);
	for (idx = 0U; idx < num_items; idx++) {
		bool expect_present = !((idx < 8U) && ((idx % 2U) == 0U));

		zassert_equal(ctx.seen[idx], expect_present,
			      "Presence mismatch for item %u", idx);
	}

#if defined(CONFIG_SETTINGS_ZMS_LL_CACHE)
	zassert_false(cf->ll_has_changed, "ll_has_changed must remain false after refill");
	zassert_equal(cf->ll_cache_next, cache_size,
		      "Expected cache to lazily refill to %u, got %u",
		      cache_size, cf->ll_cache_next);
#endif

	wipe_all_settings();
}

ZTEST_SUITE(settings_functional, NULL, NULL, NULL, NULL, NULL);
