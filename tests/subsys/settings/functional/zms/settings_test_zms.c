/* Copyright (c) 2024 BayLibre SAS
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/ztest.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <zephyr/settings/settings.h>
#include <zephyr/kvss/zms.h>
#include <zephyr/sys/hash_function.h>
#include <settings/settings_zms.h>
#include <settings_priv.h>

#define LL_TEST_MAX_ITEMS 64U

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

struct ll_test_ctx {
	const char *subtree;
	uint8_t seen[LL_TEST_MAX_ITEMS];
	uint32_t count;
	uint32_t step;
};

struct ll_test_keys {
	char names[16][SETTINGS_FULL_NAME_LEN];
	uint32_t count;
};

struct ll_test_nested_ctx {
	struct ll_test_ctx outer;
	struct ll_test_ctx inner;
	uint32_t inner_runs;
};

static struct settings_zms *ll_test_cf(void)
{
	return CONTAINER_OF(settings_save_dst, struct settings_zms, cf_store);
}

static uint32_t ll_test_name_id(const char *name)
{
	return (sys_hash32(name, strlen(name)) & ZMS_HASH_MASK) | BIT(31);
}

static void ll_test_name(char *buf, size_t size, const char *subtree, uint32_t idx)
{
	(void)snprintf(buf, size, "%s/k%02u", subtree, idx);
}

static uint32_t ll_test_parse(const char *key)
{
	uint32_t idx = LL_TEST_MAX_ITEMS;

	if ((sscanf(key, "k%02u", &idx) != 1) || (idx >= LL_TEST_MAX_ITEMS)) {
		return LL_TEST_MAX_ITEMS;
	}

	return idx;
}

static void ll_test_save(const char *subtree, uint32_t first, uint32_t count)
{
	char name[SETTINGS_MAX_NAME_LEN];
	uint32_t idx;
	int rc;

	for (idx = first; idx < (first + count); idx++) {
		ll_test_name(name, sizeof(name), subtree, idx);
		rc = settings_save_one(name, &idx, sizeof(idx));
		zassert_equal(rc, 0, "settings_save_one failed for %s (%d)", name, rc);
	}
}

static void ll_test_delete(const char *subtree, uint32_t idx)
{
	char name[SETTINGS_MAX_NAME_LEN];
	int rc;

	ll_test_name(name, sizeof(name), subtree, idx);
	rc = settings_delete(name);
	zassert_equal(rc, 0, "settings_delete failed for %s (%d)", name, rc);
}

static int ll_test_record(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg,
			  void *param)
{
	struct ll_test_ctx *ctx = param;
	uint32_t idx = ll_test_parse(key);
	uint32_t val = 0U;
	ssize_t rc;

	zassert_not_equal(idx, LL_TEST_MAX_ITEMS, "Unexpected key %s", key);
	zassert_equal(len, sizeof(val), "Unexpected length %zu for %s", len, key);
	rc = read_cb(cb_arg, &val, sizeof(val));
	zassert_equal(rc, (ssize_t)sizeof(val), "Failed to read %s (%zd)", key, rc);
	zassert_equal(val, idx, "Value mismatch for %s: got %u", key, val);
	ctx->seen[idx]++;
	ctx->count++;

	return 0;
}

static void ll_test_check_load(struct ll_test_ctx *ctx, settings_load_direct_cb cb,
			       const bool *expected, uint32_t num)
{
	uint32_t idx;
	int rc;

	(void)memset(ctx->seen, 0, sizeof(ctx->seen));
	ctx->count = 0U;
	rc = settings_load_subtree_direct(ctx->subtree, cb, ctx);
	zassert_equal(rc, 0, "settings_load_subtree_direct failed (%d)", rc);
	for (idx = 0U; idx < num; idx++) {
		zassert_equal(ctx->seen[idx], expected[idx] ? 1U : 0U, "Entry %u seen %u times",
			      idx, ctx->seen[idx]);
	}
}

static int ll_test_collect(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg,
			   void *param)
{
	struct ll_test_keys *keys = param;

	ARG_UNUSED(len);
	ARG_UNUSED(read_cb);
	ARG_UNUSED(cb_arg);

	if (keys->count < ARRAY_SIZE(keys->names)) {
		(void)strncpy(keys->names[keys->count], key, sizeof(keys->names[0]) - 1U);
		keys->names[keys->count][sizeof(keys->names[0]) - 1U] = '\0';
		keys->count++;
	}

	return 0;
}

static void ll_test_wipe(void)
{
	static struct ll_test_keys keys;
	uint32_t rounds = 0U;
	uint32_t i;
	int rc;

	settings_subsys_init();
	do {
		keys.count = 0U;
		(void)settings_load_subtree_direct(NULL, ll_test_collect, &keys);
		for (i = 0U; i < keys.count; i++) {
			rc = settings_delete(keys.names[i]);
			zassert_equal(rc, 0, "settings_delete failed for %s (%d)", keys.names[i],
				      rc);
		}
		rounds++;
	} while ((keys.count > 0U) && (rounds < 64U));

	zassert_equal(keys.count, 0U, "Settings left after wipe");
}

static void ll_test_reset_inner(struct ll_test_ctx *inner, const char *subtree)
{
	inner->subtree = subtree;
	(void)memset(inner->seen, 0, sizeof(inner->seen));
	inner->count = 0U;
}

/* On every fourth entry, delete the entry that follows it and the one three places ahead */
static int ll_test_delete_ahead(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg,
				void *param)
{
	struct ll_test_ctx *ctx = param;
	uint32_t idx = ll_test_parse(key);
	int rc;

	rc = ll_test_record(key, len, read_cb, cb_arg, param);
	if ((rc == 0) && ((idx % 4U) == 0U)) {
		ll_test_delete(ctx->subtree, idx + 1U);
		ll_test_delete(ctx->subtree, idx + 3U);
	}

	return rc;
}

ZTEST(settings_functional, test_zms_delete_upcoming_entries_during_load)
{
	struct ll_test_ctx ctx = {.subtree = "ll_ahead"};
	bool expected[LL_TEST_MAX_ITEMS];
	const uint32_t num = 12U;
	uint32_t idx;

	ll_test_wipe();
	for (idx = 0U; idx < num; idx++) {
		expected[idx] = true;
	}
	ll_test_save(ctx.subtree, 0U, num);

	/* A full load primes the linked list cache, when enabled */
	ll_test_check_load(&ctx, ll_test_record, expected, num);

	for (idx = 0U; idx < num; idx++) {
		expected[idx] = ((idx % 4U) == 0U) || ((idx % 4U) == 2U);
	}
	ll_test_check_load(&ctx, ll_test_delete_ahead, expected, num);
	ll_test_check_load(&ctx, ll_test_record, expected, num);

	ll_test_wipe();
}

static int ll_test_nested_after_delete_cb(const char *key, size_t len, settings_read_cb read_cb,
					  void *cb_arg, void *param)
{
	struct ll_test_nested_ctx *nc = CONTAINER_OF(param, struct ll_test_nested_ctx, outer);
	uint32_t idx = ll_test_parse(key);
	int rc;

	rc = ll_test_record(key, len, read_cb, cb_arg, &nc->outer);
	if ((rc == 0) && (idx == 0U)) {
		ll_test_delete(nc->outer.subtree, 0U);
		ll_test_reset_inner(&nc->inner, nc->outer.subtree);
		rc = settings_load_subtree_direct(nc->inner.subtree, ll_test_record, &nc->inner);
		zassert_equal(rc, 0, "Nested settings_load_subtree_direct failed (%d)", rc);
		nc->inner_runs++;
	}

	return rc;
}

static int ll_test_nested_upcoming_inner_cb(const char *key, size_t len, settings_read_cb read_cb,
					    void *cb_arg, void *param)
{
	struct ll_test_ctx *ctx = param;
	uint32_t idx = ll_test_parse(key);
	int rc;

	rc = ll_test_record(key, len, read_cb, cb_arg, ctx);
	if ((rc == 0) && (idx == 2U)) {
		ll_test_delete(ctx->subtree, 3U);
	}

	return rc;
}

static int ll_test_nested_upcoming_outer_cb(const char *key, size_t len, settings_read_cb read_cb,
					    void *cb_arg, void *param)
{
	struct ll_test_nested_ctx *nc = CONTAINER_OF(param, struct ll_test_nested_ctx, outer);
	uint32_t idx = ll_test_parse(key);
	int rc;

	rc = ll_test_record(key, len, read_cb, cb_arg, &nc->outer);
	if ((rc == 0) && (idx == 0U)) {
		ll_test_delete(nc->outer.subtree, 1U);
		ll_test_delete(nc->outer.subtree, 5U);
		ll_test_reset_inner(&nc->inner, nc->outer.subtree);
		rc = settings_load_subtree_direct(nc->inner.subtree,
						  ll_test_nested_upcoming_inner_cb, &nc->inner);
		zassert_equal(rc, 0, "Nested settings_load_subtree_direct failed (%d)", rc);
		nc->inner_runs++;
	}

	return rc;
}

static int ll_test_delete_tail_cb(const char *key, size_t len, settings_read_cb read_cb,
				    void *cb_arg, void *param)
{
	struct ll_test_ctx *ctx = param;
	uint32_t idx = ll_test_parse(key);
	int rc;

	rc = ll_test_record(key, len, read_cb, cb_arg, ctx);
	if ((rc == 0) && (idx == 0U)) {
		ll_test_delete(ctx->subtree, 1U);
	}

	return rc;
}

ZTEST(settings_functional, test_zms_nested_load_delete_upcoming_and_tail)
{
	struct ll_test_nested_ctx nc = {
		.outer = {.subtree = "ll_nest"},
	};
	bool expected[LL_TEST_MAX_ITEMS] = {false};
	const uint32_t num = 6U;
	uint32_t idx;

	/* Deleting current entry during outer load before a nested load */
	ll_test_wipe();
	ll_test_save(nc.outer.subtree, 0U, num);
	for (idx = 0U; idx < num; idx++) {
		expected[idx] = true;
	}
	ll_test_check_load(&nc.outer, ll_test_record, expected, num);
	ll_test_check_load(&nc.outer, ll_test_nested_after_delete_cb, expected, num);
	zassert_equal(nc.inner_runs, 1U, "Expected 1 nested load, got %u", nc.inner_runs);
	zassert_equal(nc.inner.seen[0], 0U, "Deleted entry 0 seen in nested load");
	for (idx = 1U; idx < num; idx++) {
		zassert_equal(nc.inner.seen[idx], 1U, "Entry %u seen %u times in nested load",
			      idx, nc.inner.seen[idx]);
	}

	/* Deleting upcoming entries and tail across outer and nested loads */
	ll_test_wipe();
	nc.inner_runs = 0U;
	ll_test_save(nc.outer.subtree, 0U, num);
	ll_test_check_load(&nc.outer, ll_test_record, expected, num);

	for (idx = 0U; idx < num; idx++) {
		expected[idx] = (idx == 0U) || (idx == 2U) || (idx == 4U);
	}
	ll_test_check_load(&nc.outer, ll_test_nested_upcoming_outer_cb, expected, num);
	zassert_equal(nc.inner_runs, 1U, "Expected 1 nested load, got %u", nc.inner_runs);
	for (idx = 0U; idx < num; idx++) {
		zassert_equal(nc.inner.seen[idx], expected[idx] ? 1U : 0U,
			      "Entry %u seen %u times in nested load", idx, nc.inner.seen[idx]);
	}

	/* Delete the tail entry from the second-to-last entry */
	ll_test_wipe();
	ll_test_save(nc.outer.subtree, 0U, 2U);
	ll_test_check_load(&nc.outer, ll_test_delete_tail_cb, (const bool[]){true, false}, 2U);
	ll_test_check_load(&nc.outer, ll_test_record, (const bool[]){true, false}, 2U);

	ll_test_wipe();
}

ZTEST(settings_functional, test_zms_recover_broken_linked_list)
{
	bool expected[LL_TEST_MAX_ITEMS] = {false};
	struct settings_hash_linked_list node;
	struct ll_test_ctx ctx = {.subtree = "ll_broken"};
	uint32_t name_ids[LL_TEST_MAX_ITEMS];
	char name[SETTINGS_MAX_NAME_LEN];
	const uint32_t broken = 3U;
	const uint32_t added = 10U;
	const uint32_t num = 6U;
	struct settings_zms *cf;
	struct zms_fs *fs;
	uint32_t idx;
	ssize_t len;
	int rc;

	ll_test_wipe();
	rc = settings_storage_get((void **)&fs);
	zassert_equal(rc, 0, "Can't fetch storage reference (%d)", rc);
	cf = ll_test_cf();

	for (idx = 0U; idx < num; idx++) {
		ll_test_name(name, sizeof(name), ctx.subtree, idx);
		name_ids[idx] = ll_test_name_id(name);
	}
	ll_test_save(ctx.subtree, 0U, num);
	ll_test_check_load(&ctx, ll_test_record, (const bool[]){true, true, true, true, true, true},
			   num);

	/* Break the linked list by removing a node in its middle */
	len = zms_read(fs, ZMS_LL_NODE_FROM_NAME_ID(name_ids[broken]), &node, sizeof(node));
	zassert_equal(len, (ssize_t)sizeof(node), "Linked list node of entry %u not found", broken);
	rc = zms_delete(fs, ZMS_LL_NODE_FROM_NAME_ID(name_ids[broken]));
	zassert_equal(rc, 0, "zms_delete failed (%d)", rc);

	/* An invalid tail makes the next save walk and recover the linked list */
	cf->last_hash_id = 0U;
	ll_test_save(ctx.subtree, added, 1U);

	/* Entries behind the broken node are dropped from the linked list */
	for (idx = 0U; idx < broken; idx++) {
		expected[idx] = true;
	}
	expected[added] = true;
	ll_test_check_load(&ctx, ll_test_record, expected, added + 1U);
	ll_test_check_load(&ctx, ll_test_record, expected, added + 1U);

	for (idx = 0U; idx < broken; idx++) {
		ll_test_delete(ctx.subtree, idx);
	}
	ll_test_delete(ctx.subtree, added);

	/* Nothing links to the dropped entries any more, remove them directly */
	for (idx = broken; idx < num; idx++) {
		(void)zms_delete(fs, ZMS_LL_NODE_FROM_NAME_ID(name_ids[idx]));
		(void)zms_delete(fs, name_ids[idx]);
		(void)zms_delete(fs, ZMS_DATA_ID_FROM_NAME(name_ids[idx]));
	}
}
ZTEST_SUITE(settings_functional, NULL, NULL, NULL, NULL, NULL);
