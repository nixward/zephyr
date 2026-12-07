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
};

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
	int rc;

	for (uint32_t idx = first; idx < (first + count); idx++) {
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

/* Load ctx->subtree and check that exactly the entries in expected[] are seen, each once */
static void ll_test_check_load(struct ll_test_ctx *ctx, settings_load_direct_cb cb,
			       const bool *expected, uint32_t num)
{
	int rc;

	(void)memset(ctx->seen, 0, sizeof(ctx->seen));
	ctx->count = 0U;
	rc = settings_load_subtree_direct(ctx->subtree, cb, ctx);
	zassert_equal(rc, 0, "settings_load_subtree_direct failed (%d)", rc);
	for (uint32_t idx = 0U; idx < num; idx++) {
		zassert_equal(ctx->seen[idx], expected[idx] ? 1U : 0U, "Entry %u seen %u times",
			      idx, ctx->seen[idx]);
	}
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
	const uint32_t num = 12U;
	bool expected[LL_TEST_MAX_ITEMS];
	uint32_t idx;

	settings_subsys_init();
	for (idx = 0U; idx < num; idx++) {
		ll_test_delete(ctx.subtree, idx);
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

	for (idx = 0U; idx < num; idx++) {
		ll_test_delete(ctx.subtree, idx);
	}
}

ZTEST(settings_functional, test_zms_recover_broken_linked_list)
{
	struct ll_test_ctx ctx = {.subtree = "ll_broken"};
	struct settings_hash_linked_list node;
	char name[SETTINGS_MAX_NAME_LEN];
	const uint32_t broken = 3U;
	const uint32_t added = 10U;
	const uint32_t num = 6U;
	bool expected[LL_TEST_MAX_ITEMS] = {false};
	uint32_t name_ids[LL_TEST_MAX_ITEMS];
	struct settings_zms *cf;
	struct zms_fs *fs;
	uint32_t idx;
	ssize_t len;
	int rc;

	settings_subsys_init();
	rc = settings_storage_get((void **)&fs);
	zassert_equal(rc, 0, "Can't fetch storage reference (%d)", rc);
	cf = CONTAINER_OF(settings_save_dst, struct settings_zms, cf_store);

	for (idx = 0U; idx < num; idx++) {
		ll_test_name(name, sizeof(name), ctx.subtree, idx);
		name_ids[idx] = (sys_hash32(name, strlen(name)) & ZMS_HASH_MASK) | BIT(31);
		ll_test_delete(ctx.subtree, idx);
	}
	ll_test_delete(ctx.subtree, added);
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
