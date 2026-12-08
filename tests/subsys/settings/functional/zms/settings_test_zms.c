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

#ifdef CONFIG_SETTINGS_ZMS_LL_CACHE
#define LL_TEST_CACHE_SIZE CONFIG_SETTINGS_ZMS_LL_CACHE_SIZE
#else
#define LL_TEST_CACHE_SIZE 0U
#endif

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
	/* Handlers that delete entries act on every step-th entry */
	uint32_t step;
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

/* Check that the linked list cache is valid and holds num nodes */
static void ll_test_check_cache(uint32_t num)
{
#ifdef CONFIG_SETTINGS_ZMS_LL_CACHE
	struct settings_zms *cf = ll_test_cf();

	zassert_false(cf->ll_has_changed, "Linked list cache marked stale");
	zassert_equal(cf->ll_cache_next, num, "Expected %u cached nodes, got %zu", num,
		      cf->ll_cache_next);
#else
	ARG_UNUSED(num);
#endif /* CONFIG_SETTINGS_ZMS_LL_CACHE */
}

/* Number of cached nodes after a full load of a linked list holding num entries:
 * the head and every entry but the tail, up to the cache size.
 */
static uint32_t ll_test_cached(uint32_t num)
{
	return MIN(num, LL_TEST_CACHE_SIZE);
}

struct ll_test_keys {
	char names[16][SETTINGS_FULL_NAME_LEN];
	uint32_t count;
};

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

/* Delete every setting so that the linked list only holds its head */
static void ll_test_wipe(void)
{
	static struct ll_test_keys keys;
	uint32_t rounds = 0U;
	int rc;

	settings_subsys_init();
	do {
		keys.count = 0U;
		(void)settings_load_subtree_direct(NULL, ll_test_collect, &keys);
		for (uint32_t i = 0U; i < keys.count; i++) {
			rc = settings_delete(keys.names[i]);
			zassert_equal(rc, 0, "settings_delete failed for %s (%d)", keys.names[i],
				      rc);
		}
		rounds++;
	} while ((keys.count > 0U) && (rounds < 64U));

	zassert_equal(keys.count, 0U, "Settings left after wipe");
	ll_test_check_cache(0U);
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
	cf = ll_test_cf();

	for (idx = 0U; idx < num; idx++) {
		ll_test_name(name, sizeof(name), ctx.subtree, idx);
		name_ids[idx] = ll_test_name_id(name);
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

ZTEST(settings_functional, test_zms_ll_cache_partial_and_overflow)
{
	struct ll_test_ctx ctx = {.subtree = "ll_test"};
	const uint32_t num = (LL_TEST_CACHE_SIZE > 0U) ? (LL_TEST_CACHE_SIZE + 10U) : 15U;
	const uint32_t beyond = num - 4U;
	const uint32_t tail = num - 1U;
	const uint32_t new_first = 58U;
	bool expected[LL_TEST_MAX_ITEMS] = {false};
	uint32_t remaining = num;
	uint32_t idx;

	zassert_true(num <= new_first, "Too many entries for this test");
	ll_test_wipe();

	/* Overflow the cache: only the start of the linked list is cached */
	ll_test_save(ctx.subtree, 0U, num);
	for (idx = 0U; idx < num; idx++) {
		expected[idx] = true;
	}
	ll_test_check_cache(ll_test_cached(num));
	ll_test_check_load(&ctx, ll_test_record, expected, LL_TEST_MAX_ITEMS);

	/* Delete a cached entry in the middle, the cache shrinks in place */
	ll_test_delete(ctx.subtree, 3U);
	expected[3] = false;
	remaining--;
	ll_test_check_cache(ll_test_cached(num) - ((LL_TEST_CACHE_SIZE > 0U) ? 1U : 0U));
	ll_test_check_load(&ctx, ll_test_record, expected, LL_TEST_MAX_ITEMS);
	ll_test_check_cache(ll_test_cached(remaining));

	/* Delete the first entry, linked from the head */
	ll_test_delete(ctx.subtree, 0U);
	expected[0] = false;
	remaining--;
	ll_test_check_load(&ctx, ll_test_record, expected, LL_TEST_MAX_ITEMS);
	ll_test_check_cache(ll_test_cached(remaining));

	/* Delete an entry beyond the cached run */
	ll_test_delete(ctx.subtree, beyond);
	expected[beyond] = false;
	remaining--;
	ll_test_check_cache(ll_test_cached(remaining));
	ll_test_check_load(&ctx, ll_test_record, expected, LL_TEST_MAX_ITEMS);

	/* Delete the tail */
	ll_test_delete(ctx.subtree, tail);
	expected[tail] = false;
	remaining--;
	ll_test_check_load(&ctx, ll_test_record, expected, LL_TEST_MAX_ITEMS);
	ll_test_check_cache(ll_test_cached(remaining));

	/* Append after the deletes */
	ll_test_save(ctx.subtree, new_first, 2U);
	expected[new_first] = true;
	expected[new_first + 1U] = true;
	remaining += 2U;
	ll_test_check_load(&ctx, ll_test_record, expected, LL_TEST_MAX_ITEMS);
	ll_test_check_cache(ll_test_cached(remaining));

	ll_test_wipe();
}

/* Delete the entry being loaded */
static int ll_test_delete_current(const char *key, size_t len, settings_read_cb read_cb,
				  void *cb_arg, void *param)
{
	struct ll_test_ctx *ctx = param;
	uint32_t idx = ll_test_parse(key);
	int rc;

	rc = ll_test_record(key, len, read_cb, cb_arg, param);
	if ((rc == 0) && ((idx % ctx->step) == 0U)) {
		ll_test_delete(ctx->subtree, idx);
	}

	return rc;
}

ZTEST(settings_functional, test_zms_ll_cache_delete_current_during_load)
{
	struct ll_test_ctx ctx = {.subtree = "ll_del", .step = 2U};
	const uint32_t num = 12U;
	bool expected[LL_TEST_MAX_ITEMS] = {false};
	uint32_t idx;

	ll_test_wipe();
	ll_test_save(ctx.subtree, 0U, num);
	for (idx = 0U; idx < num; idx++) {
		expected[idx] = true;
	}

	/* Every entry is still visited when the even ones are deleted as they load */
	ll_test_check_load(&ctx, ll_test_delete_current, expected, num);
	ll_test_check_cache(ll_test_cached(num / 2U));

	for (idx = 0U; idx < num; idx++) {
		expected[idx] = ((idx % 2U) == 1U);
	}
	ll_test_check_load(&ctx, ll_test_record, expected, num);

	/* Delete the remaining entries as they load */
	ctx.step = 1U;
	ll_test_check_load(&ctx, ll_test_delete_current, expected, num);
	ll_test_check_cache(0U);

	ll_test_check_load(&ctx, ll_test_record, (const bool[]){false}, 1U);
	zassert_equal(ctx.count, 0U, "Expected no entries, got %u", ctx.count);
}

/* On every third entry, delete the entry loaded two steps before */
static int ll_test_delete_behind(const char *key, size_t len, settings_read_cb read_cb,
				 void *cb_arg, void *param)
{
	struct ll_test_ctx *ctx = param;
	uint32_t idx = ll_test_parse(key);
	int rc;

	rc = ll_test_record(key, len, read_cb, cb_arg, param);
	if ((rc == 0) && ((idx % 3U) == 2U)) {
		ll_test_delete(ctx->subtree, idx - 2U);
	}

	return rc;
}

ZTEST(settings_functional, test_zms_ll_cache_delete_visited_during_load)
{
	struct ll_test_ctx ctx = {.subtree = "ll_back"};
	const uint32_t num = 12U;
	bool expected[LL_TEST_MAX_ITEMS] = {false};
	uint32_t idx;

	ll_test_wipe();
	ll_test_save(ctx.subtree, 0U, num);
	for (idx = 0U; idx < num; idx++) {
		expected[idx] = true;
	}

	/* Deleting entries already loaded shifts the cache under the load */
	ll_test_check_load(&ctx, ll_test_delete_behind, expected, num);

	for (idx = 0U; idx < num; idx++) {
		expected[idx] = ((idx % 3U) != 0U);
	}
	ll_test_check_load(&ctx, ll_test_record, expected, num);
	ll_test_check_cache(ll_test_cached(num - (num / 3U)));

	ll_test_wipe();
}

ZTEST(settings_functional, test_zms_ll_cache_lazy_refill)
{
	struct ll_test_ctx ctx = {.subtree = "ll_refill"};
	const uint32_t num = (LL_TEST_CACHE_SIZE > 0U) ? (LL_TEST_CACHE_SIZE + 10U) : 16U;
	bool expected[LL_TEST_MAX_ITEMS] = {false};
	uint32_t idx;

	ll_test_wipe();
	ll_test_save(ctx.subtree, 0U, num);
	for (idx = 0U; idx < num; idx++) {
		expected[idx] = !((idx < 8U) && ((idx % 2U) == 0U));
	}

	/* Delete 4 cached entries, leaving room in the cache */
	for (idx = 0U; idx < 4U; idx++) {
		ll_test_delete(ctx.subtree, idx * 2U);
	}
	ll_test_check_cache(ll_test_cached(num) - ((LL_TEST_CACHE_SIZE > 0U) ? 4U : 0U));

	/* A full load refills the cache from flash */
	ll_test_check_load(&ctx, ll_test_record, expected, num);
	ll_test_check_cache(ll_test_cached(num - 4U));

	ll_test_wipe();
}

ZTEST(settings_functional, test_zms_ll_cache_refill_up_to_tail)
{
	struct ll_test_ctx ctx = {.subtree = "ll_short"};
	const uint32_t num = (LL_TEST_CACHE_SIZE > 0U) ? (LL_TEST_CACHE_SIZE + 3U) : 11U;
	bool expected[LL_TEST_MAX_ITEMS] = {false};
	uint32_t idx;

	ll_test_wipe();
	ll_test_save(ctx.subtree, 0U, num);
	for (idx = 0U; idx < num; idx++) {
		expected[idx] = !((idx < 8U) && ((idx % 2U) == 0U));
	}

	/* Delete 4 cached entries: the rest of the linked list now fits in the cache */
	for (idx = 0U; idx < 4U; idx++) {
		ll_test_delete(ctx.subtree, idx * 2U);
	}

	/* A full load caches every node but the tail */
	ll_test_check_load(&ctx, ll_test_record, expected, num);
	ll_test_check_cache(ll_test_cached(num - 4U));

	/* So that the next save caches the previous tail */
	ll_test_save(ctx.subtree, num, 1U);
	expected[num] = true;
	ll_test_check_cache(ll_test_cached(num - 3U));
	ll_test_check_load(&ctx, ll_test_record, expected, num + 1U);

	ll_test_wipe();
}

/* These names have the same hash with the default murmur3 hash function */
static const char *const ll_test_coll_names[] = {"ll_coll/4121", "ll_coll/6064"};

static int ll_test_record_coll(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg,
			       void *param)
{
	struct ll_test_ctx *ctx = param;

	ARG_UNUSED(len);
	ARG_UNUSED(read_cb);
	ARG_UNUSED(cb_arg);

	for (uint32_t i = 0U; i < ARRAY_SIZE(ll_test_coll_names); i++) {
		if (strcmp(key, &ll_test_coll_names[i][strlen("ll_coll/")]) == 0) {
			ctx->seen[i]++;
		}
	}
	ctx->count++;

	return 0;
}

ZTEST(settings_functional, test_zms_delete_highest_collision)
{
	struct ll_test_ctx ctx = {.subtree = "ll_coll"};
	struct settings_zms *cf = ll_test_cf();
	uint32_t val = 0U;
	int rc;

	settings_subsys_init();
	if ((ll_test_name_id(ll_test_coll_names[0]) & ZMS_HASH_MASK) !=
	    (ll_test_name_id(ll_test_coll_names[1]) & ZMS_HASH_MASK)) {
		ztest_test_skip();
	}

	for (uint32_t i = 0U; i < ARRAY_SIZE(ll_test_coll_names); i++) {
		rc = settings_delete(ll_test_coll_names[i]);
		zassert_equal(rc, 0, "settings_delete failed (%d)", rc);
	}
	for (uint32_t i = 0U; i < ARRAY_SIZE(ll_test_coll_names); i++) {
		rc = settings_save_one(ll_test_coll_names[i], &val, sizeof(val));
		zassert_equal(rc, 0, "settings_save_one failed (%d)", rc);
	}
	zassert_true(cf->hash_collision_num >= 1U, "Hash collision not detected");
	ll_test_check_load(&ctx, ll_test_record_coll, (const bool[]){true, true}, 2U);

	/* Deleting the entry with the highest collision number lowers hash_collision_num */
	rc = settings_delete(ll_test_coll_names[1]);
	zassert_equal(rc, 0, "settings_delete failed (%d)", rc);
	ll_test_check_load(&ctx, ll_test_record_coll, (const bool[]){true, false}, 2U);
	if (IS_ENABLED(CONFIG_SETTINGS_ZMS_LL_CACHE)) {
		zassert_equal(cf->hash_collision_num, 0U, "hash_collision_num not recomputed");
	}

	rc = settings_delete(ll_test_coll_names[0]);
	zassert_equal(rc, 0, "settings_delete failed (%d)", rc);
	ll_test_check_load(&ctx, ll_test_record_coll, (const bool[]){false, false}, 2U);
}

struct ll_test_nested_ctx {
	struct ll_test_ctx outer;
	struct ll_test_ctx inner;
	uint32_t inner_runs;
};

static void ll_test_reset_inner(struct ll_test_ctx *inner, const char *subtree)
{
	inner->subtree = subtree;
	(void)memset(inner->seen, 0, sizeof(inner->seen));
	inner->count = 0U;
}

/* Delete k00 during the outer load and run a nested load before resuming */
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

ZTEST(settings_functional, test_zms_nested_load_after_delete)
{
	const uint32_t num = 6U;
	struct ll_test_nested_ctx nc = {
		.outer = {.subtree = "ll_nested"},
	};
	bool expected[LL_TEST_MAX_ITEMS] = {false};
	uint32_t idx;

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

	expected[0] = false;
	ll_test_check_load(&nc.outer, ll_test_record, expected, num);
	ll_test_check_cache(ll_test_cached(num - 1U));

	ll_test_wipe();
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
	const uint32_t num = 6U;
	struct ll_test_nested_ctx nc = {
		.outer = {.subtree = "ll_nest2"},
	};
	bool expected[LL_TEST_MAX_ITEMS] = {false};
	uint32_t idx;

	ll_test_wipe();
	ll_test_save(nc.outer.subtree, 0U, num);
	for (idx = 0U; idx < num; idx++) {
		expected[idx] = true;
	}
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

struct ll_test_coll_nested_ctx {
	struct ll_test_ctx outer;
	struct ll_test_ctx inner;
	uint8_t outer_coll[ARRAY_SIZE(ll_test_coll_names)];
	uint8_t inner_coll[ARRAY_SIZE(ll_test_coll_names)];
	uint32_t inner_runs;
};

static int ll_test_coll_match_and_record(const char *key, size_t len, settings_read_cb read_cb,
					 void *cb_arg, struct ll_test_ctx *ctx, uint8_t *coll_seen,
					 uint32_t *coll_idx)
{
	uint32_t val = 0U;
	ssize_t rrc;

	for (uint32_t i = 0U; i < ARRAY_SIZE(ll_test_coll_names); i++) {
		if (strcmp(key, &ll_test_coll_names[i][strlen("ll_coll/")]) == 0) {
			zassert_equal(len, sizeof(val), "Unexpected length %zu for %s", len, key);
			rrc = read_cb(cb_arg, &val, sizeof(val));
			zassert_equal(rrc, (ssize_t)sizeof(val), "Failed to read %s (%zd)", key,
				      rrc);
			coll_seen[i]++;
			ctx->count++;
			*coll_idx = i;
			return 0;
		}
	}

	*coll_idx = ARRAY_SIZE(ll_test_coll_names);
	return ll_test_record(key, len, read_cb, cb_arg, ctx);
}

static int ll_test_coll_nested_inner_cb(const char *key, size_t len, settings_read_cb read_cb,
					void *cb_arg, void *param)
{
	struct ll_test_coll_nested_ctx *cnc = param;
	uint32_t coll_idx;

	return ll_test_coll_match_and_record(key, len, read_cb, cb_arg, &cnc->inner,
					     cnc->inner_coll, &coll_idx);
}

static int ll_test_coll_nested_outer_cb(const char *key, size_t len, settings_read_cb read_cb,
					void *cb_arg, void *param)
{
	struct ll_test_coll_nested_ctx *cnc = param;
	uint32_t coll_idx;
	int rc;

	rc = ll_test_coll_match_and_record(key, len, read_cb, cb_arg, &cnc->outer,
					   cnc->outer_coll, &coll_idx);
	if ((rc == 0) && (coll_idx == 1U)) {
		rc = settings_delete(ll_test_coll_names[1]);
		zassert_equal(rc, 0, "settings_delete failed (%d)", rc);
		ll_test_reset_inner(&cnc->inner, cnc->outer.subtree);
		(void)memset(cnc->inner_coll, 0, sizeof(cnc->inner_coll));
		rc = settings_load_subtree_direct(cnc->inner.subtree, ll_test_coll_nested_inner_cb,
						  cnc);
		zassert_equal(rc, 0, "Nested settings_load_subtree_direct failed (%d)", rc);
		cnc->inner_runs++;
	}

	return rc;
}

ZTEST(settings_functional, test_zms_nested_load_after_highest_collision_delete)
{
	const uint32_t extra = 4U;
	struct ll_test_coll_nested_ctx cnc = {
		.outer = {.subtree = "ll_coll"},
	};
	uint32_t val = 0U;
	uint32_t idx;
	int rc;

	settings_subsys_init();
	if ((ll_test_name_id(ll_test_coll_names[0]) & ZMS_HASH_MASK) !=
	    (ll_test_name_id(ll_test_coll_names[1]) & ZMS_HASH_MASK)) {
		ztest_test_skip();
	}

	ll_test_wipe();
	for (uint32_t i = 0U; i < ARRAY_SIZE(ll_test_coll_names); i++) {
		rc = settings_save_one(ll_test_coll_names[i], &val, sizeof(val));
		zassert_equal(rc, 0, "settings_save_one failed (%d)", rc);
	}
	ll_test_save(cnc.outer.subtree, 0U, extra);

	/* Prime the linked list cache before deleting the highest-collision entry */
	rc = settings_load_subtree_direct(cnc.outer.subtree, ll_test_coll_nested_inner_cb, &cnc);
	zassert_equal(rc, 0, "settings_load_subtree_direct failed (%d)", rc);
	zassert_equal(cnc.inner_coll[0], 1U, "First collision entry not primed");
	zassert_equal(cnc.inner_coll[1], 1U, "Second collision entry not primed");
	for (idx = 0U; idx < extra; idx++) {
		zassert_equal(cnc.inner.seen[idx], 1U, "Entry %u not primed", idx);
	}

	rc = settings_load_subtree_direct(cnc.outer.subtree, ll_test_coll_nested_outer_cb, &cnc);
	zassert_equal(rc, 0, "settings_load_subtree_direct failed (%d)", rc);
	zassert_equal(cnc.inner_runs, 1U, "Expected 1 nested load, got %u", cnc.inner_runs);
	zassert_equal(cnc.outer_coll[0], 1U, "First collision entry seen %u times in outer load",
		      cnc.outer_coll[0]);
	zassert_equal(cnc.outer_coll[1], 1U, "Second collision entry seen %u times in outer load",
		      cnc.outer_coll[1]);
	zassert_equal(cnc.inner_coll[0], 1U, "First collision entry seen %u times in nested load",
		      cnc.inner_coll[0]);
	zassert_equal(cnc.inner_coll[1], 0U, "Deleted collision entry seen in nested load");
	for (idx = 0U; idx < extra; idx++) {
		zassert_equal(cnc.outer.seen[idx], 1U, "Entry %u seen %u times in outer load",
			      idx, cnc.outer.seen[idx]);
		zassert_equal(cnc.inner.seen[idx], 1U, "Entry %u seen %u times in nested load",
			      idx, cnc.inner.seen[idx]);
	}

	ll_test_wipe();
}

ZTEST_SUITE(settings_functional, NULL, NULL, NULL, NULL, NULL);
