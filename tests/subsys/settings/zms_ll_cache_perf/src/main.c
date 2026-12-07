/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include <settings/settings_zms.h>
#include <settings_priv.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/stats/stats.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#define BENCH_ENTRY_COUNT 64U
#define BENCH_CHURN_ITERS 32U
#define BENCH_TARGET_IDX  5U
#define BENCH_KEY_BUF_LEN 32U

struct flash_metrics {
	uint64_t flash_read_calls;
	uint64_t bytes_read;
	uint64_t flash_write_calls;
	uint64_t bytes_written;
	uint64_t flash_erase_calls;
	uint64_t flash_read_time_us;
	uint64_t flash_write_time_us;
	uint64_t flash_erase_time_us;
};

struct zms_ll_cache_perf_fixture {
	struct stats_hdr *sim_stats;
};

struct early_exit_ctx {
	uint32_t visited;
	bool found;
};

static int collect_flash_stat_cb(struct stats_hdr *hdr, void *arg, const char *name, uint16_t off)
{
	struct flash_metrics *metrics = (struct flash_metrics *)arg;
	const uint8_t *addr = (const uint8_t *)hdr + off;
	uint64_t val = 0U;

	switch (hdr->s_size) {
	case sizeof(uint16_t):
		val = *(const uint16_t *)addr;
		break;
	case sizeof(uint32_t):
		val = *(const uint32_t *)addr;
		break;
	case sizeof(uint64_t):
		val = *(const uint64_t *)addr;
		break;
	default:
		return 0;
	}

	if (strcmp(name, "flash_read_calls") == 0) {
		metrics->flash_read_calls += val;
	} else if (strcmp(name, "bytes_read") == 0) {
		metrics->bytes_read += val;
	} else if (strcmp(name, "flash_write_calls") == 0) {
		metrics->flash_write_calls += val;
	} else if (strcmp(name, "bytes_written") == 0) {
		metrics->bytes_written += val;
	} else if (strcmp(name, "flash_erase_calls") == 0) {
		metrics->flash_erase_calls += val;
	} else if (strcmp(name, "flash_read_time_us") == 0) {
		metrics->flash_read_time_us += val;
	} else if (strcmp(name, "flash_write_time_us") == 0) {
		metrics->flash_write_time_us += val;
	} else if (strcmp(name, "flash_erase_time_us") == 0) {
		metrics->flash_erase_time_us += val;
	}

	return 0;
}

static void accumulate_flash_metrics(struct stats_hdr *sim_stats, struct flash_metrics *metrics)
{
	int32_t rc;

	rc = stats_walk(sim_stats, collect_flash_stat_cb, metrics);
	zassert_equal(rc, 0, "stats_walk failed (%d)", rc);
}

static void print_metrics_summary(const char *workload, const char *phase,
				  const struct flash_metrics *metrics)
{
	uint64_t total_time_us;

	total_time_us = metrics->flash_read_time_us + metrics->flash_write_time_us +
			metrics->flash_erase_time_us;

	printk("BENCH %s %s: read_calls=%" PRIu64 " bytes_read=%" PRIu64 " write_calls=%" PRIu64
	       " bytes_written=%" PRIu64 " erase_calls=%" PRIu64 " read_time_us=%" PRIu64
	       " write_time_us=%" PRIu64 " erase_time_us=%" PRIu64 " total_flash_us=%" PRIu64 "\n",
	       workload, phase, metrics->flash_read_calls, metrics->bytes_read,
	       metrics->flash_write_calls, metrics->bytes_written, metrics->flash_erase_calls,
	       metrics->flash_read_time_us, metrics->flash_write_time_us,
	       metrics->flash_erase_time_us, total_time_us);
}

static uint32_t churn_index_for_iter(uint32_t iter)
{
	if ((iter % 2U) == 0U) {
		return 10U + (iter / 2U);
	}

	return BENCH_ENTRY_COUNT - 1U - (iter / 2U);
}

static void populate_entries(void)
{
	char name[BENCH_KEY_BUF_LEN];
	uint32_t idx;
	int32_t rc;

	for (idx = 0U; idx < BENCH_ENTRY_COUNT; idx++) {
		snprintf(name, sizeof(name), "bench/k%03u", idx);
		rc = settings_save_one(name, &idx, sizeof(idx));
		zassert_equal(rc, 0, "settings_save_one failed for %s (%d)", name, rc);
	}
}

static void delete_all_entries(void)
{
	char name[BENCH_KEY_BUF_LEN];
	uint32_t idx;
	int32_t rc;

	for (idx = 0U; idx < BENCH_ENTRY_COUNT; idx++) {
		snprintf(name, sizeof(name), "bench/k%03u", idx);
		rc = settings_delete(name);
		zassert_true((rc == 0) || (rc == -ENOENT),
			     "settings_delete failed for %s (%d)", name, rc);
	}
}

static int full_load_cb(const char *key, size_t len, settings_read_cb read_cb,
			void *cb_arg, void *param)
{
	uint32_t *count = (uint32_t *)param;

	ARG_UNUSED(key);
	ARG_UNUSED(len);
	ARG_UNUSED(read_cb);
	ARG_UNUSED(cb_arg);

	*count = *count + 1U;
	return 0;
}

static int early_exit_cb(const char *key, size_t len, settings_read_cb read_cb,
			 void *cb_arg, void *param)
{
	struct early_exit_ctx *ctx = (struct early_exit_ctx *)param;
	uint32_t val = 0U;
	ssize_t read_rc;

	ARG_UNUSED(len);
	ctx->visited++;

	if (strcmp(key, "k005") == 0) {
		read_rc = read_cb(cb_arg, &val, sizeof(val));
		zassert_equal(read_rc, (ssize_t)sizeof(val),
			      "Failed to read k005 value (%zd)", read_rc);
		zassert_equal(val, BENCH_TARGET_IDX,
			      "Unexpected value for k005: %u", val);
		ctx->found = true;
		return 1;
	}

	return 0;
}

static bool is_ll_cache_dirty(void)
{
#ifdef CONFIG_SETTINGS_ZMS_LL_CACHE
	struct settings_zms *cf;

	cf = CONTAINER_OF(settings_save_dst, struct settings_zms, cf_store);
	return cf->ll_has_changed;
#else
	return false;
#endif
}

static void *suite_setup(void)
{
	static struct zms_ll_cache_perf_fixture fixture;
	int32_t rc;

	rc = settings_subsys_init();
	zassert_equal(rc, 0, "settings_subsys_init failed (%d)", rc);

	fixture.sim_stats = stats_group_find("flash_sim_stats");
	zassert_not_null(fixture.sim_stats, "flash_sim_stats group not found");

	return &fixture;
}

ZTEST_F(zms_ll_cache_perf, test_full_load_after_delete_churn)
{
	struct flash_metrics delete_metrics = {0};
	struct flash_metrics load_metrics = {0};
	char name[BENCH_KEY_BUF_LEN];
	uint32_t ll_dirty_count = 0U;
	uint32_t count;
	uint32_t iter;
	uint32_t idx;
	int32_t rc;

	populate_entries();

	for (iter = 0U; iter < BENCH_CHURN_ITERS; iter++) {
		idx = churn_index_for_iter(iter);
		snprintf(name, sizeof(name), "bench/k%03u", idx);

		stats_reset(fixture->sim_stats);
		rc = settings_delete(name);
		zassert_equal(rc, 0, "settings_delete failed for %s (%d)", name, rc);
		accumulate_flash_metrics(fixture->sim_stats, &delete_metrics);

		if (is_ll_cache_dirty()) {
			ll_dirty_count++;
		}

		count = 0U;
		stats_reset(fixture->sim_stats);
		rc = settings_load_subtree_direct("bench", full_load_cb, &count);
		zassert_equal(rc, 0, "settings_load_subtree_direct failed (%d)", rc);
		accumulate_flash_metrics(fixture->sim_stats, &load_metrics);
		zassert_equal(count, BENCH_ENTRY_COUNT - 1U,
			      "Expected %u entries, got %u", BENCH_ENTRY_COUNT - 1U, count);

		rc = settings_save_one(name, &idx, sizeof(idx));
		zassert_equal(rc, 0, "settings_save_one restore failed for %s (%d)", name, rc);
	}

	printk("BENCH full_load_churn state: ll_dirty=%u/%u\n",
	       ll_dirty_count, BENCH_CHURN_ITERS);
	print_metrics_summary("full_load_churn", "delete", &delete_metrics);
	print_metrics_summary("full_load_churn", "load", &load_metrics);

	delete_all_entries();
}

ZTEST_F(zms_ll_cache_perf, test_early_exit_load_after_delete_churn)
{
	struct flash_metrics delete_metrics = {0};
	struct flash_metrics load_metrics = {0};
	struct early_exit_ctx ctx;
	char name[BENCH_KEY_BUF_LEN];
	uint32_t ll_dirty_count = 0U;
	uint32_t iter;
	uint32_t idx;
	int32_t rc;

	populate_entries();

	for (iter = 0U; iter < BENCH_CHURN_ITERS; iter++) {
		idx = churn_index_for_iter(iter);
		snprintf(name, sizeof(name), "bench/k%03u", idx);

		stats_reset(fixture->sim_stats);
		rc = settings_delete(name);
		zassert_equal(rc, 0, "settings_delete failed for %s (%d)", name, rc);
		accumulate_flash_metrics(fixture->sim_stats, &delete_metrics);

		if (is_ll_cache_dirty()) {
			ll_dirty_count++;
		}

		ctx.visited = 0U;
		ctx.found = false;
		stats_reset(fixture->sim_stats);
		rc = settings_load_subtree_direct("bench", early_exit_cb, &ctx);
		zassert_equal(rc, 0, "settings_load_subtree_direct failed (%d)", rc);
		accumulate_flash_metrics(fixture->sim_stats, &load_metrics);
		zassert_true(ctx.found, "Target key k005 was not found");
		zassert_equal(ctx.visited, BENCH_TARGET_IDX + 1U,
			      "Expected early exit after %u keys, visited %u",
			      BENCH_TARGET_IDX + 1U, ctx.visited);

		rc = settings_save_one(name, &idx, sizeof(idx));
		zassert_equal(rc, 0, "settings_save_one restore failed for %s (%d)", name, rc);
	}

	printk("BENCH early_exit_churn state: ll_dirty=%u/%u\n",
	       ll_dirty_count, BENCH_CHURN_ITERS);
	print_metrics_summary("early_exit_churn", "delete", &delete_metrics);
	print_metrics_summary("early_exit_churn", "load", &load_metrics);

	delete_all_entries();
}

ZTEST_SUITE(zms_ll_cache_perf, NULL, suite_setup, NULL, NULL, NULL);
