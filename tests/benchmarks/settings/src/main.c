/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Settings backend benchmark.
 *
 * Stores CONFIG_SETTINGS_BENCH_ENTRIES named entries under "bench/item/<rand32>",
 * then times a pseudo-random sequence of adds, updates, deletes and reads, and prints
 * the percentiles per operation, the delay added by sector switches and garbage
 * collection, and the time of a full settings_load(). The sequence only depends
 * on CONFIG_SETTINGS_BENCH_SEED.
 */

#include <errno.h>
#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/drivers/flash.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#if defined(CONFIG_SETTINGS_ZMS)
#include <zephyr/kvss/zms.h>
#elif defined(CONFIG_SETTINGS_NVS)
#include <zephyr/kvss/nvs.h>
#else
#error "Select a settings backend, e.g. with -DEXTRA_CONF_FILE=overlay-zms.conf"
#endif

#if defined(CONFIG_BOARD_NATIVE_SIM)
#include <native_rtc.h>
#include "posix_board_if.h"
#elif defined(CONFIG_ARCH_POSIX)
#error "This benchmark requires native_sim on ARCH_POSIX"
#else
#include <zephyr/timing/timing.h>
#endif

#if defined(CONFIG_SETTINGS_ZMS)
#define BACKEND_NAME "zms"
/* Address bits above the offset in a ZMS address (ADDR_SECT_SHIFT in zms_priv.h) */
#define SECTOR_SHIFT 32U
typedef struct zms_fs storage_fs_t;

#if defined(CONFIG_ZMS_LOOKUP_CACHE) && !defined(CONFIG_ZMS_LOOKUP_CACHE_MANUAL)
#define LOOKUP_CACHE_SIZE CONFIG_ZMS_LOOKUP_CACHE_SIZE
#else
#define LOOKUP_CACHE_SIZE 0
#endif

#if defined(CONFIG_SETTINGS_ZMS_LL_CACHE)
#define SETTINGS_CACHE_SIZE CONFIG_SETTINGS_ZMS_LL_CACHE_SIZE
#else
#define SETTINGS_CACHE_SIZE 0
#endif
#else
#define BACKEND_NAME "nvs"
/* Address bits above the offset in an NVS address (ADDR_SECT_SHIFT in nvs_priv.h) */
#define SECTOR_SHIFT 16U
/* sizeof(struct nvs_ate) in nvs_priv.h */
#define NVS_ATE_SIZE 8U
typedef struct nvs_fs storage_fs_t;

#if defined(CONFIG_NVS_LOOKUP_CACHE)
#define LOOKUP_CACHE_SIZE CONFIG_NVS_LOOKUP_CACHE_SIZE
#else
#define LOOKUP_CACHE_SIZE 0
#endif

#if defined(CONFIG_SETTINGS_NVS_NAME_CACHE)
#define SETTINGS_CACHE_SIZE CONFIG_SETTINGS_NVS_NAME_CACHE_SIZE
#else
#define SETTINGS_CACHE_SIZE 0
#endif
#endif /* CONFIG_SETTINGS_ZMS */

#if defined(CONFIG_SETTINGS_BENCH_WARMUP_FRESH)
#define WARMUP_NAME "fresh"
#elif defined(CONFIG_SETTINGS_BENCH_WARMUP_PRE_GC)
#define WARMUP_NAME "pre_gc"
#else
#define WARMUP_NAME "steady"
#endif

/* The partition the settings ZMS and NVS backends use */
#if DT_HAS_CHOSEN(zephyr_settings_partition)
#define SETTINGS_PARTITION DT_PARTITION_ID(DT_CHOSEN(zephyr_settings_partition))
#else
#define SETTINGS_PARTITION PARTITION_ID(storage_partition)
#endif

#if defined(CONFIG_SETTINGS_BENCH_ACCESS_DIRECT)
#define ACCESS_NAME "direct"
#else
#define ACCESS_NAME "index_walk"
#endif

#define SUBTREE  "bench/item"
#define NAME_LEN 32
#define KEY_LEN  12

enum bench_op {
	OP_ADD,
	OP_UPDATE,
	OP_DELETE,
	OP_READ,
	OP_COUNT,
};

/* Sector switches during an operation */
enum bench_gc {
	GC_NONE,
	/* Clean sector switch without entry migration (still erases on NOR flash) */
	GC_SWITCH,
	/* Sector switch that migrates live entries from a closed sector before erasing it */
	GC_COLLECT,
};

/* A stored entry: its value is generated from its key and version */
struct entry {
	uint32_t key;
	uint32_t version;
};

struct op_result {
	uint32_t total_ns;
	/* Time of the settings_save_one() or settings_delete() call alone */
	uint32_t call_ns;
};

/* State of a read or delete: the callbacks record what they found, which is checked
 * once the timed call is over
 */
struct walk_ctx {
	uint8_t value[CONFIG_SETTINGS_BENCH_VALUE_SIZE];
	char key[KEY_LEN];
	size_t len;
	uint32_t call_ns;
	int32_t target;
	int32_t index;
	int status;
};

struct gc_tracker {
	uint32_t last_sector;
	uint32_t switches;
	uint32_t collections;
};

/* Entries currently stored, in insertion order */
static struct entry entries[CONFIG_SETTINGS_BENCH_ENTRIES];
static size_t entry_count;

/* One sample per timed operation */
static uint32_t total_samples[CONFIG_SETTINGS_BENCH_OPS];
static uint32_t call_samples[CONFIG_SETTINGS_BENCH_OPS];
static uint8_t op_samples[CONFIG_SETTINGS_BENCH_OPS];
static uint8_t gc_samples[CONFIG_SETTINGS_BENCH_OPS];

static const char *const op_names[OP_COUNT] = {"add", "update", "delete", "read"};

/* Entries settings_load() passed to the handler */
static size_t loaded_count;
static int loaded_status;

#if defined(CONFIG_BOARD_NATIVE_SIM)
typedef uint64_t perf_ts_t;

static perf_ts_t perf_now(void)
{
	uint64_t sec;
	uint32_t nsec;

	native_rtc_gettime(RTC_CLOCK_PSEUDOHOSTREALTIME, &nsec, &sec);

	return (sec * NSEC_PER_SEC) + nsec;
}

static uint64_t perf_elapsed_ns(perf_ts_t start, perf_ts_t end)
{
	return end - start;
}

static void perf_init(void)
{
}
#else
typedef timing_t perf_ts_t;

static perf_ts_t perf_now(void)
{
	return timing_counter_get();
}

static uint64_t perf_elapsed_ns(perf_ts_t start, perf_ts_t end)
{
	return timing_cycles_to_ns(timing_cycles_get(&start, &end));
}

static void perf_init(void)
{
	timing_init();
	timing_start();
}
#endif /* CONFIG_BOARD_NATIVE_SIM */

static uint32_t perf_ns(perf_ts_t start)
{
	return (uint32_t)MIN(perf_elapsed_ns(start, perf_now()), (uint64_t)UINT32_MAX);
}

/* xorshift32, so that every build and board runs the same operations */
static uint32_t xorshift32(uint32_t *state)
{
	uint32_t x = *state;

	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	*state = x;

	return x;
}

static uint32_t prng_next(void)
{
	static uint32_t state = CONFIG_SETTINGS_BENCH_SEED;

	return xorshift32(&state);
}

static void make_name(char *name, uint32_t key)
{
	(void)snprintk(name, NAME_LEN, SUBTREE "/%08" PRIx32, key);
}

static void make_value(uint8_t *value, const struct entry *entry)
{
	uint32_t state = entry->key ^ (entry->version * 0x9e3779b9U);

	if (state == 0U) {
		state = 1U;
	}

	for (size_t i = 0U; i < CONFIG_SETTINGS_BENCH_VALUE_SIZE; i++) {
		value[i] = (uint8_t)xorshift32(&state);
	}
}

static bool key_in_use(uint32_t key)
{
	for (size_t i = 0U; i < entry_count; i++) {
		if (entries[i].key == key) {
			return true;
		}
	}

	return false;
}

/* Returns the index of the entry named key, or entry_count when there is none */
static size_t find_entry(const char *key)
{
	char buf[KEY_LEN];

	for (size_t i = 0U; i < entry_count; i++) {
		(void)snprintk(buf, sizeof(buf), "%08" PRIx32, entries[i].key);
		if (strcmp(key, buf) == 0) {
			return i;
		}
	}

	return entry_count;
}

static void remove_entry(size_t index)
{
	entry_count--;
	(void)memmove(&entries[index], &entries[index + 1U],
		      (entry_count - index) * sizeof(entries[0]));
}

static int exists_cb(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg,
		     void *param)
{
	bool *exists = param;

	ARG_UNUSED(key);
	ARG_UNUSED(len);
	ARG_UNUSED(read_cb);
	ARG_UNUSED(cb_arg);

	*exists = true;

	return 1;
}

/* Returns true when the walk reached ctx->target and records the key found there */
static bool walk_at_target(struct walk_ctx *ctx, const char *key, size_t len)
{
	if (ctx->target != ctx->index) {
		ctx->index++;
		return false;
	}

	if ((key == NULL) || (strlen(key) >= sizeof(ctx->key))) {
		ctx->status = -EBADMSG;
		return true;
	}

	(void)memcpy(ctx->key, key, strlen(key) + 1U);
	ctx->len = len;
	ctx->status = 0;

	return true;
}

static void read_value(struct walk_ctx *ctx, settings_read_cb read_cb, void *cb_arg)
{
	ssize_t rc;

	rc = read_cb(cb_arg, ctx->value, sizeof(ctx->value));
	if (rc != (ssize_t)sizeof(ctx->value)) {
		ctx->status = -EIO;
	}
}

static int walk_delete_cb(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg,
			  void *param)
{
	struct walk_ctx *ctx = param;
	char name[NAME_LEN];
	perf_ts_t start;

	ARG_UNUSED(read_cb);
	ARG_UNUSED(cb_arg);

	if (!walk_at_target(ctx, key, len)) {
		return 0;
	}

	if (ctx->status == 0) {
		(void)snprintk(name, sizeof(name), SUBTREE "/%s", key);
		start = perf_now();
		ctx->status = settings_delete(name);
		ctx->call_ns = perf_ns(start);
	}

	return 1;
}

static int walk_read_cb(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg,
			void *param)
{
	struct walk_ctx *ctx = param;

	if (!walk_at_target(ctx, key, len)) {
		return 0;
	}

	if (ctx->status == 0) {
		read_value(ctx, read_cb, cb_arg);
	}

	return 1;
}

/* Returns 1 when an entry named name exists, 0 when not, or a negative error */
static int name_exists(const char *name)
{
	bool exists = false;
	ssize_t len;
	int rc;

	if (IS_ENABLED(CONFIG_SETTINGS_BENCH_ACCESS_DIRECT)) {
		len = settings_get_val_len(name);
		if (len < 0) {
			return (int)len;
		}

		return (len > 0) ? 1 : 0;
	}

	rc = settings_load_subtree_direct(name, exists_cb, &exists);
	if (rc != 0) {
		return rc;
	}

	return exists ? 1 : 0;
}

static int op_add(struct op_result *res)
{
	uint8_t value[CONFIG_SETTINGS_BENCH_VALUE_SIZE];
	struct entry *entry = &entries[entry_count];
	char name[NAME_LEN];
	perf_ts_t start;
	perf_ts_t call;
	int rc;

	entry->key = prng_next();
	entry->version = 0U;
	make_name(name, entry->key);
	make_value(value, entry);

	start = perf_now();
	rc = name_exists(name);
	while (rc == 1) {
		entry->key = prng_next();
		make_name(name, entry->key);
		make_value(value, entry);
		rc = name_exists(name);
	}

	if (rc != 0) {
		return rc;
	}

	call = perf_now();
	rc = settings_save_one(name, value, sizeof(value));
	res->call_ns = perf_ns(call);
	res->total_ns = perf_ns(start);
	if (rc != 0) {
		return rc;
	}

	entry_count++;

	return 0;
}

/* Overwrites an existing entry with a new value for the same name */
static int op_update(size_t index, struct op_result *res)
{
	uint8_t value[CONFIG_SETTINGS_BENCH_VALUE_SIZE];
	struct entry next = entries[index];
	char name[NAME_LEN];
	perf_ts_t start;
	int rc;

	next.version++;
	make_name(name, next.key);
	make_value(value, &next);

	start = perf_now();
	rc = settings_save_one(name, value, sizeof(value));
	res->total_ns = perf_ns(start);
	res->call_ns = res->total_ns;
	if (rc != 0) {
		return rc;
	}

	entries[index].version = next.version;

	return 0;
}

/* Reads or deletes the entry at index, by walking the subtree or by name */
static int op_read_delete(enum bench_op op, size_t index, struct op_result *res)
{
	uint8_t expected[CONFIG_SETTINGS_BENCH_VALUE_SIZE];
	struct walk_ctx ctx = {
		.target = (int32_t)index,
		.status = -ENOENT,
	};
	char name[NAME_LEN];
	size_t found = index;
	perf_ts_t start;
	ssize_t len;
	int rc;

	if (IS_ENABLED(CONFIG_SETTINGS_BENCH_ACCESS_DIRECT)) {
		make_name(name, entries[index].key);
		(void)snprintk(ctx.key, sizeof(ctx.key), "%08" PRIx32, entries[index].key);
		start = perf_now();
		if (op == OP_DELETE) {
			rc = settings_delete(name);
			len = CONFIG_SETTINGS_BENCH_VALUE_SIZE;
		} else {
			len = settings_load_one(name, ctx.value, sizeof(ctx.value));
			rc = (len < 0) ? (int)len : 0;
		}
		res->total_ns = perf_ns(start);
		ctx.len = (len > 0) ? (size_t)len : 0U;
		ctx.status = 0;
		res->call_ns = (op == OP_DELETE) ? res->total_ns : 0U;
	} else {
		start = perf_now();
		rc = settings_load_subtree_direct(
			SUBTREE, (op == OP_DELETE) ? walk_delete_cb : walk_read_cb, &ctx);
		res->total_ns = perf_ns(start);
		res->call_ns = ctx.call_ns;
		if ((rc == 0) && (ctx.status == 0)) {
			/* The entry at an index depends on the backend: check it by name */
			found = find_entry(ctx.key);
		}
	}

	if (rc == 0) {
		rc = ctx.status;
	}

	if (rc != 0) {
		printk("ERR,%s index %zu failed %d\n", op_names[op], index, rc);
		return rc;
	}

	if ((found == entry_count) || (ctx.len != CONFIG_SETTINGS_BENCH_VALUE_SIZE)) {
		printk("ERR,%s index %zu: unexpected entry %s (%zu bytes)\n", op_names[op], index,
		       ctx.key, ctx.len);
		return -EBADMSG;
	}

	if (op == OP_READ) {
		make_value(expected, &entries[found]);
		if (memcmp(ctx.value, expected, sizeof(expected)) != 0) {
			printk("ERR,read index %zu: value differs\n", index);
			return -EBADMSG;
		}
	} else {
		remove_entry(found);
	}

	return 0;
}

static uint32_t write_sector(const storage_fs_t *fs)
{
	return (uint32_t)(fs->ate_wra >> SECTOR_SHIFT);
}

/* Returns remaining contiguous space in the active sector without underflowing */
static size_t active_sector_free(storage_fs_t *fs)
{
#if defined(CONFIG_SETTINGS_ZMS)
	ssize_t free_bytes = zms_active_sector_free_space(fs);

	return (free_bytes > 0) ? (size_t)free_bytes : 0U;
#else
	size_t wbs = fs->flash_parameters->write_block_size;
	size_t data_off = fs->data_wra & 0xFFFFU;
	size_t ate_off = fs->ate_wra & 0xFFFFU;
	size_t ate_size;
	size_t reserve;

	ate_size = ROUND_UP(NVS_ATE_SIZE, MAX(wbs, 1U));
	reserve = ate_size + (IS_ENABLED(CONFIG_NVS_DATA_CRC) ? sizeof(uint32_t) : 0U);
	if (ate_off <= (data_off + reserve)) {
		return 0U;
	}

	return ate_off - data_off - reserve;
#endif
}

/* Each time ZMS or NVS moves to a new sector, *_gc() prepares the sector after it.
 * While that sector is not yet closed, no entries are migrated (GC_SWITCH), though
 * NOR flash still erases it. Once the backend wraps around to a closed sector,
 * live entries are migrated before erasing it (GC_COLLECT).
 */
static enum bench_gc gc_track(struct gc_tracker *gc, const storage_fs_t *fs)
{
	enum bench_gc result = GC_NONE;
	uint32_t sector = write_sector(fs);
	uint32_t moved;

	if (sector == gc->last_sector) {
		return GC_NONE;
	}

	moved = (sector + fs->sector_count - gc->last_sector) % fs->sector_count;
	for (uint32_t i = 0U; i < moved; i++) {
		gc->switches++;
		result = MAX(result, GC_SWITCH);
		if (gc->switches >= (fs->sector_count - 1U)) {
			gc->collections++;
			result = GC_COLLECT;
		}
	}
	gc->last_sector = sector;

	return result;
}

static int bench_set(const char *name, size_t len, settings_read_cb read_cb, void *cb_arg)
{
	uint8_t value[CONFIG_SETTINGS_BENCH_VALUE_SIZE];
	ssize_t rc;

	ARG_UNUSED(name);

	if (len != sizeof(value)) {
		loaded_status = -EBADMSG;
		return -EBADMSG;
	}

	rc = read_cb(cb_arg, value, sizeof(value));
	if (rc != (ssize_t)sizeof(value)) {
		loaded_status = -EIO;
		return -EIO;
	}

	loaded_count++;

	return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(bench, "bench", NULL, bench_set, NULL, NULL);

/* Runs a full settings_load(), checks it found every entry, and optionally returns duration */
static int run_settings_load(uint64_t *ns_out)
{
	perf_ts_t start;
	uint64_t ns;
	int rc;

	loaded_count = 0U;
	loaded_status = 0;
	start = perf_now();
	rc = settings_load();
	ns = perf_elapsed_ns(start, perf_now());
	if (rc != 0) {
		printk("ERR,settings_load failed %d\n", rc);
		return rc;
	}

	if (loaded_status != 0) {
		printk("ERR,settings_load read failed %d\n", loaded_status);
		return loaded_status;
	}

	if (loaded_count != entry_count) {
		printk("ERR,%zu entries loaded, expected %zu\n", loaded_count, entry_count);
		return -EBADMSG;
	}

	if (ns_out != NULL) {
		*ns_out = ns;
	}

	return 0;
}

/* Times a full settings_load(), as done at boot */
static int time_settings_load(void)
{
	uint64_t ns = 0U;
	int rc;

	rc = run_settings_load(&ns);
	if (rc != 0) {
		return rc;
	}

	printk("SUMMARY,load_all,count=1,min_ns=%" PRIu64 ",p50_ns=%" PRIu64 ",p95_ns=%" PRIu64
	       ",max_ns=%" PRIu64 ",mean_ns=%" PRIu64 "\n",
	       ns, ns, ns, ns, ns);

	return 0;
}

static bool warmup_done(const struct gc_tracker *gc, storage_fs_t *fs)
{
	if (IS_ENABLED(CONFIG_SETTINGS_BENCH_WARMUP_FRESH)) {
		return true;
	}

	if (IS_ENABLED(CONFIG_SETTINGS_BENCH_WARMUP_PRE_GC)) {
		if (fs->sector_count <= 2U) {
			return (gc->switches > 0U) ||
			       (active_sector_free(fs) <= (fs->sector_size / 2U));
		}

		return gc->switches >= (fs->sector_count - 2U);
	}

	return gc->collections >= 2U;
}

/* Stores the entries, then runs mixed warm-up operations until the configured
 * store state is reached
 */
static int warm_up(struct gc_tracker *gc, storage_fs_t *fs, uint32_t *writes)
{
	uint32_t warmup_state = (uint32_t)CONFIG_SETTINGS_BENCH_SEED ^ 0xA5A55A5AU;
	uint8_t value[CONFIG_SETTINGS_BENCH_VALUE_SIZE];
	char name[NAME_LEN];
	struct entry *entry;
	size_t idx;
	int rc = 0;

	if (warmup_state == 0U) {
		warmup_state = 1U;
	}

	while ((rc == 0) && (entry_count < CONFIG_SETTINGS_BENCH_ENTRIES)) {
		entry = &entries[entry_count];
		do {
			entry->key = prng_next();
		} while (key_in_use(entry->key));
		entry->version = 0U;
		make_name(name, entry->key);
		make_value(value, entry);
		rc = settings_save_one(name, value, sizeof(value));
		if (rc == 0) {
			entry_count++;
		}
		(void)gc_track(gc, fs);
		(*writes)++;
	}

	while ((rc == 0) &&
	       (!warmup_done(gc, fs) || (entry_count < CONFIG_SETTINGS_BENCH_ENTRIES))) {
		if (entry_count < CONFIG_SETTINGS_BENCH_ENTRIES) {
			entry = &entries[entry_count];
			do {
				entry->key = xorshift32(&warmup_state);
			} while (key_in_use(entry->key));
			entry->version = 0U;
			make_name(name, entry->key);
			make_value(value, entry);
			rc = settings_save_one(name, value, sizeof(value));
			if (rc == 0) {
				entry_count++;
			}
		} else if ((xorshift32(&warmup_state) & 1U) == 0U) {
			idx = xorshift32(&warmup_state) % entry_count;
			entry = &entries[idx];
			entry->version++;
			make_name(name, entry->key);
			make_value(value, entry);
			rc = settings_save_one(name, value, sizeof(value));
		} else {
			idx = xorshift32(&warmup_state) % entry_count;
			make_name(name, entries[idx].key);
			rc = settings_delete(name);
			if (rc == 0) {
				remove_entry(idx);
			}
		}
		(void)gc_track(gc, fs);
		(*writes)++;
	}

	if (rc == 0) {
		rc = run_settings_load(NULL);
		(void)gc_track(gc, fs);
	}

	return rc;
}

static enum bench_op pick_op(void)
{
	uint32_t roll;

	if (entry_count == 0U) {
		return OP_ADD;
	}

	roll = prng_next() % 100U;
	if (roll < 25U) {
		return OP_READ;
	}

	if (roll < 50U) {
		return OP_UPDATE;
	}

	/* Keep the store close to full: delete when full, otherwise add three times out
	 * of four
	 */
	if ((entry_count == CONFIG_SETTINGS_BENCH_ENTRIES) || ((prng_next() % 4U) == 0U)) {
		return OP_DELETE;
	}

	return OP_ADD;
}

static int compare_u32(const void *a, const void *b)
{
	uint32_t x = *(const uint32_t *)a;
	uint32_t y = *(const uint32_t *)b;

	if (x < y) {
		return -1;
	}

	return (x > y) ? 1 : 0;
}

/* Nearest-rank percentile of n sorted values */
static uint32_t percentile(const uint32_t *sorted, size_t n, uint32_t pct)
{
	size_t rank = ((n * pct) + 99U) / 100U;

	return sorted[MAX(rank, 1U) - 1U];
}

/* Sorts values and prints their summary */
static void print_summary(const char *metric, uint32_t *values, size_t n)
{
	uint64_t sum = 0U;

	if (n == 0U) {
		printk("SUMMARY,%s,count=0,min_ns=0,p50_ns=0,p95_ns=0,max_ns=0,mean_ns=0\n",
		       metric);
		return;
	}

	qsort(values, n, sizeof(values[0]), compare_u32);
	for (size_t i = 0U; i < n; i++) {
		sum += values[i];
	}

	printk("SUMMARY,%s,count=%zu,min_ns=%" PRIu32 ",p50_ns=%" PRIu32 ",p95_ns=%" PRIu32
	       ",max_ns=%" PRIu32 ",mean_ns=%" PRIu32 "\n",
	       metric, n, values[0], percentile(values, n, 50U), percentile(values, n, 95U),
	       values[n - 1U], (uint32_t)(sum / n));
}

/* Copies the samples of one operation type, optionally only those without a sector
 * switch, and returns how many there are
 */
static size_t select_samples(uint32_t *out, const uint32_t *samples, size_t n, enum bench_op op,
			     bool only_no_switch)
{
	size_t count = 0U;

	for (size_t i = 0U; i < n; i++) {
		if ((op_samples[i] == (uint8_t)op) &&
		    (!only_no_switch || (gc_samples[i] == (uint8_t)GC_NONE))) {
			out[count] = samples[i];
			count++;
		}
	}

	return count;
}

static void print_summaries(size_t n)
{
	static uint32_t values[CONFIG_SETTINGS_BENCH_OPS];
	static const struct {
		enum bench_gc kind;
		const char *metric;
	} gc_metrics[] = {
		{GC_SWITCH, "switch_delay"},
		{GC_COLLECT, "gc_delay"},
	};
	uint32_t typical[OP_COUNT];
	size_t count;

	/* Every operation of each type (excluding sector switches and GC) */
	for (size_t op = 0U; op < OP_COUNT; op++) {
		count = select_samples(values, total_samples, n, (enum bench_op)op, true);
		print_summary(op_names[op], values, count);
	}

	/* The backend call alone (excluding sector switches and GC) */
	count = select_samples(values, call_samples, n, OP_ADD, true);
	print_summary("save_call", values, count);
	count = select_samples(values, call_samples, n, OP_DELETE, true);
	print_summary("delete_call", values, count);

	/* Time a backend call with a sector switch or GC took above the median of the
	 * same operation without one
	 */
	for (size_t op = 0U; op < OP_COUNT; op++) {
		count = select_samples(values, call_samples, n, (enum bench_op)op, true);
		if (count > 0U) {
			qsort(values, count, sizeof(values[0]), compare_u32);
			typical[op] = percentile(values, count, 50U);
		} else {
			typical[op] = 0U;
		}
	}

	for (size_t m = 0U; m < ARRAY_SIZE(gc_metrics); m++) {
		count = 0U;
		for (size_t i = 0U; i < n; i++) {
			if (gc_samples[i] != (uint8_t)gc_metrics[m].kind) {
				continue;
			}

			values[count] =
				call_samples[i] - MIN(call_samples[i], typical[op_samples[i]]);
			count++;
		}
		print_summary(gc_metrics[m].metric, values, count);
	}
}

static int erase_storage(void)
{
	const struct flash_area *fa;
	int rc;

	rc = flash_area_open(SETTINGS_PARTITION, &fa);
	if (rc != 0) {
		return rc;
	}

	rc = flash_area_flatten(fa, 0, fa->fa_size);
	flash_area_close(fa);

	if (rc == 0) {
		rc = run_settings_load(NULL);
	}

	return rc;
}

/* Ends a native_sim run once the results are out */
static int bench_exit(int rc)
{
	printk("PROJECT EXECUTION %s\n", (rc == 0) ? "SUCCESSFUL" : "FAILED");

#if defined(CONFIG_BOARD_NATIVE_SIM)
	posix_exit((rc == 0) ? 0 : 1);
#endif

	return 0;
}

int main(void)
{
	storage_fs_t *fs = NULL;
	struct gc_tracker gc = {0};
	struct op_result res;
	uint32_t writes = 0U;
	enum bench_op op;
	size_t done = 0U;
	size_t index;
	int rc;

	perf_init();

	rc = erase_storage();
	if (rc != 0) {
		printk("ERR,erase failed %d\n", rc);
		return bench_exit(rc);
	}

	rc = settings_subsys_init();
	if (rc == 0) {
		rc = settings_storage_get((void **)&fs);
		if ((rc == 0) && (fs == NULL)) {
			rc = -ENODEV;
		}
	}
	if (rc != 0) {
		printk("ERR,settings init failed %d\n", rc);
		return bench_exit(rc);
	}
	gc.last_sector = write_sector(fs);

	printk("CONFIG,board=%s,backend=" BACKEND_NAME ",entries=%d,value_size=%d,"
	       "warmup=" WARMUP_NAME ",access=" ACCESS_NAME ",ops=%d,"
	       "seed=0x%08" PRIx32 ",lookup_cache_size=%d,settings_cache_size=%d,"
	       "sectors=%" PRIu32 ",sector_size=%" PRIu32 "\n",
	       CONFIG_BOARD_TARGET, CONFIG_SETTINGS_BENCH_ENTRIES,
	       CONFIG_SETTINGS_BENCH_VALUE_SIZE,
	       CONFIG_SETTINGS_BENCH_OPS, (uint32_t)CONFIG_SETTINGS_BENCH_SEED,
	       LOOKUP_CACHE_SIZE, SETTINGS_CACHE_SIZE, (uint32_t)fs->sector_count,
	       (uint32_t)fs->sector_size);

	rc = warm_up(&gc, fs, &writes);
	if (rc != 0) {
		printk("ERR,warm up failed %d\n", rc);
		return bench_exit(rc);
	}

	printk("MEASURE_START,warm_up_writes=%" PRIu32 ",active_free=%zu"
	       ",switches=%" PRIu32 ",gc=%" PRIu32 "\n",
	       writes, active_sector_free(fs), gc.switches, gc.collections);
	if (IS_ENABLED(CONFIG_SETTINGS_BENCH_VERBOSE)) {
		printk("CSV_HEADER,seq,op,index,entries,total_ns,call_ns,gc\n");
	}

	while (done < CONFIG_SETTINGS_BENCH_OPS) {
		op = pick_op();
		index = (op == OP_ADD) ? entry_count : (prng_next() % entry_count);

		res = (struct op_result){0};
		if (op == OP_ADD) {
			rc = op_add(&res);
		} else if (op == OP_UPDATE) {
			rc = op_update(index, &res);
		} else {
			rc = op_read_delete(op, index, &res);
		}
		if (rc != 0) {
			printk("ERR,seq %zu %s index %zu failed %d\n", done, op_names[op], index,
			       rc);
			break;
		}

		total_samples[done] = res.total_ns;
		call_samples[done] = res.call_ns;
		op_samples[done] = (uint8_t)op;
		gc_samples[done] = (uint8_t)gc_track(&gc, fs);

		if (IS_ENABLED(CONFIG_SETTINGS_BENCH_VERBOSE)) {
			printk("CSV,%zu,%s,%zu,%zu,%" PRIu32 ",%" PRIu32 ",%u\n", done,
			       op_names[op], index, entry_count, res.total_ns, res.call_ns,
			       gc_samples[done]);
		}
		done++;
	}

	print_summaries(done);
	printk("GC,switches=%" PRIu32 ",gc=%" PRIu32 "\n", gc.switches, gc.collections);

	if (rc == 0) {
		rc = time_settings_load();
	}

	return bench_exit(rc);
}
