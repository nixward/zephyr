/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Settings backend benchmark.
 *
 * Stores CONFIG_TEST_SETTINGS_BENCH_ENTRIES named entries under "bench/item/<rand32>",
 * then times a pseudo-random sequence of adds, updates, deletes, reads and subtree
 * scans, and prints the percentiles per operation, the duration of operations that
 * triggered sector switches or garbage collection, and the time of a full
 * settings_load(). The timed operation mix and newly added keys only depend
 * on CONFIG_TEST_SETTINGS_BENCH_SEED.
 */

#include <errno.h>
#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#if defined(CONFIG_SETTINGS_ZMS)
#include <zephyr/kvss/zms.h>
#elif defined(CONFIG_SETTINGS_NVS)
#include <zephyr/kvss/nvs.h>
#endif

#if defined(CONFIG_SETTINGS_ZMS) || defined(CONFIG_SETTINGS_NVS)
#define HAS_KVSS_BACKEND 1
#else
#define HAS_KVSS_BACKEND 0
#endif

#if defined(CONFIG_SETTINGS_ZMS) || defined(CONFIG_SETTINGS_NVS) || defined(CONFIG_SETTINGS_FCB)
#include <zephyr/storage/flash_map.h>
#if DT_HAS_CHOSEN(zephyr_settings_partition)
#define SETTINGS_PARTITION DT_PARTITION_ID(DT_CHOSEN(zephyr_settings_partition))
#else
#define SETTINGS_PARTITION PARTITION_ID(storage_partition)
#endif
#endif

#if defined(CONFIG_FLASH_SIMULATOR_STATS)
#include <zephyr/stats/stats.h>
#endif

#if defined(CONFIG_BOARD_NATIVE_SIM)
#include <native_rtc.h>
#include "posix_board_if.h"
#elif defined(CONFIG_ARCH_POSIX)
#error "This benchmark requires native_sim on ARCH_POSIX"
#elif !defined(CONFIG_TIMING_FUNCTIONS)
#error "This benchmark requires CONFIG_TIMING_FUNCTIONS on non-native_sim boards"
#else
#include <zephyr/timing/timing.h>
#endif

#if defined(CONFIG_SETTINGS_ZMS)
#define BACKEND_NAME "zms"
/* Address bits above the offset in a ZMS address (ADDR_SECT_SHIFT in zms_priv.h) */
#define SECTOR_SHIFT 32U
typedef struct zms_fs storage_fs_t;

#if defined(CONFIG_ZMS_LOOKUP_CACHE) && !defined(CONFIG_ZMS_LOOKUP_CACHE_MANUAL)
#define LOOKUP_CACHE_SIZE  CONFIG_ZMS_LOOKUP_CACHE_SIZE
#define LOOKUP_CACHE_BYTES SIZEOF_FIELD(struct zms_fs, lookup_cache)
#else
#define LOOKUP_CACHE_SIZE  0
#define LOOKUP_CACHE_BYTES ((size_t)0U)
#endif

#if defined(CONFIG_SETTINGS_ZMS_LL_CACHE)
#define SETTINGS_CACHE_SIZE CONFIG_SETTINGS_ZMS_LL_CACHE_SIZE
#else
#define SETTINGS_CACHE_SIZE 0
#endif

/* Matches struct settings_hash_linked_list in settings_zms.h (2 x uint32_t) */
#define CACHE_BYTES (LOOKUP_CACHE_BYTES + ((size_t)SETTINGS_CACHE_SIZE * 2U * sizeof(uint32_t)))
#elif defined(CONFIG_SETTINGS_NVS)
#define BACKEND_NAME "nvs"
/* Address bits above the offset in an NVS address (ADDR_SECT_SHIFT in nvs_priv.h) */
#define SECTOR_SHIFT 16U
typedef struct nvs_fs storage_fs_t;

#if defined(CONFIG_NVS_LOOKUP_CACHE)
#define LOOKUP_CACHE_SIZE  CONFIG_NVS_LOOKUP_CACHE_SIZE
#define LOOKUP_CACHE_BYTES SIZEOF_FIELD(struct nvs_fs, lookup_cache)
#else
#define LOOKUP_CACHE_SIZE  0
#define LOOKUP_CACHE_BYTES ((size_t)0U)
#endif

#if defined(CONFIG_SETTINGS_NVS_NAME_CACHE)
#define SETTINGS_CACHE_SIZE CONFIG_SETTINGS_NVS_NAME_CACHE_SIZE
#else
#define SETTINGS_CACHE_SIZE 0
#endif

/* Matches struct settings_nvs.cache entries in settings_nvs.h (2 x uint16_t) */
#define CACHE_BYTES (LOOKUP_CACHE_BYTES + ((size_t)SETTINGS_CACHE_SIZE * 2U * sizeof(uint16_t)))
#else
typedef void storage_fs_t;
#define LOOKUP_CACHE_SIZE   0
#define SETTINGS_CACHE_SIZE 0
#define CACHE_BYTES         ((size_t)0U)
#if defined(CONFIG_SETTINGS_FCB)
#define BACKEND_NAME "fcb"
#elif defined(CONFIG_SETTINGS_FILE)
#define BACKEND_NAME "file"
#else
#define BACKEND_NAME "other"
#endif
#endif /* CONFIG_SETTINGS_ZMS */

#if defined(CONFIG_TEST_SETTINGS_BENCH_WARMUP_FRESH)
#define WARMUP_NAME "fresh"
#else
#define WARMUP_NAME "steady"
#endif

#define SUBTREE  "bench/item"
#define NAME_LEN 32

enum bench_op {
	OP_ADD,
	OP_UPDATE,
	OP_DELETE,
	OP_READ,
	OP_SCAN,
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

struct gc_tracker {
	uint32_t last_sector;
	uint32_t switches;
	uint32_t collections;
};

struct scan_ctx {
	size_t count;
	int status;
};

#if defined(CONFIG_FLASH_SIMULATOR_STATS)
struct flash_io_stats {
	uint32_t read_calls;
	uint32_t bytes_read;
	uint32_t write_calls;
	uint32_t bytes_written;
	uint32_t erase_calls;
};
#endif

/* Entries currently stored, in insertion order */
static struct entry entries[CONFIG_TEST_SETTINGS_BENCH_ENTRIES];
static size_t entry_count;

/* One sample per timed operation */
static uint32_t samples[CONFIG_TEST_SETTINGS_BENCH_OPS];
static uint8_t op_samples[CONFIG_TEST_SETTINGS_BENCH_OPS];
static uint8_t gc_samples[CONFIG_TEST_SETTINGS_BENCH_OPS];

static const char *const op_names[OP_COUNT] = {"add", "update", "delete", "read", "scan"};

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
	return (end > start) ? (end - start) : 0U;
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
	static uint32_t state = CONFIG_TEST_SETTINGS_BENCH_SEED;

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

	for (size_t i = 0U; i < CONFIG_TEST_SETTINGS_BENCH_VALUE_SIZE; i++) {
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

static void remove_entry(size_t index)
{
	entry_count--;
	(void)memmove(&entries[index], &entries[index + 1U],
		      (entry_count - index) * sizeof(entries[0]));
}

static int op_add(uint32_t *ns)
{
	uint8_t value[CONFIG_TEST_SETTINGS_BENCH_VALUE_SIZE];
	struct entry *entry = &entries[entry_count];
	char name[NAME_LEN];
	perf_ts_t start;
	int rc;

	do {
		entry->key = prng_next();
	} while (key_in_use(entry->key));

	entry->version = 0U;
	make_name(name, entry->key);
	make_value(value, entry);

	start = perf_now();
	rc = settings_save_one(name, value, sizeof(value));
	*ns = perf_ns(start);
	if (rc != 0) {
		return rc;
	}

	entry_count++;

	return 0;
}

/* Overwrites an existing entry with a new value for the same name */
static int op_update(size_t index, uint32_t *ns)
{
	uint8_t value[CONFIG_TEST_SETTINGS_BENCH_VALUE_SIZE];
	struct entry next = entries[index];
	char name[NAME_LEN];
	perf_ts_t start;
	int rc;

	next.version++;
	make_name(name, next.key);
	make_value(value, &next);

	start = perf_now();
	rc = settings_save_one(name, value, sizeof(value));
	*ns = perf_ns(start);
	if (rc != 0) {
		return rc;
	}

	entries[index].version = next.version;

	return 0;
}

static int op_delete(size_t index, uint32_t *ns)
{
	char name[NAME_LEN];
	perf_ts_t start;
	int rc;

	make_name(name, entries[index].key);
	start = perf_now();
	rc = settings_delete(name);
	*ns = perf_ns(start);
	if (rc != 0) {
		return rc;
	}

	remove_entry(index);

	return 0;
}

static int op_read(size_t index, uint32_t *ns)
{
	uint8_t expected[CONFIG_TEST_SETTINGS_BENCH_VALUE_SIZE];
	uint8_t value[CONFIG_TEST_SETTINGS_BENCH_VALUE_SIZE];
	char name[NAME_LEN];
	perf_ts_t start;
	ssize_t len;

	make_name(name, entries[index].key);
	start = perf_now();
	len = settings_load_one(name, value, sizeof(value));
	*ns = perf_ns(start);
	if (len < 0) {
		return (int)len;
	}

	if ((size_t)len != sizeof(value)) {
		printk("ERR,read index %zu: unexpected length %zd\n", index, len);
		return -EBADMSG;
	}

	make_value(expected, &entries[index]);
	if (memcmp(value, expected, sizeof(expected)) != 0) {
		printk("ERR,read index %zu: value differs\n", index);
		return -EBADMSG;
	}

	return 0;
}

static int scan_cb(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg, void *param)
{
	uint8_t value[CONFIG_TEST_SETTINGS_BENCH_VALUE_SIZE];
	struct scan_ctx *ctx = param;
	ssize_t rc;

	ARG_UNUSED(key);

	if (len != sizeof(value)) {
		ctx->status = -EBADMSG;
		return -EBADMSG;
	}

	rc = read_cb(cb_arg, value, sizeof(value));
	if (rc != (ssize_t)sizeof(value)) {
		ctx->status = -EIO;
		return -EIO;
	}

	ctx->count++;

	return 0;
}

static int op_scan(uint32_t *ns)
{
	struct scan_ctx ctx = {0};
	perf_ts_t start;
	int rc;

	start = perf_now();
	rc = settings_load_subtree_direct(SUBTREE, scan_cb, &ctx);
	*ns = perf_ns(start);
	if (rc == 0) {
		rc = ctx.status;
	}
	if (rc != 0) {
		return rc;
	}

	if (ctx.count != entry_count) {
		printk("ERR,scan found %zu entries, expected %zu\n", ctx.count, entry_count);
		return -EBADMSG;
	}

	return 0;
}

#if HAS_KVSS_BACKEND
static uint32_t write_sector(const storage_fs_t *fs)
{
	return (uint32_t)(fs->ate_wra >> SECTOR_SHIFT);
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
#else
static enum bench_gc gc_track(struct gc_tracker *gc, const storage_fs_t *fs)
{
	ARG_UNUSED(gc);
	ARG_UNUSED(fs);

	return GC_NONE;
}
#endif /* HAS_KVSS_BACKEND */

static int bench_set(const char *name, size_t len, settings_read_cb read_cb, void *cb_arg)
{
	uint8_t value[CONFIG_TEST_SETTINGS_BENCH_VALUE_SIZE];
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

/* Warms caches and times a full settings_load() on the populated store */
static int time_settings_load(void)
{
	uint64_t ns = 0U;
	int rc;

	/* Refresh backend caches (e.g. ZMS ll_cache after deletes) so load_all
	 * measures a deterministic warm-cache load independent of the PRNG tail.
	 */
	rc = run_settings_load(NULL);
	if (rc != 0) {
		return rc;
	}

	rc = run_settings_load(&ns);
	if (rc != 0) {
		return rc;
	}

	printk("SUMMARY,load_all,count=1,min_ns=%" PRIu64 ",p50_ns=%" PRIu64 ",p95_ns=%" PRIu64
	       ",max_ns=%" PRIu64 ",mean_ns=%" PRIu64 "\n",
	       ns, ns, ns, ns, ns);

	return 0;
}

static bool warmup_done(const struct gc_tracker *gc, uint32_t writes)
{
	if (IS_ENABLED(CONFIG_TEST_SETTINGS_BENCH_WARMUP_FRESH)) {
		return true;
	}

	if (HAS_KVSS_BACKEND != 0) {
		return gc->collections >= 2U;
	}

	return writes >= (4U * (uint32_t)CONFIG_TEST_SETTINGS_BENCH_ENTRIES);
}

/* Stores the entries, then runs mixed warm-up operations until the configured
 * store state is reached
 */
static int warm_up(struct gc_tracker *gc, storage_fs_t *fs, uint32_t *writes)
{
	uint32_t warmup_state = (uint32_t)CONFIG_TEST_SETTINGS_BENCH_SEED ^ 0xA5A55A5AU;
	uint8_t value[CONFIG_TEST_SETTINGS_BENCH_VALUE_SIZE];
	char name[NAME_LEN];
	struct entry *entry;
	size_t idx;
	int rc = 0;

	if (warmup_state == 0U) {
		warmup_state = 1U;
	}

	while ((rc == 0) && (entry_count < CONFIG_TEST_SETTINGS_BENCH_ENTRIES)) {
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
	       (!warmup_done(gc, *writes) || (entry_count < CONFIG_TEST_SETTINGS_BENCH_ENTRIES))) {
		if (entry_count < CONFIG_TEST_SETTINGS_BENCH_ENTRIES) {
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
	if (roll < 5U) {
		return OP_SCAN;
	}

	if (roll < 25U) {
		return OP_READ;
	}

	if (roll < 50U) {
		return OP_UPDATE;
	}

	/* Keep the store close to full: delete when full, otherwise add three times out
	 * of four
	 */
	if ((entry_count == CONFIG_TEST_SETTINGS_BENCH_ENTRIES) || ((prng_next() % 4U) == 0U)) {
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

/* Copies the samples of one operation type without a sector switch, returning how many */
static size_t select_op_samples(uint32_t *out, size_t n, enum bench_op op)
{
	size_t count = 0U;

	for (size_t i = 0U; i < n; i++) {
		if ((op_samples[i] == (uint8_t)op) && (gc_samples[i] == (uint8_t)GC_NONE)) {
			out[count] = samples[i];
			count++;
		}
	}

	return count;
}

static void print_summaries(size_t n)
{
	static uint32_t values[CONFIG_TEST_SETTINGS_BENCH_OPS];
	static const struct {
		enum bench_gc kind;
		const char *metric;
	} gc_metrics[] = {
		{GC_SWITCH, "switch_op"},
		{GC_COLLECT, "gc_op"},
	};
	size_t count;

	/* Every operation of each type (excluding sector switches and GC) */
	for (size_t op = 0U; op < OP_COUNT; op++) {
		count = select_op_samples(values, n, (enum bench_op)op);
		print_summary(op_names[op], values, count);
	}

	/* Duration of operations that triggered a sector switch or closed-sector GC */
	for (size_t m = 0U; m < ARRAY_SIZE(gc_metrics); m++) {
		count = 0U;
		for (size_t i = 0U; i < n; i++) {
			if (gc_samples[i] == (uint8_t)gc_metrics[m].kind) {
				values[count] = samples[i];
				count++;
			}
		}
		print_summary(gc_metrics[m].metric, values, count);
	}
}

#if defined(CONFIG_FLASH_SIMULATOR_STATS)
static int flash_stat_cb(struct stats_hdr *hdr, void *arg, const char *name, uint16_t off)
{
	struct flash_io_stats *io = arg;
	uint32_t val;

	if (hdr->s_size != sizeof(val)) {
		return -EINVAL;
	}

	(void)memcpy(&val, (const uint8_t *)hdr + off, sizeof(val));

	if (strcmp(name, "flash_read_calls") == 0) {
		io->read_calls = val;
	} else if (strcmp(name, "bytes_read") == 0) {
		io->bytes_read = val;
	} else if (strcmp(name, "flash_write_calls") == 0) {
		io->write_calls = val;
	} else if (strcmp(name, "bytes_written") == 0) {
		io->bytes_written = val;
	} else if (strcmp(name, "flash_erase_calls") == 0) {
		io->erase_calls = val;
	}

	return 0;
}

static bool flash_io_read(struct flash_io_stats *io)
{
	struct stats_hdr *hdr;

	*io = (struct flash_io_stats){0};
	hdr = stats_group_find("flash_sim_stats");
	if (hdr == NULL) {
		return false;
	}

	return stats_walk(hdr, flash_stat_cb, io) == 0;
}
#endif /* CONFIG_FLASH_SIMULATOR_STATS */

static int erase_storage(void)
{
#if defined(SETTINGS_PARTITION)
#if defined(CONFIG_SETTINGS_ZMS_CUSTOM_SECTOR_COUNT) || defined(CONFIG_SETTINGS_NVS)
	struct flash_sector hw_sector;
	uint32_t sector_cnt = 1U;
	size_t max_len;
#endif
	const struct flash_area *fa;
	size_t erase_len;
	int rc;

	rc = flash_area_open(SETTINGS_PARTITION, &fa);
	if (rc != 0) {
		return rc;
	}

	erase_len = fa->fa_size;
#if defined(CONFIG_SETTINGS_ZMS_CUSTOM_SECTOR_COUNT) || defined(CONFIG_SETTINGS_NVS)
	rc = flash_area_get_sectors(SETTINGS_PARTITION, &sector_cnt, &hw_sector);
	if ((rc == 0) || (rc == -ENOMEM)) {
#if defined(CONFIG_SETTINGS_ZMS_CUSTOM_SECTOR_COUNT)
		max_len = (size_t)CONFIG_SETTINGS_ZMS_SECTOR_COUNT *
			  (size_t)CONFIG_SETTINGS_ZMS_SECTOR_SIZE_MULT * hw_sector.fs_size;
#else
		max_len = (size_t)CONFIG_SETTINGS_NVS_SECTOR_COUNT *
			  (size_t)CONFIG_SETTINGS_NVS_SECTOR_SIZE_MULT * hw_sector.fs_size;
#endif
		erase_len = MIN(fa->fa_size, max_len);
	} else {
		flash_area_close(fa);
		return rc;
	}
#endif

	rc = flash_area_flatten(fa, 0, erase_len);
	flash_area_close(fa);

	return rc;
#else
	return 0;
#endif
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
#if defined(CONFIG_FLASH_SIMULATOR_STATS)
	struct flash_io_stats io_before = {0};
	struct flash_io_stats io_after = {0};
	bool have_io_stats = false;
#endif
	struct gc_tracker gc = {0};
	storage_fs_t *fs = NULL;
	uint32_t sector_size = 0U;
	uint32_t sectors = 0U;
	uint32_t writes = 0U;
	enum bench_op op;
	size_t done = 0U;
	size_t index;
	uint32_t ns;
	int rc;

	perf_init();

	rc = erase_storage();
	if (rc != 0) {
		printk("ERR,erase failed %d\n", rc);
		return bench_exit(rc);
	}

	rc = settings_subsys_init();
#if HAS_KVSS_BACKEND
	if (rc == 0) {
		rc = settings_storage_get((void **)&fs);
		if ((rc == 0) && (fs == NULL)) {
			rc = -ENODEV;
		}
	}
#endif
	if (rc != 0) {
		printk("ERR,settings init failed %d\n", rc);
		return bench_exit(rc);
	}

#if HAS_KVSS_BACKEND
	gc.last_sector = write_sector(fs);
	sectors = (uint32_t)fs->sector_count;
	sector_size = (uint32_t)fs->sector_size;
#endif

	printk("CONFIG,board=%s,backend=" BACKEND_NAME ",entries=%d,value_size=%d,"
	       "warmup=" WARMUP_NAME ",ops=%d,seed=0x%08" PRIx32 ","
	       "lookup_cache_size=%d,settings_cache_size=%d,cache_bytes=%zu,"
	       "sectors=%" PRIu32 ",sector_size=%" PRIu32 "\n",
	       CONFIG_BOARD_TARGET, CONFIG_TEST_SETTINGS_BENCH_ENTRIES,
	       CONFIG_TEST_SETTINGS_BENCH_VALUE_SIZE, CONFIG_TEST_SETTINGS_BENCH_OPS,
	       (uint32_t)CONFIG_TEST_SETTINGS_BENCH_SEED, LOOKUP_CACHE_SIZE, SETTINGS_CACHE_SIZE,
	       CACHE_BYTES, sectors, sector_size);

	rc = warm_up(&gc, fs, &writes);
	if (rc != 0) {
		printk("ERR,warm up failed %d\n", rc);
		return bench_exit(rc);
	}

	printk("MEASURE_START,warm_up_writes=%" PRIu32 ",switches=%" PRIu32 ",gc=%" PRIu32 "\n",
	       writes, gc.switches, gc.collections);
	if (IS_ENABLED(CONFIG_TEST_SETTINGS_BENCH_VERBOSE)) {
		printk("CSV_HEADER,seq,op,entries,ns,gc\n");
	}

#if defined(CONFIG_FLASH_SIMULATOR_STATS)
	have_io_stats = flash_io_read(&io_before);
#endif

	while (done < CONFIG_TEST_SETTINGS_BENCH_OPS) {
		op = pick_op();
		index = ((op == OP_ADD) || (op == OP_SCAN)) ? entry_count
							    : (prng_next() % entry_count);
		ns = 0U;

		if (op == OP_ADD) {
			rc = op_add(&ns);
		} else if (op == OP_UPDATE) {
			rc = op_update(index, &ns);
		} else if (op == OP_DELETE) {
			rc = op_delete(index, &ns);
		} else if (op == OP_READ) {
			rc = op_read(index, &ns);
		} else {
			rc = op_scan(&ns);
		}
		if (rc != 0) {
			printk("ERR,seq %zu %s index %zu failed %d\n", done, op_names[op], index,
			       rc);
			break;
		}

		samples[done] = ns;
		op_samples[done] = (uint8_t)op;
		gc_samples[done] = (uint8_t)gc_track(&gc, fs);

		if (IS_ENABLED(CONFIG_TEST_SETTINGS_BENCH_VERBOSE)) {
			printk("CSV,%zu,%s,%zu,%" PRIu32 ",%u\n", done, op_names[op], entry_count,
			       ns, gc_samples[done]);
		}
		done++;
	}

#if defined(CONFIG_FLASH_SIMULATOR_STATS)
	if (have_io_stats && flash_io_read(&io_after)) {
		printk("FLASH_IO,read_calls=%" PRIu32 ",bytes_read=%" PRIu32 ",write_calls=%" PRIu32
		       ",bytes_written=%" PRIu32 ",erase_calls=%" PRIu32 "\n",
		       io_after.read_calls - io_before.read_calls,
		       io_after.bytes_read - io_before.bytes_read,
		       io_after.write_calls - io_before.write_calls,
		       io_after.bytes_written - io_before.bytes_written,
		       io_after.erase_calls - io_before.erase_calls);
	}
#endif

	print_summaries(done);
	printk("GC,switches=%" PRIu32 ",gc=%" PRIu32 "\n", gc.switches, gc.collections);

	if (rc == 0) {
		rc = time_settings_load();
	}

	return bench_exit(rc);
}
