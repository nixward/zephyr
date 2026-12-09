/* SPDX-License-Identifier: Apache-2.0 */
/* Copyright (c) 2022 Nordic semiconductor ASA */

#include <zephyr/kernel.h>
#include <zephyr/ztest.h>
#include <errno.h>
#include <zephyr/settings/settings.h>
#include <zephyr/fs/fs.h>

ZTEST(settings_functional, test_setting_storage_get)
{
	int rc;
	void *storage;

	struct fs_dirent entry;

	rc = settings_storage_get(&storage);
	zassert_equal(0, rc, "Can't fetch storage reference (err=%d)", rc);

	zassert_not_null(storage, "Null reference.");

	rc = fs_stat((const char *)storage, &entry);

	zassert_true(rc >= 0, "Can't find the file (err=%d)", rc);
}

#define FLOAD_SUBTREE   "fload"
#define FLOAD_KEYS      3U
#define FLOAD_PAD_SAVES 40U

enum fload_action {
	FLOAD_NONE,
	FLOAD_DELETE_NEXT,
	FLOAD_SAVE_NEXT,
	FLOAD_RESAVE_CURRENT,
	FLOAD_COMPRESS_AND_DELETE_NEXT,
};

struct fload_ctx {
	enum fload_action action;
	uint32_t count[FLOAD_KEYS];
	uint32_t value[FLOAD_KEYS];
};

static void fload_save(const char *key, uint32_t val)
{
	char path[32];
	int rc;

	(void)snprintk(path, sizeof(path), FLOAD_SUBTREE "/%s", key);
	rc = settings_save_one(path, &val, sizeof(val));
	zassert_equal(rc, 0, "Failed to save %s (err %d)", path, rc);
}

static void fload_delete(const char *key)
{
	char path[32];
	int rc;

	(void)snprintk(path, sizeof(path), FLOAD_SUBTREE "/%s", key);
	rc = settings_delete(path);
	zassert_equal(rc, 0, "Failed to delete %s (err %d)", path, rc);
}

static void fload_act(struct fload_ctx *ctx, uint32_t idx, uint32_t val)
{
	uint32_t i;

	if (idx != 0U) {
		return;
	}

	switch (ctx->action) {
	case FLOAD_DELETE_NEXT:
		fload_delete("1");
		break;
	case FLOAD_SAVE_NEXT:
		fload_save("1", 21U);
		break;
	case FLOAD_RESAVE_CURRENT:
		fload_save("0", val + 1U);
		break;
	case FLOAD_COMPRESS_AND_DELETE_NEXT:
		/* Write enough lines to exceed CONFIG_SETTINGS_FILE_MAX_LINES */
		for (i = 0U; i < FLOAD_PAD_SAVES; i++) {
			fload_save("pad", i + 1U);
		}
		fload_delete("1");
		break;
	default:
		break;
	}
}

static int fload_cb(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg,
		    void *param)
{
	struct fload_ctx *ctx = param;
	uint32_t val = 0U;
	uint32_t idx;
	ssize_t rc;

	if ((key == NULL) || (key[0] < '0') || (key[0] >= ('0' + FLOAD_KEYS)) ||
	    (key[1] != '\0')) {
		/* Not one of the keys under test */
		return 0;
	}

	idx = (uint32_t)(key[0] - '0');
	zassert_equal(len, sizeof(val), "Unexpected length %zu for %s", len, key);
	rc = read_cb(cb_arg, &val, sizeof(val));
	zassert_equal(rc, sizeof(val), "Failed to read %s (err %zd)", key, rc);

	ctx->count[idx]++;
	ctx->value[idx] = val;
	fload_act(ctx, idx, val);

	return 0;
}

static void fload_setup(void)
{
	char key[4];
	uint32_t i;

	zassert_equal(settings_subsys_init(), 0, "Failed to initialize settings");
	for (i = 0U; i < FLOAD_KEYS; i++) {
		(void)snprintk(key, sizeof(key), "%u", i);
		fload_save(key, 10U + i);
	}
}

static void fload_run(struct fload_ctx *ctx, enum fload_action action)
{
	int rc;

	(void)memset(ctx, 0, sizeof(*ctx));
	ctx->action = action;
	rc = settings_load_subtree_direct(FLOAD_SUBTREE, fload_cb, ctx);
	zassert_equal(rc, 0, "Load failed (err %d)", rc);
}

static void fload_check(const struct fload_ctx *ctx, const uint32_t *count, const uint32_t *value)
{
	uint32_t i;

	for (i = 0U; i < FLOAD_KEYS; i++) {
		zassert_equal(ctx->count[i], count[i], "Key %u loaded %u times, expected %u", i,
			      ctx->count[i], count[i]);
		if (count[i] != 0U) {
			zassert_equal(ctx->value[i], value[i], "Key %u loaded as %u, expected %u",
				      i, ctx->value[i], value[i]);
		}
	}
}

static void fload_teardown(void)
{
	struct fload_ctx ctx;
	char key[4];
	uint32_t i;

	for (i = 0U; i < FLOAD_KEYS; i++) {
		(void)snprintk(key, sizeof(key), "%u", i);
		fload_delete(key);
	}
	fload_delete("pad");

	fload_run(&ctx, FLOAD_NONE);
	fload_check(&ctx, (const uint32_t[]){0U, 0U, 0U}, NULL);
}

/* A handler deleting a setting the load has not reached yet: the load must skip it */
ZTEST(settings_functional, test_file_delete_upcoming_during_load)
{
	struct fload_ctx ctx;

	fload_setup();

	fload_run(&ctx, FLOAD_DELETE_NEXT);
	fload_check(&ctx, (const uint32_t[]){1U, 0U, 1U}, (const uint32_t[]){10U, 0U, 12U});

	fload_run(&ctx, FLOAD_NONE);
	fload_check(&ctx, (const uint32_t[]){1U, 0U, 1U}, (const uint32_t[]){10U, 0U, 12U});

	fload_teardown();
}

/* A handler saving a setting the load has not reached yet: the load must pass the new value */
ZTEST(settings_functional, test_file_save_upcoming_during_load)
{
	struct fload_ctx ctx;

	fload_setup();

	fload_run(&ctx, FLOAD_SAVE_NEXT);
	fload_check(&ctx, (const uint32_t[]){1U, 1U, 1U}, (const uint32_t[]){10U, 21U, 12U});

	fload_teardown();
}

/* A handler saving the setting it was given: the load must not pass it again */
ZTEST(settings_functional, test_file_resave_current_during_load)
{
	struct fload_ctx ctx;

	fload_setup();

	fload_run(&ctx, FLOAD_RESAVE_CURRENT);
	fload_check(&ctx, (const uint32_t[]){1U, 1U, 1U}, (const uint32_t[]){10U, 11U, 12U});

	fload_run(&ctx, FLOAD_NONE);
	fload_check(&ctx, (const uint32_t[]){1U, 1U, 1U}, (const uint32_t[]){11U, 11U, 12U});

	fload_teardown();
}

/* A handler writing past the compression threshold, then deleting an upcoming setting */
ZTEST(settings_functional, test_file_compress_during_load)
{
	struct fload_ctx ctx;

	fload_setup();

	fload_run(&ctx, FLOAD_COMPRESS_AND_DELETE_NEXT);
	fload_check(&ctx, (const uint32_t[]){1U, 0U, 1U}, (const uint32_t[]){10U, 0U, 12U});

	fload_run(&ctx, FLOAD_NONE);
	fload_check(&ctx, (const uint32_t[]){1U, 0U, 1U}, (const uint32_t[]){10U, 0U, 12U});

	fload_teardown();
}

ZTEST_SUITE(settings_functional, NULL, NULL, NULL, NULL, NULL);
