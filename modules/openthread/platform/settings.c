/*
 * Copyright (c) 2019 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <zephyr/random/random.h>

#include <openthread/platform/settings.h>

LOG_MODULE_REGISTER(net_otPlat_settings, CONFIG_OPENTHREAD_PLATFORM_LOG_LEVEL);

#define OT_SETTINGS_ROOT_KEY "ot"
#define OT_SETTINGS_MAX_PATH_LEN 32

struct ot_setting_delete_ctx {
	/* Setting subtree to delete. */
	const char *subtree;

	/* Current entry index, used to iterate over multiple setting
	 * instances.
	 */
	int index;

	/* Target index to delete. -1 to delete entire subtree. */
	int target_index;

	/* Operation result. */
	int status;

	/* Indicates if delete subtree root. */
	bool delete_subtree_root;
};

static int ot_setting_delete_cb(const char *key, size_t len,
				settings_read_cb read_cb, void *cb_arg,
				void *param)
{
	int ret;
	char path[OT_SETTINGS_MAX_PATH_LEN];
	struct ot_setting_delete_ctx *ctx =
		(struct ot_setting_delete_ctx *)param;

	ARG_UNUSED(len);
	ARG_UNUSED(read_cb);
	ARG_UNUSED(cb_arg);

	if ((ctx->target_index != -1) && (ctx->target_index != ctx->index)) {
		ctx->index++;
		return 0;
	}

	if (key == NULL && ctx->delete_subtree_root == false) {
		return 0;
	}

	ret = snprintk(path, sizeof(path), "%s%s%s", ctx->subtree,
		       key ? "/" : "", key ? key : "");
	__ASSERT(ret < sizeof(path), "Setting path buffer too small.");

	LOG_DBG("Removing: %s", path);

	ret = settings_delete(path);
	if (ret != 0) {
		LOG_ERR("Failed to remove setting %s, ret %d", path,
			ret);
		__ASSERT_NO_MSG(false);
	}

	ctx->status = 0;

	if (ctx->target_index == ctx->index) {
		/* Break the loop on index match, otherwise it was -1
		 * (delete all).
		 */
		return 1;
	}

	return 0;
}

static int ot_setting_delete_subtree(int key, int index, bool delete_subtree_root)
{
	int ret;
	char subtree[OT_SETTINGS_MAX_PATH_LEN];
	struct ot_setting_delete_ctx delete_ctx = {
		.subtree = subtree,
		.status = -ENOENT,
		.target_index = index,
		.delete_subtree_root = delete_subtree_root,
	};

	if (key == -1) {
		ret = snprintk(subtree, sizeof(subtree), "%s",
			       OT_SETTINGS_ROOT_KEY);
	} else {
		ret = snprintk(subtree, sizeof(subtree), "%s/%x",
			       OT_SETTINGS_ROOT_KEY, key);
	}
	__ASSERT(ret < sizeof(subtree), "Setting path buffer too small.");

	ret = settings_load_subtree_direct(subtree, ot_setting_delete_cb,
					   &delete_ctx);
	if (ret != 0) {
		LOG_ERR("Failed to delete OT subtree %s, index %d, ret %d",
			subtree, index, ret);
		__ASSERT_NO_MSG(false);
	}

	return delete_ctx.status;
}

static bool ot_setting_exists(const char *path)
{
	return settings_get_val_len(path) > 0;
}

struct ot_setting_read_ctx {
	/* Buffer for the setting. */
	uint8_t *value;

	/* Buffer length on input, setting length read on output. */
	uint16_t *length;

	/* Current entry index, used to iterate over multiple setting
	 * instances.
	 */
	int index;

	/* Target instance to read. */
	int target_index;

	/* Operation result. */
	int status;
};

static int ot_setting_read_cb(const char *key, size_t len,
			      settings_read_cb read_cb, void *cb_arg,
			      void *param)
{
	int ret;
	struct ot_setting_read_ctx *ctx = (struct ot_setting_read_ctx *)param;

	ARG_UNUSED(len);
	ARG_UNUSED(read_cb);
	ARG_UNUSED(cb_arg);

	if (ctx->target_index != ctx->index) {
		ctx->index++;
		return 0;
	}

	/* Found setting, break the loop. */

	if ((ctx->value == NULL) || (ctx->length == NULL)) {
		goto out;
	}

	if (*(ctx->length) < len) {
		len = *(ctx->length);
	}

	ret = read_cb(cb_arg, ctx->value, len);
	if (ret <= 0) {
		LOG_ERR("Failed to read the setting, ret: %d", ret);
		ctx->status = -EIO;
		return 1;
	}

out:
	if (ctx->length != NULL) {
		*(ctx->length) = len;
	}

	ctx->status = 0;

	return 1;
}

#if defined(CONFIG_OPENTHREAD_PLATFORM_SETTINGS_RAM_INDEX)

#define OT_MULTI_SLOT_SUFFIX_MAX_LEN 16

struct ot_key_slot {
	uint16_t key;
	char suffix[OT_MULTI_SLOT_SUFFIX_MAX_LEN];
};

static struct ot_key_slot s_multi_slots[CONFIG_OPENTHREAD_PLATFORM_SETTINGS_RAM_INDEX_SIZE];
static uint16_t s_multi_slot_count;
static bool s_ram_index_initialized;

static int ot_init_index_cb(const char *key, size_t len,
			    settings_read_cb read_cb, void *cb_arg,
			    void *param)
{
	const char *slash;
	char *endptr;
	long key_id;

	ARG_UNUSED(len);
	ARG_UNUSED(read_cb);
	ARG_UNUSED(cb_arg);
	ARG_UNUSED(param);

	if (key == NULL) {
		return 0;
	}

	slash = strchr(key, '/');
	if (slash != NULL) {
		key_id = strtol(key, &endptr, 16);
		if (endptr == slash) {
			if (s_multi_slot_count < ARRAY_SIZE(s_multi_slots)) {
				s_multi_slots[s_multi_slot_count].key = (uint16_t)key_id;
				strncpy(s_multi_slots[s_multi_slot_count].suffix, slash + 1,
					sizeof(s_multi_slots[0].suffix) - 1);
				s_multi_slots[s_multi_slot_count].suffix[
					sizeof(s_multi_slots[0].suffix) - 1] = '\0';
				s_multi_slot_count++;
			} else {
				LOG_WRN("RAM index full (%zu entries) during load",
					ARRAY_SIZE(s_multi_slots));
			}
		}
	}

	return 0;
}

static void ot_init_ram_index(void)
{
	s_multi_slot_count = 0;
	(void)settings_load_subtree_direct(OT_SETTINGS_ROOT_KEY, ot_init_index_cb, NULL);
	s_ram_index_initialized = true;
}

static int ot_find_multi_slot(uint16_t key, int index)
{
	int match_idx = 0;

	for (uint16_t i = 0; i < s_multi_slot_count; i++) {
		if (s_multi_slots[i].key == key) {
			if (match_idx == index) {
				return (int)i;
			}
			match_idx++;
		}
	}

	return -1;
}

static bool ot_has_multi_slots(uint16_t key)
{
	for (uint16_t i = 0; i < s_multi_slot_count; i++) {
		if (s_multi_slots[i].key == key) {
			return true;
		}
	}

	return false;
}

static void ot_remove_multi_slot_by_idx(uint16_t slot_idx)
{
	if (slot_idx < s_multi_slot_count) {
		memmove(&s_multi_slots[slot_idx], &s_multi_slots[slot_idx + 1],
			(s_multi_slot_count - 1 - slot_idx) * sizeof(struct ot_key_slot));
		s_multi_slot_count--;
	}
}

#endif /* CONFIG_OPENTHREAD_PLATFORM_SETTINGS_RAM_INDEX */

/* OpenThread APIs */

void otPlatSettingsInit(otInstance *aInstance, const uint16_t *aSensitiveKeys,
			uint16_t aSensitiveKeysLength)
{
	int ret;

	ARG_UNUSED(aInstance);
	ARG_UNUSED(aSensitiveKeys);
	ARG_UNUSED(aSensitiveKeysLength);

	ret = settings_subsys_init();
	if (ret != 0) {
		LOG_ERR("settings_subsys_init failed (ret %d)", ret);
	}

#if defined(CONFIG_OPENTHREAD_PLATFORM_SETTINGS_RAM_INDEX)
	ot_init_ram_index();
#endif
}

otError otPlatSettingsGet(otInstance *aInstance, uint16_t aKey, int aIndex,
			  uint8_t *aValue, uint16_t *aValueLength)
{
	int ret;
	char path[OT_SETTINGS_MAX_PATH_LEN];
	struct ot_setting_read_ctx read_ctx = {
		.value = aValue,
		.length = (uint16_t *)aValueLength,
		.status = -ENOENT,
		.target_index = 0
	};

	ARG_UNUSED(aInstance);

	LOG_DBG("%s Entry aKey %u aIndex %d", __func__, aKey, aIndex);

#if defined(CONFIG_OPENTHREAD_PLATFORM_SETTINGS_RAM_INDEX)
	if (s_ram_index_initialized) {
		int slot_idx = ot_find_multi_slot(aKey, aIndex);

		if (slot_idx >= 0) {
			ret = snprintk(path, sizeof(path), "%s/%x/%s",
				       OT_SETTINGS_ROOT_KEY, aKey,
				       s_multi_slots[slot_idx].suffix);
			__ASSERT(ret < sizeof(path), "Setting path buffer too small.");

			ret = settings_load_subtree_direct(path, ot_setting_read_cb, &read_ctx);
			if (ret != 0) {
				LOG_ERR("Failed to load OT setting %s, ret %d", path, ret);
			}

			if (read_ctx.status != 0) {
				return OT_ERROR_NOT_FOUND;
			}

			return OT_ERROR_NONE;
		}

		if (ot_has_multi_slots(aKey)) {
			return OT_ERROR_NOT_FOUND;
		}

		if (aIndex != 0) {
			return OT_ERROR_NOT_FOUND;
		}

		ret = snprintk(path, sizeof(path), "%s/%x", OT_SETTINGS_ROOT_KEY, aKey);
		__ASSERT(ret < sizeof(path), "Setting path buffer too small.");

		ret = settings_load_subtree_direct(path, ot_setting_read_cb, &read_ctx);
		if (ret != 0) {
			LOG_ERR("Failed to load OT setting aKey %d, ret %d", aKey, ret);
		}

		if (read_ctx.status != 0) {
			return OT_ERROR_NOT_FOUND;
		}

		return OT_ERROR_NONE;
	}
#endif /* CONFIG_OPENTHREAD_PLATFORM_SETTINGS_RAM_INDEX */

	read_ctx.target_index = aIndex;
	ret = snprintk(path, sizeof(path), "%s/%x", OT_SETTINGS_ROOT_KEY, aKey);
	__ASSERT(ret < sizeof(path), "Setting path buffer too small.");

	ret = settings_load_subtree_direct(path, ot_setting_read_cb, &read_ctx);
	if (ret != 0) {
		LOG_ERR("Failed to load OT setting aKey %d, aIndex %d, ret %d",
			aKey, aIndex, ret);
	}

	if (read_ctx.status != 0) {
		LOG_DBG("aKey %u aIndex %d not found", aKey, aIndex);
		return OT_ERROR_NOT_FOUND;
	}

	return OT_ERROR_NONE;
}

otError otPlatSettingsSet(otInstance *aInstance, uint16_t aKey,
			  const uint8_t *aValue, uint16_t aValueLength)
{
	int ret;
	char path[OT_SETTINGS_MAX_PATH_LEN];

	ARG_UNUSED(aInstance);

	LOG_DBG("%s Entry aKey %u", __func__, aKey);

#if defined(CONFIG_OPENTHREAD_PLATFORM_SETTINGS_RAM_INDEX)
	if (s_ram_index_initialized) {
		for (int i = (int)s_multi_slot_count - 1; i >= 0; i--) {
			if (s_multi_slots[i].key == aKey) {
				ret = snprintk(path, sizeof(path), "%s/%x/%s",
					       OT_SETTINGS_ROOT_KEY, aKey,
					       s_multi_slots[i].suffix);
				__ASSERT(ret < sizeof(path), "Setting path buffer too small.");
				(void)settings_delete(path);
				ot_remove_multi_slot_by_idx((uint16_t)i);
			}
		}
	} else {
		(void)ot_setting_delete_subtree((int)aKey, -1, false);
	}
#else
	(void)ot_setting_delete_subtree((int)aKey, -1, false);
#endif

	ret = snprintk(path, sizeof(path), "%s/%x", OT_SETTINGS_ROOT_KEY, aKey);
	__ASSERT(ret < sizeof(path), "Setting path buffer too small.");

	ret = settings_save_one(path, aValue, aValueLength);
	if (ret != 0) {
		LOG_ERR("Failed to store setting %d, ret %d", aKey, ret);
		return OT_ERROR_NO_BUFS;
	}

	return OT_ERROR_NONE;
}

otError otPlatSettingsAdd(otInstance *aInstance, uint16_t aKey,
			  const uint8_t *aValue, uint16_t aValueLength)
{
	int ret;
	char path[OT_SETTINGS_MAX_PATH_LEN];

	ARG_UNUSED(aInstance);

	LOG_DBG("%s Entry aKey %u", __func__, aKey);

#if defined(CONFIG_OPENTHREAD_PLATFORM_SETTINGS_RAM_INDEX)
	if (s_ram_index_initialized) {
		if (s_multi_slot_count >= ARRAY_SIZE(s_multi_slots)) {
			LOG_WRN("RAM index full (%zu entries), cannot add key %u",
				ARRAY_SIZE(s_multi_slots), aKey);
			return OT_ERROR_NO_BUFS;
		}

		char suffix[OT_MULTI_SLOT_SUFFIX_MAX_LEN];
		uint32_t rand_val;
		bool exists;

		do {
			rand_val = sys_rand32_get();
			snprintk(suffix, sizeof(suffix), "%08x", rand_val);
			exists = false;
			for (uint16_t i = 0; i < s_multi_slot_count; i++) {
				if ((s_multi_slots[i].key == aKey) &&
				    (strncmp(s_multi_slots[i].suffix, suffix,
					     sizeof(suffix)) == 0)) {
					exists = true;
					break;
				}
			}
		} while (exists);

		ret = snprintk(path, sizeof(path), "%s/%x/%s",
			       OT_SETTINGS_ROOT_KEY, aKey, suffix);
		__ASSERT(ret < sizeof(path), "Setting path buffer too small.");

		ret = settings_save_one(path, aValue, aValueLength);
		if (ret != 0) {
			LOG_ERR("Failed to store setting %d, ret %d", aKey, ret);
			return OT_ERROR_NO_BUFS;
		}

		s_multi_slots[s_multi_slot_count].key = aKey;
		strncpy(s_multi_slots[s_multi_slot_count].suffix, suffix,
			sizeof(s_multi_slots[0].suffix) - 1);
		s_multi_slots[s_multi_slot_count].suffix[
			sizeof(s_multi_slots[0].suffix) - 1] = '\0';
		s_multi_slot_count++;

		return OT_ERROR_NONE;
	}
#endif

	do {
		ret = snprintk(path, sizeof(path), "%s/%x/%08x",
			       OT_SETTINGS_ROOT_KEY, aKey, sys_rand32_get());
		__ASSERT(ret < sizeof(path), "Setting path buffer too small.");
	} while (ot_setting_exists(path));

	ret = settings_save_one(path, aValue, aValueLength);
	if (ret != 0) {
		LOG_ERR("Failed to store setting %d, ret %d", aKey, ret);
		return OT_ERROR_NO_BUFS;
	}

	return OT_ERROR_NONE;
}

otError otPlatSettingsDelete(otInstance *aInstance, uint16_t aKey, int aIndex)
{
	int ret;

	ARG_UNUSED(aInstance);

	LOG_DBG("%s Entry aKey %u aIndex %d", __func__, aKey, aIndex);

#if defined(CONFIG_OPENTHREAD_PLATFORM_SETTINGS_RAM_INDEX)
	if (s_ram_index_initialized) {
		char path[OT_SETTINGS_MAX_PATH_LEN];

		if (aIndex < 0) {
			bool found = false;

			for (int i = (int)s_multi_slot_count - 1; i >= 0; i--) {
				if (s_multi_slots[i].key == aKey) {
					ret = snprintk(path, sizeof(path), "%s/%x/%s",
						       OT_SETTINGS_ROOT_KEY, aKey,
						       s_multi_slots[i].suffix);
					__ASSERT(ret < sizeof(path),
						 "Setting path buffer too small.");
					(void)settings_delete(path);
					ot_remove_multi_slot_by_idx((uint16_t)i);
					found = true;
				}
			}

			ret = snprintk(path, sizeof(path), "%s/%x",
				       OT_SETTINGS_ROOT_KEY, aKey);
			__ASSERT(ret < sizeof(path), "Setting path buffer too small.");
			if (ot_setting_exists(path)) {
				(void)settings_delete(path);
				found = true;
			}

			return found ? OT_ERROR_NONE : OT_ERROR_NOT_FOUND;
		}

		int slot_idx = ot_find_multi_slot(aKey, aIndex);

		if (slot_idx >= 0) {
			ret = snprintk(path, sizeof(path), "%s/%x/%s",
				       OT_SETTINGS_ROOT_KEY, aKey,
				       s_multi_slots[slot_idx].suffix);
			__ASSERT(ret < sizeof(path), "Setting path buffer too small.");

			ret = settings_delete(path);
			if (ret != 0) {
				LOG_ERR("Failed to delete %s, ret %d", path, ret);
				return OT_ERROR_NOT_FOUND;
			}

			ot_remove_multi_slot_by_idx((uint16_t)slot_idx);
			return OT_ERROR_NONE;
		}

		if (ot_has_multi_slots(aKey)) {
			return OT_ERROR_NOT_FOUND;
		}

		if (aIndex == 0) {
			ret = snprintk(path, sizeof(path), "%s/%x",
				       OT_SETTINGS_ROOT_KEY, aKey);
			__ASSERT(ret < sizeof(path), "Setting path buffer too small.");

			if (ot_setting_exists(path)) {
				ret = settings_delete(path);
				return (ret == 0) ? OT_ERROR_NONE : OT_ERROR_NOT_FOUND;
			}
		}

		return OT_ERROR_NOT_FOUND;
	}
#endif

	ret = ot_setting_delete_subtree(aKey, aIndex, true);
	if (ret != 0) {
		LOG_DBG("Entry not found aKey %u aIndex %d", aKey, aIndex);
		return OT_ERROR_NOT_FOUND;
	}

	return OT_ERROR_NONE;
}

void otPlatSettingsWipe(otInstance *aInstance)
{
	ARG_UNUSED(aInstance);

#if defined(CONFIG_OPENTHREAD_PLATFORM_SETTINGS_RAM_INDEX)
	s_multi_slot_count = 0;
#endif

	(void)ot_setting_delete_subtree(-1, -1, true);
}

void otPlatSettingsDeinit(otInstance *aInstance)
{
	ARG_UNUSED(aInstance);

#if defined(CONFIG_OPENTHREAD_PLATFORM_SETTINGS_RAM_INDEX)
	s_multi_slot_count = 0;
	s_ram_index_initialized = false;
#endif
}
