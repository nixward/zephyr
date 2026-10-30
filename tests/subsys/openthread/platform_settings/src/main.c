/*
 * Copyright (c) 2026 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/ztest.h>

#include <openthread/error.h>
#include <openthread/platform/settings.h>

#define TEST_KEY_ACTIVE_DATASET 0x0001
#define TEST_KEY_CHILD_INFO     0x0005
#define TEST_KEY_ON_LINK_PREFIX 0x0010

static void test_settings_wipe_clean(void)
{
	otPlatSettingsWipe(NULL);
}

static void *test_setup(void)
{
	otPlatSettingsInit(NULL, NULL, 0);
	test_settings_wipe_clean();
	return NULL;
}

static void test_before(void *fixture)
{
	ARG_UNUSED(fixture);
	test_settings_wipe_clean();
}

static void test_after(void *fixture)
{
	ARG_UNUSED(fixture);
	test_settings_wipe_clean();
}

ZTEST(ot_platform_settings, test_single_instance_set_get_delete)
{
	uint8_t write_buf[16] = "active_dataset1";
	uint8_t read_buf[32];
	uint16_t read_len = sizeof(read_buf);
	otError err;

	/* Get before set -> NOT_FOUND */
	err = otPlatSettingsGet(NULL, TEST_KEY_ACTIVE_DATASET, 0, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NOT_FOUND, "Expected NOT_FOUND for unset key");

	/* Set value */
	err = otPlatSettingsSet(NULL, TEST_KEY_ACTIVE_DATASET, write_buf,
				strlen((char *)write_buf));
	zassert_equal(err, OT_ERROR_NONE, "Failed to set single-instance key");

	/* Get index 0 -> success */
	memset(read_buf, 0, sizeof(read_buf));
	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_ACTIVE_DATASET, 0, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NONE, "Failed to get single-instance key");
	zassert_equal(read_len, strlen((char *)write_buf), "Length mismatch");
	zassert_mem_equal(read_buf, write_buf, read_len, "Data mismatch");

	/* Get index 1 -> NOT_FOUND */
	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_ACTIVE_DATASET, 1, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NOT_FOUND, "Expected NOT_FOUND for index 1");

	/* Overwrite with new value */
	uint8_t updated_buf[20] = "dataset_updated_2";

	err = otPlatSettingsSet(NULL, TEST_KEY_ACTIVE_DATASET, updated_buf,
				strlen((char *)updated_buf));
	zassert_equal(err, OT_ERROR_NONE, "Failed to update single-instance key");

	memset(read_buf, 0, sizeof(read_buf));
	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_ACTIVE_DATASET, 0, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NONE, "Failed to get updated single-instance key");
	zassert_equal(read_len, strlen((char *)updated_buf), "Length mismatch");
	zassert_mem_equal(read_buf, updated_buf, read_len, "Data mismatch");

	/* Delete single key */
	err = otPlatSettingsDelete(NULL, TEST_KEY_ACTIVE_DATASET, 0);
	zassert_equal(err, OT_ERROR_NONE, "Failed to delete single-instance key");

	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_ACTIVE_DATASET, 0, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NOT_FOUND, "Key should be deleted");
}

ZTEST(ot_platform_settings, test_multi_instance_add_get_order)
{
	const int count = 6;
	char write_items[count][16];
	bool found[count];
	uint8_t read_buf[32];
	uint16_t read_len;
	otError err;

	memset(found, 0, sizeof(found));

	for (int i = 0; i < count; i++) {
		snprintk(write_items[i], sizeof(write_items[i]), "child_%02d", i);
		err = otPlatSettingsAdd(NULL, TEST_KEY_CHILD_INFO,
					(const uint8_t *)write_items[i],
					strlen(write_items[i]));
		zassert_equal(err, OT_ERROR_NONE, "Failed to add multi-instance entry %d", i);
	}

	/* Read back all entries. OpenThread multiset contract requires that all instances
	 * are returned across indices 0 .. count-1 without omission or duplicate.
	 */
	for (int i = 0; i < count; i++) {
		int match = -1;

		memset(read_buf, 0, sizeof(read_buf));
		read_len = sizeof(read_buf);
		err = otPlatSettingsGet(NULL, TEST_KEY_CHILD_INFO, i, read_buf, &read_len);
		zassert_equal(err, OT_ERROR_NONE, "Failed to get multi-instance entry %d", i);

		for (int j = 0; j < count; j++) {
			if ((read_len == strlen(write_items[j])) &&
			    (memcmp(read_buf, write_items[j], read_len) == 0)) {
				match = j;
				break;
			}
		}

		zassert_true(match >= 0, "Read item at index %d not found in written items", i);
		zassert_false(found[match], "Duplicate item returned at index %d", i);
		found[match] = true;
	}

	for (int i = 0; i < count; i++) {
		zassert_true(found[i], "Written item %d was not returned", i);
	}

	/* Index >= count must return OT_ERROR_NOT_FOUND */
	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_CHILD_INFO, count, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NOT_FOUND, "Out-of-bounds index should return NOT_FOUND");

	err = otPlatSettingsGet(NULL, TEST_KEY_CHILD_INFO, count + 10, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NOT_FOUND, "High index should return NOT_FOUND");
}

ZTEST(ot_platform_settings, test_multi_instance_delete_middle_and_compact)
{
	const int count = 5;
	char write_items[count][16];
	uint8_t read_buf[32];
	uint8_t deleted_val[32];
	uint16_t deleted_len;
	uint16_t read_len;
	otError err;

	for (int i = 0; i < count; i++) {
		snprintk(write_items[i], sizeof(write_items[i]), "item_%d", i);
		err = otPlatSettingsAdd(NULL, TEST_KEY_CHILD_INFO,
					(const uint8_t *)write_items[i],
					strlen(write_items[i]));
		zassert_equal(err, OT_ERROR_NONE, "Add failed");
	}

	/* Read element at index 2 before deletion to identify what is being removed */
	deleted_len = sizeof(deleted_val);
	err = otPlatSettingsGet(NULL, TEST_KEY_CHILD_INFO, 2, deleted_val, &deleted_len);
	zassert_equal(err, OT_ERROR_NONE, "Failed to read index 2 before deletion");

	/* Delete middle element at index 2 */
	err = otPlatSettingsDelete(NULL, TEST_KEY_CHILD_INFO, 2);
	zassert_equal(err, OT_ERROR_NONE, "Failed to delete middle index");

	/* Now remaining count must be 4, and deleted_val must not appear */
	for (int i = 0; i < 4; i++) {
		memset(read_buf, 0, sizeof(read_buf));
		read_len = sizeof(read_buf);
		err = otPlatSettingsGet(NULL, TEST_KEY_CHILD_INFO, i, read_buf, &read_len);
		zassert_equal(err, OT_ERROR_NONE, "Failed to get element %d after deletion", i);
		zassert_false((read_len == deleted_len) &&
			      (memcmp(read_buf, deleted_val, read_len) == 0),
			      "Deleted value reappeared at index %d", i);
	}

	/* Index 4 must now be NOT_FOUND */
	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_CHILD_INFO, 4, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NOT_FOUND, "Index 4 should now be NOT_FOUND");

	/* Delete all remaining items with index = -1 */
	err = otPlatSettingsDelete(NULL, TEST_KEY_CHILD_INFO, -1);
	zassert_equal(err, OT_ERROR_NONE, "Failed to delete all items with index -1");

	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_CHILD_INFO, 0, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NOT_FOUND, "All items should be removed");
}

ZTEST(ot_platform_settings, test_multiple_keys_coexistence)
{
	uint8_t read_buf[32];
	uint16_t read_len;
	otError err;
	bool found_c0 = false;
	bool found_c1 = false;
	bool found_p0 = false;
	bool found_p1 = false;

	/* Interleave additions to KEY_CHILD_INFO and KEY_ON_LINK_PREFIX */
	err = otPlatSettingsAdd(NULL, TEST_KEY_CHILD_INFO, (const uint8_t *)"c0", 2);
	zassert_equal(err, OT_ERROR_NONE, "Add c0 failed");
	err = otPlatSettingsAdd(NULL, TEST_KEY_ON_LINK_PREFIX, (const uint8_t *)"p0", 2);
	zassert_equal(err, OT_ERROR_NONE, "Add p0 failed");
	err = otPlatSettingsAdd(NULL, TEST_KEY_CHILD_INFO, (const uint8_t *)"c1", 2);
	zassert_equal(err, OT_ERROR_NONE, "Add c1 failed");
	err = otPlatSettingsAdd(NULL, TEST_KEY_ON_LINK_PREFIX, (const uint8_t *)"p1", 2);
	zassert_equal(err, OT_ERROR_NONE, "Add p1 failed");

	/* Check KEY_CHILD_INFO indices 0 and 1 */
	for (int i = 0; i < 2; i++) {
		read_len = sizeof(read_buf);
		err = otPlatSettingsGet(NULL, TEST_KEY_CHILD_INFO, i, read_buf, &read_len);
		zassert_equal(err, OT_ERROR_NONE, "Get child %d failed", i);
		zassert_equal(read_len, 2, "Length mismatch");
		if (memcmp(read_buf, "c0", 2) == 0) {
			found_c0 = true;
		} else if (memcmp(read_buf, "c1", 2) == 0) {
			found_c1 = true;
		}
	}
	zassert_true(found_c0 && found_c1, "Both c0 and c1 must be present in KEY_CHILD_INFO");

	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_CHILD_INFO, 2, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NOT_FOUND, "Expected NOT_FOUND");

	/* Check KEY_ON_LINK_PREFIX indices 0 and 1 */
	for (int i = 0; i < 2; i++) {
		read_len = sizeof(read_buf);
		err = otPlatSettingsGet(NULL, TEST_KEY_ON_LINK_PREFIX, i, read_buf, &read_len);
		zassert_equal(err, OT_ERROR_NONE, "Get prefix %d failed", i);
		zassert_equal(read_len, 2, "Length mismatch");
		if (memcmp(read_buf, "p0", 2) == 0) {
			found_p0 = true;
		} else if (memcmp(read_buf, "p1", 2) == 0) {
			found_p1 = true;
		}
	}
	zassert_true(found_p0 && found_p1, "Both p0 and p1 must be present in KEY_ON_LINK_PREFIX");

	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_ON_LINK_PREFIX, 2, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NOT_FOUND, "Expected NOT_FOUND");

	/* Deleting from prefixes does not disturb children */
	err = otPlatSettingsDelete(NULL, TEST_KEY_ON_LINK_PREFIX, 0);
	zassert_equal(err, OT_ERROR_NONE, "Delete p0 failed");

	/* Children still has 2 items */
	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_CHILD_INFO, 0, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NONE, "Child index 0 should still exist");
	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_CHILD_INFO, 1, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NONE, "Child index 1 should still exist");

	/* Prefixes now has exactly 1 item left */
	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_ON_LINK_PREFIX, 0, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NONE, "One prefix should remain at index 0");
	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_ON_LINK_PREFIX, 1, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NOT_FOUND, "Prefix index 1 should not exist");
}

ZTEST(ot_platform_settings, test_reboot_persistence_and_index_reconstruction)
{
	uint8_t read_buf[32];
	uint16_t read_len;
	otError err;

	/* Add items */
	err = otPlatSettingsAdd(NULL, TEST_KEY_CHILD_INFO, (const uint8_t *)"boot_c0", 7);
	zassert_equal(err, OT_ERROR_NONE, "Add boot_c0 failed");
	err = otPlatSettingsAdd(NULL, TEST_KEY_CHILD_INFO, (const uint8_t *)"boot_c1", 7);
	zassert_equal(err, OT_ERROR_NONE, "Add boot_c1 failed");
	err = otPlatSettingsSet(NULL, TEST_KEY_ACTIVE_DATASET, (const uint8_t *)"boot_set0", 9);
	zassert_equal(err, OT_ERROR_NONE, "Set boot_set0 failed");

	/* Simulate reboot: Deinit (clears RAM index) then re-Init (reconstructs RAM index) */
	otPlatSettingsDeinit(NULL);
	otPlatSettingsInit(NULL, NULL, 0);

	bool found_c0 = false;
	bool found_c1 = false;

	/* Verify items are properly found via reconstructed RAM index */
	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_CHILD_INFO, 0, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NONE, "Failed to get child 0 after reboot");
	zassert_equal(read_len, 7, "Length mismatch");
	if (memcmp(read_buf, "boot_c0", 7) == 0) {
		found_c0 = true;
	} else if (memcmp(read_buf, "boot_c1", 7) == 0) {
		found_c1 = true;
	}

	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_CHILD_INFO, 1, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NONE, "Failed to get child 1 after reboot");
	zassert_equal(read_len, 7, "Length mismatch");
	if (memcmp(read_buf, "boot_c0", 7) == 0) {
		found_c0 = true;
	} else if (memcmp(read_buf, "boot_c1", 7) == 0) {
		found_c1 = true;
	}

	zassert_true(found_c0 && found_c1, "Both boot_c0 and boot_c1 must be present");

	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_CHILD_INFO, 2, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NOT_FOUND, "Index 2 should be NOT_FOUND");

	/* Single key also intact */
	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_ACTIVE_DATASET, 0, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NONE, "Failed to get single setting after reboot");
	zassert_equal(read_len, 9, "Length mismatch");
	zassert_mem_equal(read_buf, "boot_set0", 9, "Data mismatch");
}

ZTEST(ot_platform_settings, test_set_replaces_multi_instance_entries)
{
	uint8_t read_buf[32];
	uint16_t read_len;
	otError err;

	/* Add multiple items */
	err = otPlatSettingsAdd(NULL, TEST_KEY_CHILD_INFO, (const uint8_t *)"child_a", 7);
	zassert_equal(err, OT_ERROR_NONE, "Add child_a failed");
	err = otPlatSettingsAdd(NULL, TEST_KEY_CHILD_INFO, (const uint8_t *)"child_b", 7);
	zassert_equal(err, OT_ERROR_NONE, "Add child_b failed");

	/* Set on the same key should clear all prior multi-instance items and store single */
	err = otPlatSettingsSet(NULL, TEST_KEY_CHILD_INFO, (const uint8_t *)"single_child", 12);
	zassert_equal(err, OT_ERROR_NONE, "Set failed");

	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_CHILD_INFO, 0, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NONE, "Get single child failed");
	zassert_equal(read_len, 12, "Length mismatch");
	zassert_mem_equal(read_buf, "single_child", 12, "Data mismatch");

	read_len = sizeof(read_buf);
	err = otPlatSettingsGet(NULL, TEST_KEY_CHILD_INFO, 1, read_buf, &read_len);
	zassert_equal(err, OT_ERROR_NOT_FOUND, "Index 1 should not exist");
}

#if defined(CONFIG_OPENTHREAD_PLATFORM_SETTINGS_RAM_INDEX)
ZTEST(ot_platform_settings, test_ram_index_capacity_limit)
{
	char item_buf[16];
	otError err;
	const int cap = CONFIG_OPENTHREAD_PLATFORM_SETTINGS_RAM_INDEX_SIZE;

	for (int i = 0; i < cap; i++) {
		snprintk(item_buf, sizeof(item_buf), "fill_%02d", i);
		err = otPlatSettingsAdd(NULL, TEST_KEY_CHILD_INFO,
					(const uint8_t *)item_buf,
					strlen(item_buf));
		zassert_equal(err, OT_ERROR_NONE, "Failed to add slot %d", i);
	}

	/* Next addition must fail with OT_ERROR_NO_BUFS */
	err = otPlatSettingsAdd(NULL, TEST_KEY_CHILD_INFO,
				(const uint8_t *)"overflow", 8);
	zassert_equal(err, OT_ERROR_NO_BUFS,
		      "Adding beyond RAM index capacity must return OT_ERROR_NO_BUFS");

	/* Delete one item to free a slot */
	err = otPlatSettingsDelete(NULL, TEST_KEY_CHILD_INFO, 0);
	zassert_equal(err, OT_ERROR_NONE, "Delete failed");

	/* Now adding one item must succeed */
	err = otPlatSettingsAdd(NULL, TEST_KEY_CHILD_INFO,
				(const uint8_t *)"reuse_slot", 10);
	zassert_equal(err, OT_ERROR_NONE, "Adding into freed slot should succeed");

	/* And table is full again */
	err = otPlatSettingsAdd(NULL, TEST_KEY_CHILD_INFO,
				(const uint8_t *)"overflow2", 9);
	zassert_equal(err, OT_ERROR_NO_BUFS, "Table should be full again");
}
#endif

ZTEST_SUITE(ot_platform_settings, NULL, test_setup, test_before, test_after, NULL);

