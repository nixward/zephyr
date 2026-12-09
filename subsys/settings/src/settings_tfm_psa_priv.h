/*
 * Copyright (c) 2019-2025 The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_SUBSYS_SETTINGS_SRC_SETTINGS_TFM_PSA_PRIV_H_
#define ZEPHYR_SUBSYS_SETTINGS_SRC_SETTINGS_TFM_PSA_PRIV_H_

#include <zephyr/settings/settings.h>

struct setting_entry {
	char name[SETTINGS_MAX_NAME_LEN];
	char value[SETTINGS_MAX_VAL_LEN];
	size_t val_len;
};

#endif /* ZEPHYR_SUBSYS_SETTINGS_SRC_SETTINGS_TFM_PSA_PRIV_H_ */
