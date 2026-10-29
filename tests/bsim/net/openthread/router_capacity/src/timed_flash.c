/*
 * RAM-backed flash device with busy-wait access delays.
 * SPDX-License-Identifier: Apache-2.0
 */
#define DT_DRV_COMPAT app_timed_flash

#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/irq.h>

#include "settings_probe.h"

#define FLASH_NODE  DT_INST_CHILD(0, flash_0)
#define FLASH_SIZE  DT_REG_SIZE(FLASH_NODE)
#define PAGE_SIZE   DT_PROP(FLASH_NODE, erase_block_size)
#define WRITE_BLOCK DT_PROP(FLASH_NODE, write_block_size)

#define SCALE(x) ((uint64_t)(x) * CONFIG_APP_TIMED_FLASH_SCALE_PCT / 100)
#define BATCH_US 500U

static uint8_t mem[FLASH_SIZE];
static struct k_mutex lock;
static uint32_t pending_us;

void timed_flash_flush(void)
{
	uint32_t us = pending_us;

	if (us == 0) {
		return;
	}
	pending_us = 0;
#if defined(CONFIG_APP_TIMED_FLASH_LOCK_IRQ)
	unsigned int key = irq_lock();

	k_busy_wait(us);
	irq_unlock(key);
#else
	k_busy_wait(us);
#endif
}

static void stall_ns(uint64_t ns)
{
	uint32_t us = (uint32_t)DIV_ROUND_UP(SCALE(ns), 1000);

	if (us == 0) {
		return;
	}
	pending_us += us;
	if (pending_us >= BATCH_US) {
		timed_flash_flush();
	}
}

static bool in_range(off_t off, size_t len)
{
	return off >= 0 && len <= FLASH_SIZE && off <= (off_t)(FLASH_SIZE - len);
}

static int tf_read(const struct device *dev, off_t off, void *data, size_t len)
{
	if (!in_range(off, len)) {
		return -EINVAL;
	}
	stall_ns(DT_INST_PROP(0, read_setup_ns) +
		 (uint64_t)len * DT_INST_PROP(0, read_ns_per_byte));
	memcpy(data, &mem[off], len);
	return 0;
}

static int tf_write(const struct device *dev, off_t off, const void *data, size_t len)
{
	const uint8_t *src = data;

	if (!in_range(off, len) || (off % WRITE_BLOCK) || (len % WRITE_BLOCK)) {
		return -EINVAL;
	}
	k_mutex_lock(&lock, K_FOREVER);
	for (size_t i = 0; i < len; i += WRITE_BLOCK) {
		stall_ns(DT_INST_PROP(0, write_ns_per_word));
		for (size_t j = 0; j < WRITE_BLOCK; j++) {
			mem[off + i + j] &= src[i + j]; /* NOR: can only clear bits */
		}
	}
	k_mutex_unlock(&lock);
	return 0;
}

static int tf_erase(const struct device *dev, off_t off, size_t len)
{
	if (!in_range(off, len) || (off % PAGE_SIZE) || (len % PAGE_SIZE)) {
		return -EINVAL;
	}
	k_mutex_lock(&lock, K_FOREVER);
	for (size_t p = 0; p < len; p += PAGE_SIZE) {
		stall_ns((uint64_t)DT_INST_PROP(0, erase_us_per_page) * 1000);
		memset(&mem[off + p], 0xff, PAGE_SIZE);
	}
	k_mutex_unlock(&lock);
	return 0;
}

static const struct flash_parameters tf_params = {
	.write_block_size = WRITE_BLOCK,
	.erase_value = 0xff,
	.caps = { .no_explicit_erase = false },
};

static const struct flash_parameters *tf_get_parameters(const struct device *dev)
{
	return &tf_params;
}

static int tf_get_size(const struct device *dev, uint64_t *size)
{
	*size = FLASH_SIZE;
	return 0;
}

#if defined(CONFIG_FLASH_PAGE_LAYOUT)
static const struct flash_pages_layout tf_layout = {
	.pages_count = FLASH_SIZE / PAGE_SIZE,
	.pages_size = PAGE_SIZE,
};

static void tf_page_layout(const struct device *dev,
			   const struct flash_pages_layout **layout, size_t *layout_size)
{
	*layout = &tf_layout;
	*layout_size = 1;
}
#endif

static DEVICE_API(flash, tf_api) = {
	.read = tf_read,
	.write = tf_write,
	.erase = tf_erase,
	.get_parameters = tf_get_parameters,
	.get_size = tf_get_size,
#if defined(CONFIG_FLASH_PAGE_LAYOUT)
	.page_layout = tf_page_layout,
#endif
};

static int tf_init(const struct device *dev)
{
	k_mutex_init(&lock);
	memset(mem, 0xff, sizeof(mem));
	return 0;
}

DEVICE_DT_INST_DEFINE(0, tf_init, NULL, NULL, NULL, POST_KERNEL,
		      CONFIG_FLASH_INIT_PRIORITY, &tf_api);
