/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright 2026 Texas Instruments Incorporated - https://www.ti.com/ */

#ifndef __THAMES_DEVICE_H__
#define __THAMES_DEVICE_H__

#include <linux/atomic.h>
#include <linux/bitmap.h>
#include <linux/clk.h>
#include <linux/container_of.h>
#include <linux/idr.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>

#include <drm/drm_device.h>

#include "thames_core.h"

/* No holes: two cores' caps compare with memcmp(). */
struct thames_caps {
	u32 dru_channel_count;
	u32 dru_queue_depth;
	u32 asid_bits;
	u32 hardware_id;
	u32 dru_channel_stride;
	u32 timestamp_hz;
	u32 transfer_table_pool_size;
	u32 pad;
	u64 dru_capabilities;
	u64 window_sizes[THAMES_NUM_WINDOWS];
};

#define THAMES_MAX_CORES	2

struct thames_device {
	struct drm_device ddev;

	/*
	 * Serialises the cores' sched.ready against drm_sched_job_arm(), which
	 * picks a core by sched.ready, and keeps each arm with its push.
	 */
	struct mutex sched_lock;

	struct thames_core cores[THAMES_MAX_CORES];
	struct drm_gpu_scheduler *sched_list[THAMES_MAX_CORES];
	unsigned int num_cores;

	/*
	 * Serialises thames_core_attach(), the only writer of caps and
	 * has_caps.
	 */
	struct mutex attach_lock;
	/*
	 * Set by the first core to attach; a later core must report the same.
	 */
	struct thames_caps caps;
	bool has_caps;

	struct ida ctx_ida;

	struct workqueue_struct *reset_wq;

	/*
	 * The firmware keeps the last Context serial and mapping generation it
	 * saw across a reload of this driver, so both count from the boot clock
	 * and no number repeats one an earlier load handed out.
	 */
	atomic64_t last_context_serial;
	atomic64_t mapping_generation;

	struct ida asid_ida;
	u32 asid_next;
	struct mutex asid_lock;

	/*
	 * One map for every core: a transfer table sits at the same offset in
	 * each core's pool.
	 */
	unsigned long *transfer_table_pool_map;
	/* Protects the map and transfer_tables. */
	struct mutex transfer_table_pool_lock;
	struct list_head transfer_tables;

	struct list_head contexts;
	struct mutex contexts_lock;

	/*
	 * Protects every buffer's and every Context's list of bindings.  One
	 * lock for the device, as a buffer shared through a dma-buf is bound in
	 * several files' Contexts.
	 */
	struct mutex bindings_lock;

	/* Whoever takes a file off the list closes its Jobs. */
	struct mutex files_lock;
	struct list_head files;
};

#define to_thames_device(drm_dev) \
	((struct thames_device *)(container_of((drm_dev), struct thames_device, ddev)))

/*
 * Each core's page tables map that core's window at the first core's physical
 * address, so a Kernel names one address on either core.
 */
static inline u64 thames_window_va(const struct thames_device *tdev, enum thames_window i)
{
	return thames_core_window(&tdev->cores[0], i)->start;
}

#endif /* __THAMES_DEVICE_H__ */
