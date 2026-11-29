/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright 2026 Texas Instruments Incorporated - https://www.ti.com/ */

#ifndef __THAMES_DRV_H__
#define __THAMES_DRV_H__

#include <linux/io-pgtable.h>
#include <linux/kref.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/xarray.h>

#include <drm/drm_mm.h>
#include <drm/gpu_scheduler.h>

#include "thames_device.h"

struct drm_gem_dma_object;
struct drm_thames_obj_array;

struct thames_file_priv {
	struct thames_device *tdev;

	/*
	 * Held by the open file and by each submitted Job until the Job is
	 * cleaned up.  A binding holds none, as a buffer can outlive its file
	 * through an mmap or an export; destroying the Context removes its
	 * bindings instead.
	 */
	struct kref refcount;

	struct list_head file_node;

	struct drm_sched_entity sched_entity;

	struct xarray jobs;

	struct io_pgtable_ops *pgtbl_ops[THAMES_MAX_CORES];
	u64 page_table_base[THAMES_MAX_CORES];
	u32 asid;

	struct list_head context_node;

	struct drm_mm mm;
	struct mutex mm_lock;
	struct drm_mm_node first_page;
	struct drm_mm_node user_region;
	struct drm_mm_node window_nodes[THAMES_NUM_WINDOWS];

	struct list_head bindings;

	/*
	 * A core's TLB may still translate a removed binding while a Job of
	 * this Context runs, so such a binding moves to @retired and keeps
	 * its buffer until @job_count drops to zero.
	 *
	 * @job_count covers each submitted Job until it is cleaned up, not
	 * until its done fence signals: a core that timed out may still be
	 * running the Kernel when the fence signals.
	 */
	spinlock_t retire_lock;		/* Protects job_count and retired. */
	unsigned int job_count;
	struct list_head retired;

	u32 context_id;

	u64 context_serial;

	struct drm_gem_dma_object *user_stack;
	struct drm_gem_dma_object *save_area;

	/* Protects fault_history and the setting of banned. */
	spinlock_t fault_lock;
	/* Bit 0 is the newest completed Job, set when it faulted. */
	u16 fault_history;
	bool banned;
};

void thames_file_priv_put(struct thames_file_priv *priv);

void *thames_get_uobj_array(const struct drm_thames_obj_array *in, u32 min_stride, u32 obj_size);

#endif
