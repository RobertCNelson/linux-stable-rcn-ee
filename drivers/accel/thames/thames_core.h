/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright 2026 Texas Instruments Incorporated - https://www.ti.com/ */

#ifndef __THAMES_CORE_H__
#define __THAMES_CORE_H__

#include <linux/ioport.h>
#include <linux/list.h>
#include <linux/mailbox_client.h>
#include <linux/mutex_types.h>
#include <linux/remoteproc.h>

#include <drm/gpu_scheduler.h>

#include "thames_abi.h"

enum thames_window {
	THAMES_WINDOW_L2SRAM,
	THAMES_WINDOW_L2AUX,
	THAMES_WINDOW_DRU,
	THAMES_NUM_WINDOWS,
};

#define THAMES_MAX_DRU_CHANNELS	16

#define THAMES_DOORBELL		1u

struct thames_core {
	struct device_node *of_node;
	struct rproc *rproc;
	struct device *dev;
	struct thames_device *tdev;
	unsigned int index;
	char name[64];

	struct thames_ipc *ipc;
	phys_addr_t ipc_address;
	size_t ipc_size;
	u32 dru_kernel_channel_first;

	struct mbox_client mbox_client;
	struct mbox_chan *mbox_chan;

	u32 ring_tail;
	struct list_head submitted;
	struct list_head held;

	/* Protects submitted and held. */
	struct mutex job_lock;

	spinlock_t fence_lock;

	/* Cleared only when the core attaches. */
	atomic_t dead;

	/*
	 * @rproc_caller is the task inside the driver's own rproc_boot() or
	 * rproc_shutdown(), whose subdevice callbacks then do nothing.
	 */
	struct rproc_subdev subdev;
	struct task_struct *rproc_caller;

	/*
	 * @completion_stuck: two timeouts found the Job of seqno
	 * @unfinished_seqno taken off @submitted by thames_job_complete() but
	 * with its finished fence not signalled.
	 */
	u64 unfinished_seqno;
	bool completion_stuck;

	struct drm_gpu_scheduler sched;
	u64 fence_context;
	u64 emit_seqno;

	bool suspended;
	unsigned long timeout_left;

	struct resource l2sram;
	struct resource l2aux;
	struct resource dru;
};

static inline const struct resource *thames_core_window(const struct thames_core *core,
							enum thames_window window)
{
	switch (window) {
	case THAMES_WINDOW_L2SRAM:
		return &core->l2sram;
	case THAMES_WINDOW_L2AUX:
		return &core->l2aux;
	case THAMES_WINDOW_DRU:
		return &core->dru;
	default:
		return NULL;
	}
}

/*
 * A core is named by its device as well as its index: the index counts only the
 * cores set up, so a core left out shifts the indexes of the ones after it.
 */
#define THAMES_CORE_FMT "%s"
#define THAMES_CORE_ARG(core) ((core)->name)

static inline bool thames_core_is_dead(struct thames_core *core)
{
	return atomic_read(&core->dead);
}

bool thames_core_test_and_set_offline(struct thames_core *core);
void thames_core_set_online(struct thames_core *core);
int thames_core_init(struct thames_core *core);
void thames_core_add_subdev(struct thames_core *core);
void thames_core_fini(struct thames_core *core);
int thames_core_reset(struct thames_core *core);
bool thames_core_idles(struct thames_core *core);
int thames_core_suspend(struct thames_core *core);
int thames_core_resume(struct thames_core *core);

#endif
