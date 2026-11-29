// SPDX-License-Identifier: GPL-2.0-only
/* Copyright 2019 Linaro, Ltd, Rob Herring <robh@kernel.org> */
/* Copyright 2019 Collabora ltd. */
/* Copyright 2024-2025 Tomeu Vizoso <tomeu@tomeuvizoso.net> */
/* Copyright 2026 Texas Instruments Incorporated - https://www.ti.com/ */

#include <clocksource/arm_arch_timer.h>
#include <linux/dev_printk.h>
#include <linux/dma-fence-chain.h>
#include <linux/iopoll.h>
#include <linux/mailbox_client.h>
#include <linux/math64.h>
#include <linux/platform_device.h>
#include <linux/time64.h>
#include <linux/xarray.h>

#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_print.h>
#include <drm/drm_syncobj.h>
#include <drm/thames_accel.h>

#include "thames_core.h"
#include "thames_device.h"
#include "thames_drv.h"
#include "thames_gem.h"
#include "thames_job.h"

#define CREATE_TRACE_POINTS
#include "thames_trace.h"

static struct thames_sched_job *to_thames_sched_job(struct drm_sched_job *sched_job)
{
	return container_of(sched_job, struct thames_sched_job, base);
}

static void thames_sched_job_put(struct thames_sched_job *job);
static void thames_job_put(struct thames_job *job);

#define THAMES_MAX_JOBS_PER_SUBMIT 256
#define THAMES_MAX_SUBMIT_BOS 4096
#define THAMES_MAX_SUBMIT_SYNCS 64

/*
 * The host's timeout is longer than the device's: a Job still on the Ring when
 * it fires is on a stalled core.
 */
#define THAMES_DEVICE_TIMEOUT_MS 500
#define THAMES_HOST_TIMEOUT_MS 2000
static_assert(THAMES_HOST_TIMEOUT_MS > THAMES_DEVICE_TIMEOUT_MS);

struct thames_submit_bos {
	struct kref refcount;
	u32 read_count;
	u32 count;
	struct drm_gem_object *bos[] __counted_by(count);
};

static void thames_submit_bos_free(struct kref *ref)
{
	struct thames_submit_bos *bos = container_of(ref, struct thames_submit_bos, refcount);
	u32 i;

	for (i = 0; i < bos->count; i++) {
		if (bos->bos[i])
			drm_gem_object_put(bos->bos[i]);
	}

	kvfree(bos);
}

static void thames_submit_bos_put(struct thames_submit_bos *bos)
{
	if (bos)
		kref_put(&bos->refcount, thames_submit_bos_free);
}

#define THAMES_BAN_FAULTS 3
#define THAMES_BAN_SPAN 10
static_assert(THAMES_BAN_SPAN <= 16);

static_assert(THAMES_FAULT_KIND_KERNEL == DRM_THAMES_FAULT_KERNEL);
static_assert(THAMES_FAULT_KIND_FIRMWARE == DRM_THAMES_FAULT_FIRMWARE);
static_assert(THAMES_FAULT_KIND_TIMEOUT == DRM_THAMES_FAULT_TIMEOUT);
static_assert(THAMES_FAULT_REG_IERR == DRM_THAMES_REG_IERR);
static_assert(THAMES_FAULT_REG_IEAR == DRM_THAMES_REG_IEAR);
static_assert(THAMES_FAULT_REG_IESR == DRM_THAMES_REG_IESR);
static_assert(THAMES_FAULT_REG_NRP == DRM_THAMES_REG_NRP);
static_assert(THAMES_FAULT_REG_NTSR == DRM_THAMES_REG_NTSR);
static_assert(THAMES_FAULT_REG_SE0_FAR == DRM_THAMES_REG_SE0_FAR);
static_assert(THAMES_FAULT_REG_SE0_FSR == DRM_THAMES_REG_SE0_FSR);
static_assert(THAMES_FAULT_REG_SE1_FAR == DRM_THAMES_REG_SE1_FAR);
static_assert(THAMES_FAULT_REG_SE1_FSR == DRM_THAMES_REG_SE1_FSR);
static_assert(THAMES_FAULT_REGISTERS == DRM_THAMES_FAULT_REGISTERS);

static const char *thames_fence_get_driver_name(struct dma_fence *fence)
{
	return "thames";
}

static const char *thames_fence_get_timeline_name(struct dma_fence *fence)
{
	return "thames";
}

static const struct dma_fence_ops thames_fence_ops = {
	.get_driver_name = thames_fence_get_driver_name,
	.get_timeline_name = thames_fence_get_timeline_name,
};

static void thames_job_fail_done_fence(struct thames_sched_job *job, int error)
{
	if (!dma_fence_was_initialized(job->done_fence) || dma_fence_is_signaled(job->done_fence))
		return;

	dma_fence_set_error(job->done_fence, error);
	dma_fence_signal(job->done_fence);
}

static int thames_job_hw_submit(struct thames_core *core, struct thames_sched_job *sched_job)
{
	struct thames_ring *ring = &core->ipc->ring;
	struct thames_ring_host *host;
	u32 tail = core->ring_tail;
	u32 index = tail % THAMES_RING_DEPTH;
	int ret;

	if (tail - READ_ONCE(ring->head) >= THAMES_RING_DEPTH) {
		dev_err(core->dev, "Ring full on " THAMES_CORE_FMT "\n", THAMES_CORE_ARG(core));
		return -ENOSPC;
	}

	sched_job->stamps[0] = arch_timer_read_counter();
	sched_job->ring_index = index;

	host = &ring->entries[index].host;
	host->context_id = sched_job->file_priv->context_id;
	host->transfer_count = sched_job->job->transfers.count;
	host->transfer_group_count = sched_job->job->transfers.group_count;
	host->transfer_table_offset = sched_job->job->transfers.offset;
	host->seqno = sched_job->seqno;
	host->program_dsp_va = sched_job->job->program_dsp_va;
	host->params_dsp_va = sched_job->job->params_dsp_va;
	host->context_serial = sched_job->file_priv->context_serial;
	host->timeout_ms = THAMES_DEVICE_TIMEOUT_MS;

	scoped_guard(mutex, &core->job_lock) {
		/* Put when the Job completes or leaves core->held. */
		kref_get(&sched_job->refcount);
		list_add_tail(&sched_job->node, &core->submitted);

		/* Order the host half before the tail. */
		wmb();
		WRITE_ONCE(ring->tail, tail + 1);
		core->ring_tail = tail + 1;
		/* Order the tail before the doorbell. */
		wmb();
	}

	/*
	 * The Job is on the Ring whatever the send returns; it completes
	 * through the Fence or the timeout.
	 */
	ret = mbox_send_message(core->mbox_chan, (void *)(uintptr_t)THAMES_DOORBELL);
	if (ret < 0)
		dev_warn_ratelimited(core->dev, "Doorbell not sent: %d\n", ret);

	return 0;
}

/*
 * Copied once: the record is the Job's only if its seqno matches, since a later
 * Job's slot keeps an earlier record.
 */
static bool thames_job_read_fault(struct thames_core *core, struct thames_sched_job *job,
				  struct thames_fault_record *record)
{
	memcpy(record, &core->ipc->fault_records[job->ring_index], sizeof(*record));

	if (record->seqno != job->seqno)
		return false;

	if (record->kind < DRM_THAMES_FAULT_KERNEL || record->kind > DRM_THAMES_FAULT_TIMEOUT) {
		dev_warn_ratelimited(core->dev,
				     "Job seqno %llu: fault record of unknown kind %u refused\n",
				     job->seqno, record->kind);
		return false;
	}

	return true;
}

/*
 * The firmware faulted with its Ring empty: it writes the record at its head's
 * slot under that slot's stale seqno and takes no doorbell after.
 */
static bool thames_job_read_empty_ring_fault(struct thames_core *core, struct thames_sched_job *job,
					     struct thames_fault_record *record)
{
	u32 head = READ_ONCE(core->ipc->ring.head);

	if (head % THAMES_RING_DEPTH != job->ring_index)
		return false;

	/* Read the fault record after the head that says it is there. */
	rmb();
	memcpy(record, &core->ipc->fault_records[job->ring_index], sizeof(*record));

	return record->kind == DRM_THAMES_FAULT_FIRMWARE;
}

static void thames_job_set_fault(struct thames_sched_job *sched_job,
				 const struct thames_fault_record *record)
{
	struct thames_job *job = sched_job->job;

	guard(mutex)(&job->lock);

	job->fault_kind = record->kind;
	memcpy(job->fault_registers, record->registers, sizeof(job->fault_registers));
	job->fault_valid = true;
}

static void thames_context_count_job(struct thames_core *core, struct thames_sched_job *job,
				     bool faulted)
{
	struct thames_file_priv *priv = job->file_priv;
	bool ban = false;
	u16 history;

	scoped_guard(spinlock, &priv->fault_lock) {
		history = (priv->fault_history << 1) | faulted;
		history &= GENMASK(THAMES_BAN_SPAN - 1, 0);
		priv->fault_history = history;

		if (!priv->banned && hweight16(history) >= THAMES_BAN_FAULTS) {
			WRITE_ONCE(priv->banned, true);
			ban = true;
		}
	}

	if (ban)
		dev_warn(core->dev,
			 "Context %u banned: %u of its last %u Jobs faulted (Job seqno %llu)\n",
			 priv->context_id, hweight16(history), THAMES_BAN_SPAN, job->seqno);
}

static bool thames_context_banned(struct thames_file_priv *priv)
{
	return READ_ONCE(priv->banned);
}

void thames_job_complete(struct thames_core *core)
{
	struct thames_sched_job *job, *tmp;
	struct thames_fault_record record;
	LIST_HEAD(done);
	u32 hz = core->tdev->caps.timestamp_hz;
	u64 completed, signalled;
	bool faulted, firmware_fault = false;

	completed = READ_ONCE(core->ipc->fence.seqno);
	/* Read the entries after the Fence that covers them. */
	rmb();

	scoped_guard(mutex, &core->job_lock) {
		list_for_each_entry_safe(job, tmp, &core->submitted, node) {
			if (job->seqno > completed)
				break;
			list_move_tail(&job->node, &done);
		}
	}

	list_for_each_entry_safe(job, tmp, &done, node) {
		struct thames_ring_fw *fw = &core->ipc->ring.entries[job->ring_index].fw;

		job->stamps[1] = fw->doorbell_seen_stamp;
		job->stamps[2] = fw->run_start_stamp;
		job->stamps[3] = fw->run_end_stamp;
		job->stamps[4] = fw->kernel_entry_stamp;
		job->stamps[5] = fw->kernel_exit_stamp;

		faulted = false;
		if (fw->fence_value == THAMES_FENCE_ERROR) {
			if (thames_job_read_fault(core, job, &record)) {
				thames_job_set_fault(job, &record);
				faulted = record.kind == DRM_THAMES_FAULT_KERNEL ||
					  record.kind == DRM_THAMES_FAULT_TIMEOUT;
			}
			if (faulted && record.kind == DRM_THAMES_FAULT_TIMEOUT)
				dev_warn_ratelimited(core->dev,
						     "Job seqno %llu of Context %u: its Kernel ran past the device's timeout (entry to exit %llu us)\n",
						     job->seqno, job->file_priv->context_id,
						     mul_u64_u32_div(job->stamps[5] -
								     job->stamps[4],
								     USEC_PER_SEC, hz));
			else if (faulted)
				dev_warn_ratelimited(core->dev,
						     "Job seqno %llu of Context %u: its Kernel faulted\n",
						     job->seqno, job->file_priv->context_id);
			else
				dev_warn_ratelimited(core->dev,
						     "Job seqno %llu: firmware could not honour the entry\n",
						     job->seqno);
			dma_fence_set_error(job->done_fence, -EIO);
		}

		thames_context_count_job(core, job, faulted);

		list_del_init(&job->node);
		signalled = arch_timer_read_counter();
		dma_fence_signal(job->done_fence);
		trace_thames_job_done(core, job, signalled);
		thames_sched_job_put(job);
	}

	/*
	 * The firmware's own fault moves neither the Fence nor the head: it
	 * rings the doorbell and parks in IDLE.
	 */
	scoped_guard(mutex, &core->job_lock) {
		job = list_first_entry_or_null(&core->submitted, struct thames_sched_job, node);
		if (job && !thames_core_is_dead(core) && thames_job_read_fault(core, job, &record))
			firmware_fault = record.kind == DRM_THAMES_FAULT_FIRMWARE;
	}

	if (firmware_fault)
		drm_sched_fault(&core->sched);
}

static int thames_acquire_object_fences(struct drm_gem_object **bos, int bo_count,
					struct drm_sched_job *job, bool is_write)
{
	int i, ret;

	for (i = 0; i < bo_count; i++) {
		ret = dma_resv_reserve_fences(bos[i]->resv, 1);
		if (ret)
			return ret;

		ret = drm_sched_job_add_implicit_dependencies(job, bos[i], is_write);
		if (ret)
			return ret;
	}

	return 0;
}

static void thames_attach_object_fences(struct drm_gem_object **bos, int bo_count,
					struct dma_fence *fence, enum dma_resv_usage usage)
{
	int i;

	for (i = 0; i < bo_count; i++)
		dma_resv_add_fence(bos[i]->resv, fence, usage);
}

/* Nothing here fails, so a submit call pushes every Job or none. */
static void thames_job_push(struct thames_sched_job *sched_job)
{
	struct thames_job *job = sched_job->job;

	/* Before the push, so the submission's own record cannot be lost. */
	scoped_guard(mutex, &job->lock)
		job->fault_valid = false;

	scoped_guard(mutex, &sched_job->tdev->sched_lock) {
		drm_sched_job_arm(&sched_job->base);

		sched_job->inference_done_fence = dma_fence_get(&sched_job->base.s_fence->finished);

		kref_get(&sched_job->refcount); /* put by scheduler job completion */

		drm_sched_entity_push_job(&sched_job->base);
	}
}

static void thames_sched_job_cleanup(struct kref *ref)
{
	struct thames_sched_job *sched_job = container_of(ref, struct thames_sched_job, refcount);

	if (dma_fence_was_initialized(sched_job->done_fence))
		dma_fence_put(sched_job->done_fence);
	else
		dma_fence_free(sched_job->done_fence);
	dma_fence_put(sched_job->inference_done_fence);

	thames_submit_bos_put(sched_job->bos);

	if (sched_job->file_priv) {
		thames_context_remove_job(sched_job->file_priv);
		thames_file_priv_put(sched_job->file_priv);
	}

	if (sched_job->job)
		thames_job_put(sched_job->job);

	kfree(sched_job);
}

static void thames_sched_job_put(struct thames_sched_job *job)
{
	kref_put(&job->refcount, thames_sched_job_cleanup);
}

static void thames_sched_job_free(struct drm_sched_job *sched_job)
{
	struct thames_sched_job *job = to_thames_sched_job(sched_job);

	drm_sched_job_cleanup(sched_job);

	thames_sched_job_put(job);
}

static struct dma_fence *thames_job_run(struct drm_sched_job *sched_job)
{
	struct thames_sched_job *job = to_thames_sched_job(sched_job);
	struct thames_core *core = container_of(sched_job->sched, struct thames_core, sched);
	int ret;

	if (unlikely(job->base.s_fence->finished.error))
		return NULL;

	if (thames_core_is_dead(core))
		return ERR_PTR(-ENODEV);

	if (thames_context_banned(job->file_priv))
		return ERR_PTR(-ECANCELED);

	/* The done fence keeps the seqno of the Job's first run. */
	job->seqno = ++core->emit_seqno;
	if (!dma_fence_was_initialized(job->done_fence))
		dma_fence_init(job->done_fence, &thames_fence_ops, &core->fence_lock,
			       core->fence_context, job->seqno, 0);

	ret = thames_job_hw_submit(core, job);
	if (ret) {
		thames_job_fail_done_fence(job, ret);
		return ERR_PTR(ret);
	}

	return dma_fence_get(job->done_fence);
}

void thames_job_release_held(struct thames_core *core)
{
	struct thames_sched_job *job, *tmp;
	LIST_HEAD(held);

	scoped_guard(mutex, &core->job_lock)
		list_splice_init(&core->held, &held);

	list_for_each_entry_safe(job, tmp, &held, node) {
		list_del_init(&job->node);
		thames_sched_job_put(job);
	}
}

/*
 * Held, not freed: the system firmware may refuse the stop and the core run on.
 */
void thames_job_fail_submitted(struct thames_core *core)
{
	struct thames_sched_job *job;
	LIST_HEAD(lost);

	scoped_guard(mutex, &core->job_lock)
		list_splice_init(&core->submitted, &lost);

	list_for_each_entry(job, &lost, node)
		thames_job_fail_done_fence(job, -ENODEV);

	scoped_guard(mutex, &core->job_lock)
		list_splice_tail_init(&lost, &core->held);
}

static void thames_job_recover(struct thames_core *core, struct drm_sched_job *sched_job,
			       struct thames_sched_job *bad,
			       const struct thames_fault_record *record)
{
	struct drm_gpu_scheduler *sched = &core->sched;
	struct thames_sched_job *job;
	struct drm_sched_job *s_job;
	unsigned int resubmitted = 0;
	LIST_HEAD(lost);
	int err;

	drm_sched_wqueue_stop(sched);

	/* Failed before drm_sched_stop(), so the stop finds it complete. */
	if (bad) {
		scoped_guard(mutex, &core->job_lock)
			list_del_init(&bad->node);

		dev_warn(core->dev, "Job seqno %llu of Context %u: the firmware faulted\n",
			 bad->seqno, bad->file_priv->context_id);
		thames_job_set_fault(bad, record);
		thames_context_count_job(core, bad, true);
		dma_fence_set_error(bad->done_fence, -EIO);
		dma_fence_signal(bad->done_fence);
		thames_sched_job_put(bad);
	} else {
		dev_warn(core->dev, THAMES_CORE_FMT
			 ": the firmware faulted with its Ring empty (IERR 0x%llx, NRP 0x%llx)\n",
			 THAMES_CORE_ARG(core), record->registers[THAMES_FAULT_REG_IERR],
			 record->registers[THAMES_FAULT_REG_NRP]);
	}

	drm_sched_stop(sched, sched_job);

	scoped_guard(mutex, &core->job_lock)
		list_splice_init(&core->submitted, &lost);

	/*
	 * The Jobs on lost stay allocated until the reset has stopped the core,
	 * which may still be running one of their Kernels.
	 */
	err = thames_core_reset(core);
	if (err) {
		thames_core_test_and_set_offline(core);
		dev_crit(core->dev, THAMES_CORE_FMT
			 " could not be reset (%d); it is offline until it is stopped and started again through remoteproc\n",
			 THAMES_CORE_ARG(core), err);

		list_for_each_entry(job, &lost, node)
			thames_job_fail_done_fence(job, -ENODEV);

		scoped_guard(mutex, &core->job_lock)
			list_splice_tail_init(&lost, &core->held);

		drm_sched_start(sched, -ENODEV);
		return;
	}

	scoped_guard(mutex, &core->job_lock)
		list_splice_tail_init(&lost, &core->held);

	thames_job_release_held(core);

	drm_sched_for_each_pending_job(s_job, sched, NULL) {
		struct dma_fence *fence = thames_job_run(s_job);

		if (IS_ERR_OR_NULL(fence)) {
			thames_job_fail_done_fence(to_thames_sched_job(s_job),
						   fence ? PTR_ERR(fence) : -ECANCELED);
			continue;
		}

		s_job->s_fence->parent = fence;
		resubmitted++;
	}

	dev_info(core->dev, THAMES_CORE_FMT " restarted, %u Jobs resubmitted\n",
		 THAMES_CORE_ARG(core), resubmitted);

	drm_sched_start(sched, 0);
}

/*
 * Only job_lock: the core's fence lock may be held by a completion thread that
 * died.
 */
static bool thames_job_in_completion(struct thames_core *core, struct thames_sched_job *job)
{
	struct thames_sched_job *pending;

	if (dma_fence_is_signaled(&job->base.s_fence->finished))
		return false;

	guard(mutex)(&core->job_lock);
	list_for_each_entry(pending, &core->submitted, node) {
		if (pending == job)
			return false;
	}

	return true;
}

static enum drm_gpu_sched_stat thames_job_timedout(struct drm_sched_job *sched_job)
{
	struct thames_sched_job *job = to_thames_sched_job(sched_job);
	struct thames_sched_job *pending, *oldest = NULL;
	struct thames_core *core = container_of(sched_job->sched, struct thames_core, sched);
	struct thames_fault_record record;
	LIST_HEAD(dead_jobs);
	bool found = false;

	if (core->completion_stuck)
		return DRM_GPU_SCHED_STAT_ENODEV;

	if (thames_job_in_completion(core, job)) {
		if (core->unfinished_seqno != job->seqno) {
			core->unfinished_seqno = job->seqno;
			return DRM_GPU_SCHED_STAT_NO_HANG;
		}

		core->completion_stuck = true;
		thames_core_test_and_set_offline(core);
		dev_crit(core->dev, "Job seqno %llu on " THAMES_CORE_FMT
			 ": its completion never finished; taking the core offline, a reboot is needed to use it again\n",
			 job->seqno, THAMES_CORE_ARG(core));
		return DRM_GPU_SCHED_STAT_ENODEV;
	}

	thames_job_complete(core);

	scoped_guard(mutex, &core->job_lock) {
		oldest = list_first_entry_or_null(&core->submitted, struct thames_sched_job, node);
		list_for_each_entry(pending, &core->submitted, node) {
			if (pending == job) {
				found = true;
				break;
			}
		}
	}

	if (!found)
		return DRM_GPU_SCHED_STAT_NO_HANG;

	if (!thames_core_is_dead(core) && thames_job_read_fault(core, oldest, &record) &&
	    record.kind == DRM_THAMES_FAULT_FIRMWARE) {
		thames_job_recover(core, sched_job, oldest, &record);
		return DRM_GPU_SCHED_STAT_RESET;
	}

	if (!thames_core_is_dead(core) && thames_job_read_empty_ring_fault(core, oldest, &record)) {
		thames_job_recover(core, sched_job, NULL, &record);
		return DRM_GPU_SCHED_STAT_RESET;
	}

	/*
	 * Without a firmware fault the core may still be running the Kernel: it
	 * is taken offline, never stopped.
	 */
	if (thames_core_test_and_set_offline(core))
		dev_crit(core->dev, "Job seqno %llu timed out on " THAMES_CORE_FMT
			 "; taking the core offline until it is stopped and started again through remoteproc\n",
			 job->seqno, THAMES_CORE_ARG(core));

	drm_sched_stop(&core->sched, sched_job);

	/*
	 * The core may still be running these Jobs' Kernels: core->held keeps
	 * the reference thames_job_hw_submit() took on each, and with it the
	 * Job's Context and buffers.
	 */
	scoped_guard(mutex, &core->job_lock)
		list_splice_init(&core->submitted, &dead_jobs);

	list_for_each_entry(pending, &dead_jobs, node) {
		dma_fence_set_error(pending->done_fence, -ENODEV);
		dma_fence_signal(pending->done_fence);
	}

	scoped_guard(mutex, &core->job_lock)
		list_splice_tail_init(&dead_jobs, &core->held);

	drm_sched_start(&core->sched, -ENODEV);

	return DRM_GPU_SCHED_STAT_RESET;
}

/*
 * A Job whose done fence was initialised and has not signalled is on a core's
 * Ring, and its Kernel may still run, so the Job moves to core->held instead of
 * being freed.
 */
static void thames_job_cancel(struct drm_sched_job *sched_job)
{
	struct thames_sched_job *job = to_thames_sched_job(sched_job);
	struct thames_core *core = container_of(sched_job->sched, struct thames_core, sched);

	if (!dma_fence_was_initialized(job->done_fence) || dma_fence_is_signaled(job->done_fence))
		return;

	scoped_guard(mutex, &core->job_lock)
		list_move_tail(&job->node, &core->held);

	thames_job_fail_done_fence(job, -ECANCELED);
}

static const struct drm_sched_backend_ops thames_sched_ops = {
	.run_job = thames_job_run,
	.timedout_job = thames_job_timedout,
	.free_job = thames_sched_job_free,
	.cancel_job = thames_job_cancel,
};

int thames_job_init(struct thames_core *core)
{
	/* One credit per Ring entry, so the tail never overruns the head. */
	struct drm_sched_init_args args = {
		.ops = &thames_sched_ops,
		.num_rqs = 1,
		.credit_limit = THAMES_RING_DEPTH,
		.timeout = msecs_to_jiffies(THAMES_HOST_TIMEOUT_MS),
		.timeout_wq = core->tdev->reset_wq,
		.name = dev_name(core->dev),
		.dev = core->dev,
	};
	u32 head, tail, before;
	u64 fence, before_seqno, last;
	int ret;

	spin_lock_init(&core->fence_lock);
	mutex_init(&core->job_lock);
	atomic_set(&core->dead, 0);
	core->unfinished_seqno = 0;
	core->completion_stuck = false;

	INIT_LIST_HEAD(&core->submitted);
	INIT_LIST_HEAD(&core->held);

	/*
	 * Both indices run free, so only a tail not at the head is wrong: the
	 * previous instance's entries are still pending.  The Fence may trail
	 * the head by one entry, the firmware moving the head first.
	 */
	head = READ_ONCE(core->ipc->ring.head);
	tail = READ_ONCE(core->ipc->ring.tail);
	before = (head - 1) % THAMES_RING_DEPTH;

	if (tail != head) {
		dev_err(core->dev, "Ring on " THAMES_CORE_FMT
			" has %u pending entries (tail %u, head %u); not attaching\n",
			THAMES_CORE_ARG(core), tail - head, tail, head);
		return -EBUSY;
	}

	/* Read the Fence and the entry after the head and the tail. */
	rmb();
	fence = READ_ONCE(core->ipc->fence.seqno);
	before_seqno = core->ipc->ring.entries[before].host.seqno;
	last = max(fence, before_seqno);

	core->ring_tail = head;
	core->emit_seqno = last;

	core->fence_context = dma_fence_context_alloc(1);

	ret = drm_sched_init(&core->sched, &args);
	if (ret) {
		dev_err(core->dev, "Failed to create scheduler: %d.", ret);
		return ret;
	}

	return 0;
}

/*
 * The core may still be running the Kernels of the Jobs on core->held, so those
 * Jobs, their Contexts and their buffers stay allocated, and the device with
 * them.
 */
void thames_job_fini(struct thames_core *core)
{
	struct thames_sched_job *job;
	u64 first = U64_MAX, last = 0;
	size_t kept;

	drm_sched_fini(&core->sched);

	guard(mutex)(&core->job_lock);

	kept = list_count_nodes(&core->held);
	if (!kept)
		return;

	list_for_each_entry(job, &core->held, node) {
		first = min(first, job->seqno);
		last = max(last, job->seqno);
	}

	drm_dev_get(&core->tdev->ddev);
	dev_warn(core->dev, THAMES_CORE_FMT
		 " may still run %zu Jobs (seqno %llu to %llu); keeping them and their buffers until reboot\n",
		 THAMES_CORE_ARG(core), kept, first, last);
}

/*
 * Above the device's timeout, so the firmware ends a runaway Kernel within the
 * wait.
 */
#define THAMES_SUSPEND_TIMEOUT_MS (THAMES_DEVICE_TIMEOUT_MS + 100)

int thames_job_suspend(struct thames_core *core)
{
	struct drm_gpu_scheduler *sched = &core->sched;
	unsigned int wait_ms;
	size_t pending;
	bool idle;
	int err;

	drm_sched_wqueue_stop(sched);
	core->timeout_left = drm_sched_suspend_timeout(sched);
	cancel_delayed_work_sync(&sched->work_tdr);
	drm_sched_wqueue_stop(sched);

	if (thames_core_is_dead(core))
		return 0;

	scoped_guard(mutex, &core->job_lock)
		pending = list_count_nodes(&core->submitted);
	wait_ms = max_t(unsigned int, pending, 1) * THAMES_SUSPEND_TIMEOUT_MS;

	err = read_poll_timeout(thames_core_idles, idle, idle, USEC_PER_MSEC,
				wait_ms * USEC_PER_MSEC, false, core);

	if (!err) {
		thames_job_complete(core);
		scoped_guard(mutex, &core->job_lock) {
			if (!list_empty(&core->submitted))
				err = -EBUSY;
		}
	}

	if (err) {
		dev_err(core->dev, THAMES_CORE_FMT
			" is not idle with its Jobs completed after %u ms; refusing the suspend\n",
			THAMES_CORE_ARG(core), wait_ms);
		thames_job_resume(core);
		return -EBUSY;
	}

	return 0;
}

void thames_job_resume(struct thames_core *core)
{
	drm_sched_resume_timeout(&core->sched, core->timeout_left);
	drm_sched_wqueue_start(&core->sched);
}

static bool thames_job_ring_drained(struct thames_core *core)
{
	thames_job_complete(core);

	guard(mutex)(&core->job_lock);
	return list_empty(&core->submitted);
}

void thames_job_drain(struct thames_core *core)
{
	struct drm_gpu_scheduler *sched = &core->sched;
	size_t pending;
	bool drained;

	drm_sched_wqueue_stop(sched);
	cancel_delayed_work_sync(&sched->work_tdr);
	drm_sched_wqueue_stop(sched);

	if (thames_core_is_dead(core))
		return;

	scoped_guard(mutex, &core->job_lock)
		pending = list_count_nodes(&core->submitted);

	if (!pending)
		return;

	read_poll_timeout(thames_job_ring_drained, drained, drained, USEC_PER_MSEC,
			  pending * THAMES_SUSPEND_TIMEOUT_MS * USEC_PER_MSEC, false, core);

	cancel_delayed_work_sync(&sched->work_tdr);
	drm_sched_wqueue_stop(sched);
}

int thames_job_open(struct thames_file_priv *thames_priv)
{
	struct thames_device *tdev = thames_priv->tdev;
	int ret;

	ret = drm_sched_entity_init(&thames_priv->sched_entity, 0, tdev->sched_list,
				    tdev->num_cores, NULL);
	if (WARN_ON(ret))
		return ret;

	xa_init_flags(&thames_priv->jobs, XA_FLAGS_ALLOC1);

	return 0;
}

void thames_job_close(struct thames_file_priv *thames_priv)
{
	struct thames_job *job;
	unsigned long handle;

	drm_sched_entity_destroy(&thames_priv->sched_entity);

	xa_for_each(&thames_priv->jobs, handle, job)
		thames_job_put(job);
	xa_destroy(&thames_priv->jobs);
}

static void thames_job_free(struct kref *ref)
{
	struct thames_job *job = container_of(ref, struct thames_job, refcount);

	if (job->program)
		drm_gem_object_put(job->program);
	if (job->params)
		drm_gem_object_put(job->params);

	thames_transfers_free(job->tdev, &job->transfers);
	mutex_destroy(&job->lock);
	kfree(job);
}

static void thames_job_put(struct thames_job *job)
{
	kref_put(&job->refcount, thames_job_free);
}

int thames_ioctl_job_create(struct drm_device *dev, void *data, struct drm_file *file)
{
	struct drm_thames_job_create *args = data;
	struct thames_file_priv *file_priv = file->driver_priv;
	struct thames_device *tdev = to_thames_device(dev);
	struct thames_job *job;
	u32 handle;
	int ret;

	if (args->flags || args->pad)
		return -EINVAL;

	if (args->type != DRM_THAMES_JOB_DISPATCH)
		return -EINVAL;

	if (!args->program || !args->params)
		return -EINVAL;

	job = kzalloc_obj(*job, GFP_KERNEL);
	if (!job)
		return -ENOMEM;

	kref_init(&job->refcount);
	mutex_init(&job->lock);
	job->tdev = tdev;

	job->program = drm_gem_object_lookup(file, args->program);
	if (!job->program) {
		ret = -ENOENT;
		goto err_put;
	}

	if (!(to_thames_bo(job->program)->flags & DRM_THAMES_BO_EXECUTABLE)) {
		ret = -EINVAL;
		goto err_put;
	}

	job->program_dsp_va = thames_bo_dsp_va(to_thames_bo(job->program), file_priv);
	if (!job->program_dsp_va) {
		ret = -EINVAL;
		goto err_put;
	}

	job->params = drm_gem_object_lookup(file, args->params);
	if (!job->params) {
		ret = -ENOENT;
		goto err_put;
	}

	job->params_dsp_va = thames_bo_dsp_va(to_thames_bo(job->params), file_priv);
	if (!job->params_dsp_va) {
		ret = -EINVAL;
		goto err_put;
	}

	ret = thames_transfers_build(file, &args->transfers, &job->transfers);
	if (ret)
		goto err_put;

	ret = xa_alloc(&file_priv->jobs, &handle, job, xa_limit_32b, GFP_KERNEL);
	if (ret)
		goto err_put;

	job->handle = handle;
	args->handle = handle;

	return 0;

err_put:
	thames_job_put(job);
	return ret;
}

static struct thames_sched_job *thames_sched_job_new(struct drm_file *file, u32 handle,
						     struct thames_submit_bos *bos)
{
	struct thames_file_priv *file_priv = file->driver_priv;
	struct thames_job *job;
	struct thames_sched_job *sched_job;
	int ret;

	xa_lock(&file_priv->jobs);
	job = xa_load(&file_priv->jobs, handle);
	if (job)
		kref_get(&job->refcount);
	xa_unlock(&file_priv->jobs);

	if (!job)
		return ERR_PTR(-ENOENT);

	sched_job = kzalloc_obj(*sched_job, GFP_KERNEL);
	if (!sched_job) {
		thames_job_put(job);
		return ERR_PTR(-ENOMEM);
	}

	kref_init(&sched_job->refcount);
	INIT_LIST_HEAD(&sched_job->node);
	sched_job->tdev = job->tdev;
	sched_job->job = job; /* The lookup's reference. */
	/*
	 * Put in thames_sched_job_cleanup(), so the Context outlives its file
	 * while the Job may still run or be counted towards the ban.
	 */
	kref_get(&file_priv->refcount);
	sched_job->file_priv = file_priv;
	thames_context_add_job(file_priv);
	kref_get(&bos->refcount);
	sched_job->bos = bos;

	sched_job->done_fence = kzalloc_obj(*sched_job->done_fence);
	if (!sched_job->done_fence) {
		thames_sched_job_put(sched_job);
		return ERR_PTR(-ENOMEM);
	}

	ret = drm_sched_job_init(&sched_job->base, &file_priv->sched_entity, 1, NULL,
				 file->client_id);
	if (ret) {
		thames_sched_job_put(sched_job);
		return ERR_PTR(ret);
	}

	return sched_job;
}

static int thames_submit_bos_lookup(struct drm_file *file,
				    const struct drm_thames_job_submit *args,
				    struct thames_submit_bos **out)
{
	const struct drm_thames_obj_array *lists[2] = { &args->read_handles,
							&args->write_handles };
	struct thames_submit_bos *bos;
	u32 total = 0, n = 0, l, i;

	for (l = 0; l < ARRAY_SIZE(lists); l++) {
		if (lists[l]->count > THAMES_MAX_SUBMIT_BOS - total)
			return -EINVAL;
		total += lists[l]->count;
	}

	bos = kvzalloc(struct_size(bos, bos, total), GFP_KERNEL);
	if (!bos)
		return -ENOMEM;

	kref_init(&bos->refcount);
	bos->count = total;
	bos->read_count = args->read_handles.count;

	for (l = 0; l < ARRAY_SIZE(lists); l++) {
		u32 *handles;

		if (!lists[l]->count)
			continue;

		handles = thames_get_uobj_array(lists[l], sizeof(*handles), sizeof(*handles));
		if (IS_ERR(handles)) {
			thames_submit_bos_put(bos);
			return PTR_ERR(handles);
		}

		for (i = 0; i < lists[l]->count; i++, n++) {
			bos->bos[n] = drm_gem_object_lookup(file, handles[i]);
			if (!bos->bos[n]) {
				kvfree(handles);
				thames_submit_bos_put(bos);
				return -ENOENT;
			}
		}

		kvfree(handles);
	}

	*out = bos;
	return 0;
}

/*
 * Each chain is allocated before the first push, so adding the timeline points
 * after the pushes cannot fail.
 */
struct thames_submit_syncs {
	u32 count;
	struct drm_thames_sync_op *ops;
	struct thames_sync_signal {
		struct drm_syncobj *syncobj;
		struct dma_fence_chain *chain;
	} *signals;
};

static int thames_sync_op_check(const struct drm_thames_sync_op *op)
{
	if (op->flags != (DRM_THAMES_SYNC_OP_HANDLE_TYPE_TIMELINE_SYNCOBJ |
			  DRM_THAMES_SYNC_OP_SIGNAL))
		return -EINVAL;

	return op->timeline_value ? 0 : -EINVAL;
}

static void thames_submit_syncs_free(struct thames_submit_syncs *syncs)
{
	u32 i;

	for (i = 0; i < syncs->count; i++) {
		if (syncs->signals[i].syncobj)
			drm_syncobj_put(syncs->signals[i].syncobj);
		dma_fence_chain_free(syncs->signals[i].chain);
	}

	kvfree(syncs->signals);
	kvfree(syncs->ops);
}

static int thames_submit_syncs_get(struct drm_file *file, const struct drm_thames_obj_array *in,
				   struct thames_submit_syncs *syncs)
{
	struct drm_thames_sync_op *ops;
	u32 i;
	int ret;

	if (!in->count)
		return 0;

	if (in->count > THAMES_MAX_SUBMIT_SYNCS)
		return -EINVAL;

	ops = thames_get_uobj_array(in, offsetofend(struct drm_thames_sync_op, timeline_value),
				    sizeof(*ops));
	if (IS_ERR(ops))
		return PTR_ERR(ops);
	syncs->ops = ops;

	syncs->signals = kvcalloc(in->count, sizeof(*syncs->signals), GFP_KERNEL);
	if (!syncs->signals)
		return -ENOMEM;
	syncs->count = in->count;

	for (i = 0; i < syncs->count; i++) {
		struct thames_sync_signal *signal = &syncs->signals[i];

		ret = thames_sync_op_check(&ops[i]);
		if (ret)
			return ret;

		signal->syncobj = drm_syncobj_find(file, ops[i].handle);
		if (!signal->syncobj)
			return -ENOENT;

		signal->chain = dma_fence_chain_alloc();
		if (!signal->chain)
			return -ENOMEM;
	}

	return 0;
}

static void thames_submit_syncs_signal(struct thames_submit_syncs *syncs, struct dma_fence *fence)
{
	u32 i;

	for (i = 0; i < syncs->count; i++) {
		struct thames_sync_signal *signal = &syncs->signals[i];

		drm_syncobj_add_point(signal->syncobj, signal->chain, fence,
				      syncs->ops[i].timeline_value);
		signal->chain = NULL;
	}
}

int thames_ioctl_job_submit(struct drm_device *dev, void *data, struct drm_file *file)
{
	struct drm_thames_job_submit *args = data;
	struct thames_file_priv *file_priv = file->driver_priv;
	struct thames_submit_syncs syncs = {};
	struct thames_submit_bos *bos = NULL;
	struct ww_acquire_ctx acquire_ctx;
	struct thames_sched_job **subs = NULL;
	struct dma_fence *last;
	u32 count = args->jobs.count;
	u32 pushed = 0;
	u32 *handles;
	unsigned int i;
	int ret = 0;

	if (args->flags || args->pad)
		return -EINVAL;

	if (!count || count > THAMES_MAX_JOBS_PER_SUBMIT)
		return -EINVAL;

	handles = thames_get_uobj_array(&args->jobs, sizeof(u32), sizeof(u32));
	if (IS_ERR(handles))
		return PTR_ERR(handles);

	if (thames_context_banned(file_priv)) {
		dev_warn_ratelimited(dev->dev, "Context %u is banned; submission refused\n",
				     file_priv->context_id);
		ret = -ECANCELED;
		goto out_free;
	}

	ret = thames_submit_syncs_get(file, &args->syncs, &syncs);
	if (ret)
		goto out_syncs;

	ret = thames_submit_bos_lookup(file, args, &bos);
	if (ret)
		goto out_syncs;

	subs = kvcalloc(count, sizeof(*subs), GFP_KERNEL);
	if (!subs) {
		ret = -ENOMEM;
		goto out_put;
	}

	for (i = 0; i < count; i++) {
		subs[i] = thames_sched_job_new(file, handles[i], bos);
		if (IS_ERR(subs[i])) {
			ret = PTR_ERR(subs[i]);
			subs[i] = NULL;
			goto out_subs;
		}
	}

	ret = drm_gem_lock_reservations(bos->bos, bos->count, &acquire_ctx);
	if (ret)
		goto out_subs;

	/*
	 * Only the first Job waits: the entity runs the call's Jobs in order.
	 */
	ret = thames_acquire_object_fences(bos->bos, bos->read_count, &subs[0]->base, false);
	if (ret)
		goto out_unlock;

	ret = thames_acquire_object_fences(&bos->bos[bos->read_count], bos->count - bos->read_count,
					   &subs[0]->base, true);
	if (ret)
		goto out_unlock;

	for (pushed = 0; pushed < count; pushed++)
		thames_job_push(subs[pushed]);

	last = subs[count - 1]->inference_done_fence;
	thames_attach_object_fences(bos->bos, bos->read_count, last, DMA_RESV_USAGE_READ);
	thames_attach_object_fences(&bos->bos[bos->read_count], bos->count - bos->read_count, last,
				    DMA_RESV_USAGE_WRITE);
	thames_submit_syncs_signal(&syncs, last);

out_unlock:
	drm_gem_unlock_reservations(bos->bos, bos->count, &acquire_ctx);
out_subs:
	for (i = 0; i < count; i++) {
		if (!subs[i])
			continue;
		if (i >= pushed)
			drm_sched_job_cleanup(&subs[i]->base);
		/*
		 * The reference thames_sched_job_new() took; the scheduler
		 * holds its own.
		 */
		thames_sched_job_put(subs[i]);
	}
	kvfree(subs);
out_put:
	thames_submit_bos_put(bos);
out_syncs:
	thames_submit_syncs_free(&syncs);
out_free:
	kvfree(handles);
	return ret;
}

int thames_ioctl_job_destroy(struct drm_device *dev, void *data, struct drm_file *file)
{
	struct drm_thames_job_destroy *args = data;
	struct thames_file_priv *file_priv = file->driver_priv;
	struct thames_job *job;

	if (args->pad)
		return -EINVAL;

	job = xa_erase(&file_priv->jobs, args->handle);
	if (!job)
		return -ENOENT;

	/* A submission still running holds its own reference. */
	thames_job_put(job);

	return 0;
}

int thames_job_query_fault(struct thames_file_priv *file_priv, struct drm_thames_job_fault *fault)
{
	struct thames_job *job;
	int ret = 0;

	xa_lock(&file_priv->jobs);
	job = xa_load(&file_priv->jobs, fault->job);
	if (job)
		kref_get(&job->refcount);
	xa_unlock(&file_priv->jobs);

	if (!job)
		return -ENOENT;

	scoped_guard(mutex, &job->lock) {
		if (job->fault_valid) {
			fault->kind = job->fault_kind;
			memcpy(fault->registers, job->fault_registers, sizeof(fault->registers));
		} else {
			ret = -ENOENT;
		}
	}

	thames_job_put(job);

	return ret;
}
