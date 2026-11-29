// SPDX-License-Identifier: GPL-2.0-only
/* Copyright 2026 Texas Instruments Incorporated - https://www.ti.com/ */

#include <linux/dev_printk.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/mailbox_client.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/random.h>
#include <linux/remoteproc.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <linux/sys_soc.h>

#include <drm/thames_accel.h>

#include "thames_abi.h"
#include "thames_core.h"
#include "thames_device.h"
#include "thames_gem.h"
#include "thames_job.h"
#include "thames_transfers.h"

#define THAMES_RESTART_TIMEOUT_MS	5000

#define THAMES_IDLE_TIMEOUT_MS		2000

/*
 * The IPC memory is the core's first memory-region, which remoteproc allocates
 * from only for virtio rings and carveouts this firmware does not have.
 */
#define THAMES_IPC_MEMORY_REGION	0

static_assert(THAMES_HW_J722S_C7524 == DRM_THAMES_HW_J722S_C7524);

static const struct soc_device_attribute thames_socs[] = {
	{ .family = "J722S", .data = (void *)(uintptr_t)THAMES_HW_J722S_C7524 },
	{ }
};

static int thames_core_read_window(struct thames_core *core, const char *name,
				   struct resource *window)
{
	int index, err;

	index = of_property_match_string(core->of_node, "reg-names", name);
	if (index < 0) {
		dev_err(core->dev, "Missing '%s' reg entry on the DSP node\n", name);
		return index;
	}

	err = of_address_to_resource(core->of_node, index, window);
	if (err) {
		dev_err(core->dev, "Failed to read the '%s' window: %d\n", name, err);
		return err;
	}

	return 0;
}

static int thames_core_read_windows(struct thames_core *core)
{
	int err;

	err = thames_core_read_window(core, "l2sram", &core->l2sram);
	if (err)
		return err;

	err = thames_core_read_window(core, "l2aux", &core->l2aux);
	if (err)
		return err;

	return thames_core_read_window(core, "dru", &core->dru);
}

/*
 * Copied once, so a firmware rewriting its handshake cannot change a value
 * after the check.
 */
static int thames_core_read_caps(struct thames_core *core, struct thames_handshake *handshake,
				 struct thames_caps *caps)
{
	struct thames_device *tdev = core->tdev;
	u64 dru_window = resource_size(&core->dru);
	u64 dru_kernel_offset, dru_kernel_size;
	u32 dru_kernel_channel_first;
	size_t pool_offset = offsetof(struct thames_ipc, transfer_table_pool);
	int i;

	caps->dru_channel_count = READ_ONCE(handshake->dru_channel_count);
	caps->dru_queue_depth = READ_ONCE(handshake->dru_queue_depth);
	caps->asid_bits = READ_ONCE(handshake->asid_bits);
	caps->dru_channel_stride = READ_ONCE(handshake->dru_channel_stride);
	caps->timestamp_hz = READ_ONCE(handshake->timestamp_hz);
	caps->transfer_table_pool_size = READ_ONCE(handshake->transfer_table_pool_size);
	caps->dru_capabilities = READ_ONCE(handshake->dru_capabilities);
	dru_kernel_channel_first = READ_ONCE(handshake->dru_kernel_channel_first);
	for (i = 0; i < THAMES_NUM_WINDOWS; i++)
		caps->window_sizes[i] = resource_size(thames_core_window(core, i));

	if (!caps->dru_channel_count || !caps->dru_queue_depth ||
	    (u64)caps->dru_channel_count * caps->dru_queue_depth > U16_MAX) {
		dev_err(core->dev,
			"Firmware DRU of %u channels of depth %u is empty or exceeds a group's count of %u transfers\n",
			caps->dru_channel_count, caps->dru_queue_depth, U16_MAX);
		return -EINVAL;
	}

	if (!caps->dru_channel_stride || !caps->timestamp_hz) {
		dev_err(core->dev, "Firmware DRU channel stride %u or timestamp clock %u Hz is zero\n",
			caps->dru_channel_stride, caps->timestamp_hz);
		return -EINVAL;
	}

	if (!caps->transfer_table_pool_size ||
	    !IS_ALIGNED(caps->transfer_table_pool_size, THAMES_ABI_LINE_SIZE) ||
	    pool_offset + caps->transfer_table_pool_size > core->ipc_size) {
		dev_err(core->dev,
			"Firmware transfer table pool of 0x%x bytes at 0x%zx is empty, not whole lines, or past the 0x%zx-byte IPC memory\n",
			caps->transfer_table_pool_size, pool_offset, core->ipc_size);
		return -EINVAL;
	}

	if (THAMES_TRANSFER_TABLE_SIZE(THAMES_JOB_MAX_TRANSFERS, THAMES_JOB_MAX_TRANSFERS) >
	    caps->transfer_table_pool_size) {
		dev_err(core->dev,
			"Firmware transfer table pool of 0x%x bytes is smaller than a %u-transfer table\n",
			caps->transfer_table_pool_size, THAMES_JOB_MAX_TRANSFERS);
		return -EINVAL;
	}

	if (caps->dru_capabilities &&
	    (caps->dru_capabilities & THAMES_TRANSFER_TYPES) != THAMES_TRANSFER_TYPES) {
		dev_err(core->dev,
			"Firmware DRU capabilities 0x%llx lack the transfer types 0x%lx the driver accepts\n",
			caps->dru_capabilities, THAMES_TRANSFER_TYPES);
		return -EINVAL;
	}

	dru_kernel_offset = (u64)dru_kernel_channel_first * caps->dru_channel_stride;
	dru_kernel_size = (u64)caps->dru_channel_count * caps->dru_channel_stride;
	if (caps->dru_channel_count > THAMES_MAX_DRU_CHANNELS ||
	    !IS_ALIGNED(dru_kernel_offset, SZ_4K) || dru_kernel_size > SZ_4K ||
	    dru_kernel_offset + SZ_4K > dru_window) {
		dev_err(core->dev,
			"Firmware DRU of %u channels from channel %u, 0x%x bytes apart, is not one page of its own in the 0x%llx-byte DRU window, or exceeds the driver's %d channels\n",
			caps->dru_channel_count, dru_kernel_channel_first,
			caps->dru_channel_stride, dru_window, THAMES_MAX_DRU_CHANNELS);
		return -EINVAL;
	}
	caps->window_sizes[THAMES_WINDOW_DRU] = round_up(dru_kernel_size, SZ_4K);

	if (!caps->asid_bits || caps->asid_bits > 16) {
		dev_err(core->dev, "Firmware ASID width %u is not 1 to 16 bits\n",
			caps->asid_bits);
		return -EINVAL;
	}

	/*
	 * A Context maps every core's DRU channels when the Context is
	 * created, from channel 0 on a core that has not attached yet, so a
	 * core attaching later must report the first channel its Contexts map.
	 */
	if (tdev->has_caps &&
	    (memcmp(caps, &tdev->caps, sizeof(*caps)) ||
	     dru_kernel_channel_first != core->dru_kernel_channel_first)) {
		dev_err(core->dev,
			"Capabilities, window sizes or first DRU channel differ from those the device was set up with\n");
		return -EINVAL;
	}

	core->dru_kernel_channel_first = dru_kernel_channel_first;

	return 0;
}

/*
 * The IPC memory is a reserved region that nothing frees, so it outlives every
 * stop and start of the core and every reload of the driver.
 */
static int thames_core_map_ipc(struct thames_core *core)
{
	struct resource res;
	int err;

	err = of_reserved_mem_region_to_resource(core->of_node, THAMES_IPC_MEMORY_REGION, &res);
	if (err) {
		dev_err(core->dev, "No shared block as memory-region %d of %pOF: %d\n",
			THAMES_IPC_MEMORY_REGION, core->of_node, err);
		return err;
	}

	if (resource_size(&res) < sizeof(struct thames_ipc)) {
		dev_err(core->dev, "The shared block %pR is smaller than the layout's 0x%zx bytes\n",
			&res, sizeof(struct thames_ipc));
		return -EINVAL;
	}

	core->ipc = memremap(res.start, resource_size(&res), MEMREMAP_WC);
	if (!core->ipc) {
		dev_err(core->dev, "Failed to map the shared block %pR\n", &res);
		return -ENOMEM;
	}

	core->ipc_address = res.start;
	core->ipc_size = resource_size(&res);

	return 0;
}

static void thames_core_unmap_ipc(struct thames_core *core)
{
	memunmap(core->ipc);
	core->ipc = NULL;
}

static int thames_core_check_abi(struct thames_core *core, u32 abi)
{
	if (THAMES_ABI_VERSION_MAJOR(abi) == THAMES_ABI_MAJOR)
		return 0;

	dev_err(core->dev, THAMES_CORE_FMT
		" runs firmware of ABI %u.%u.%u, the driver's is %u.%u.%u: majors differ; refusing the core, left running\n",
		THAMES_CORE_ARG(core), THAMES_ABI_VERSION_MAJOR(abi),
		THAMES_ABI_VERSION_MINOR(abi), THAMES_ABI_VERSION_PATCH(abi),
		THAMES_ABI_MAJOR, THAMES_ABI_MINOR, THAMES_ABI_PATCH);
	return -ENODEV;
}

static u64 thames_core_challenge_echo(struct thames_core *core)
{
	return READ_ONCE(core->ipc->handshake.challenge_echo);
}

/* The IPC memory may still hold the handshake of a firmware before this boot. */
static int thames_core_wait_handshake(struct thames_core *core)
{
	u64 challenge, found, echo;
	ktime_t start;
	u32 abi;
	int err;

	do {
		challenge = get_random_u64();
	} while (!challenge);

	found = thames_core_challenge_echo(core);
	WRITE_ONCE(core->ipc->ring.challenge, challenge);
	/* Order the challenge before the doorbell. */
	wmb();

	/*
	 * A doorbell rung before the firmware listens is lost; its loop reads
	 * the challenge on its first pass all the same.
	 */
	mbox_send_message(core->mbox_chan, (void *)(uintptr_t)THAMES_DOORBELL);

	start = ktime_get();
	err = read_poll_timeout(thames_core_challenge_echo, echo, echo == challenge,
				10 * USEC_PER_MSEC, THAMES_RESTART_TIMEOUT_MS * USEC_PER_MSEC,
				false, core);
	dev_dbg(core->dev, THAMES_CORE_FMT
		" challenge %#llx, echo %#llx before the wait, %#llx after %lld ms\n",
		THAMES_CORE_ARG(core), challenge, found, echo, ktime_ms_delta(ktime_get(), start));
	if (err) {
		abi = READ_ONCE(core->ipc->handshake.abi_version);
		if (abi && thames_core_check_abi(core, abi))
			return -ENODEV;

		dev_err(core->dev, THAMES_CORE_FMT
			" did not answer the challenge within %u ms; refusing the core, left running\n",
			THAMES_CORE_ARG(core), THAMES_RESTART_TIMEOUT_MS);
		return err;
	}

	/* Read the handshake after the echo that says it is written. */
	rmb();
	return 0;
}

static int thames_core_read_handshake(struct thames_core *core, struct thames_caps *caps)
{
	struct thames_handshake *handshake = &core->ipc->handshake;
	const struct soc_device_attribute *soc;
	u64 ipc_address;
	int err;

	err = thames_core_check_abi(core, READ_ONCE(handshake->abi_version));
	if (err)
		return err;

	ipc_address = READ_ONCE(handshake->ipc_address);
	if (ipc_address != core->ipc_address) {
		dev_err(core->dev, THAMES_CORE_FMT
			" runs firmware linked for a shared block at %#llx, the device tree reserves it at %pa; refusing the core, left running\n",
			THAMES_CORE_ARG(core), ipc_address, &core->ipc_address);
		return -ENODEV;
	}

	caps->hardware_id = READ_ONCE(handshake->hardware_id);
	soc = soc_device_match(thames_socs);
	if (!soc) {
		dev_err(core->dev, THAMES_CORE_FMT
			" runs firmware for hardware ID %u, and k3-socinfo identified no SoC the driver knows; refusing the core, left running\n",
			THAMES_CORE_ARG(core), caps->hardware_id);
		return -ENODEV;
	}

	if (caps->hardware_id != (uintptr_t)soc->data) {
		dev_err(core->dev, THAMES_CORE_FMT
			" runs firmware for hardware ID %u, the %s SoC's is %u; refusing the core, left running\n",
			THAMES_CORE_ARG(core), caps->hardware_id, soc->family,
			(u32)(uintptr_t)soc->data);
		return -ENODEV;
	}

	return thames_core_read_caps(core, handshake, caps);
}

static void thames_mbox_rx(struct mbox_client *cl, void *mssg)
{
	struct thames_core *core = container_of(cl, struct thames_core, mbox_client);

	dev_dbg(core->dev, "Doorbell on " THAMES_CORE_FMT ": 0x%x\n", THAMES_CORE_ARG(core),
		(u32)(uintptr_t)mssg);
	thames_job_complete(core);
}

/*
 * On the K3 driver's device: the mailbox core reads the mboxes of its node,
 * and that driver holds only the first channel.
 */
static int thames_core_request_doorbell(struct thames_core *core)
{
	struct mbox_client *cl = &core->mbox_client;

	cl->dev = core->dev;
	cl->rx_callback = thames_mbox_rx;
	cl->tx_block = false;
	cl->knows_txdone = false;

	core->mbox_chan = mbox_request_channel(cl, 1);
	if (IS_ERR(core->mbox_chan)) {
		int err = PTR_ERR(core->mbox_chan);

		core->mbox_chan = NULL;
		return err;
	}

	return 0;
}

static void thames_core_free_doorbell(struct thames_core *core)
{
	mbox_free_channel(core->mbox_chan);
	core->mbox_chan = NULL;
}

/* With every core offline all stay ready, so an entity keeps a run queue. */
static void thames_core_update_sched_ready(struct thames_device *tdev)
{
	bool any_online = false;
	unsigned int i;

	guard(mutex)(&tdev->sched_lock);

	for (i = 0; i < tdev->num_cores; i++)
		any_online |= !thames_core_is_dead(&tdev->cores[i]);

	for (i = 0; i < tdev->num_cores; i++)
		tdev->cores[i].sched.ready = !any_online ||
					     !thames_core_is_dead(&tdev->cores[i]);
}

bool thames_core_test_and_set_offline(struct thames_core *core)
{
	bool was_online = !atomic_xchg(&core->dead, 1);

	thames_core_update_sched_ready(core->tdev);

	return was_online;
}

void thames_core_set_online(struct thames_core *core)
{
	atomic_set(&core->dead, 0);

	thames_core_update_sched_ready(core->tdev);
}

static int thames_core_rproc_boot(struct thames_core *core)
{
	int err;

	WRITE_ONCE(core->rproc_caller, current);
	err = rproc_boot(core->rproc);
	WRITE_ONCE(core->rproc_caller, NULL);

	return err;
}

static int thames_core_rproc_shutdown(struct thames_core *core)
{
	int err;

	WRITE_ONCE(core->rproc_caller, current);
	err = rproc_shutdown(core->rproc);
	WRITE_ONCE(core->rproc_caller, NULL);

	return err;
}

static bool thames_core_rproc_is_ours(struct thames_core *core)
{
	return READ_ONCE(core->rproc_caller) == current;
}

/* The stop cannot be refused from here; the core is taken offline before it. */
static void thames_core_subdev_stop(struct rproc_subdev *subdev, bool crashed)
{
	struct thames_core *core = container_of(subdev, struct thames_core, subdev);
	bool idle;

	if (thames_core_rproc_is_ours(core))
		return;

	if (thames_core_test_and_set_offline(core))
		dev_warn(core->dev, THAMES_CORE_FMT
			 " is stopped through remoteproc; it is offline until remoteproc starts it again\n",
			 THAMES_CORE_ARG(core));

	/* Its fence lock may be held by a thread that never returns. */
	if (core->completion_stuck)
		return;

	if (!crashed &&
	    read_poll_timeout(thames_core_idles, idle, idle, USEC_PER_MSEC,
			      THAMES_IDLE_TIMEOUT_MS * USEC_PER_MSEC, false, core))
		dev_crit(core->dev, THAMES_CORE_FMT " is not known to idle; remoteproc stops it all the same\n",
			 THAMES_CORE_ARG(core));

	thames_job_complete(core);
	thames_job_fail_submitted(core);
}

/* Under the core's rproc lock. */
static int thames_core_attach(struct thames_core *core)
{
	struct thames_device *tdev = core->tdev;
	struct thames_caps caps = {};
	u32 head, tail;
	int err;

	guard(mutex)(&tdev->attach_lock);

	err = thames_core_wait_handshake(core);
	if (err)
		return err;

	err = thames_core_read_handshake(core, &caps);
	if (err)
		return err;

	head = READ_ONCE(core->ipc->ring.head);
	tail = READ_ONCE(core->ipc->ring.tail);
	if (head != tail) {
		dev_err(core->dev, "Ring on " THAMES_CORE_FMT
			" is not empty after its boot (tail %u, head %u)\n",
			THAMES_CORE_ARG(core), tail, head);
		return -EIO;
	}

	core->ring_tail = head;
	thames_context_rewrite_entries(core);
	thames_transfers_rewrite(core);
	thames_job_release_held(core);

	core->suspended = false;
	core->unfinished_seqno = 0;

	if (!tdev->has_caps) {
		tdev->caps = caps;
		/* Pairs with thames_open(). */
		smp_store_release(&tdev->has_caps, true);
	}

	thames_core_set_online(core);

	return 0;
}

static int thames_core_subdev_start(struct rproc_subdev *subdev)
{
	struct thames_core *core = container_of(subdev, struct thames_core, subdev);
	int err;

	if (thames_core_rproc_is_ours(core))
		return 0;

	if (core->completion_stuck) {
		dev_crit(core->dev, THAMES_CORE_FMT
			 " stays offline: a completion of its never finished, a reboot is needed to use it again\n",
			 THAMES_CORE_ARG(core));
		return 0;
	}

	err = thames_core_attach(core);
	if (err) {
		dev_crit(core->dev, THAMES_CORE_FMT
			 " started through remoteproc did not attach (%d); it stays offline, left running\n",
			 THAMES_CORE_ARG(core), err);
		return 0;
	}

	dev_info(core->dev, THAMES_CORE_FMT " started through remoteproc; it is online\n",
		 THAMES_CORE_ARG(core));

	return 0;
}

int thames_core_init(struct thames_core *core)
{
	struct device_link *link;
	struct rproc *rproc;
	int err;

	/* Without a phandle the lookup would defer forever. */
	if (!core->of_node->phandle) {
		dev_err(core->tdev->ddev.dev, "%pOF has no phandle to find its remoteproc by\n",
			core->of_node);
		return -EINVAL;
	}

	rproc = rproc_get_by_phandle(core->of_node->phandle);
	if (!rproc)
		return dev_err_probe(core->tdev->ddev.dev, -EPROBE_DEFER,
				     "%pOF: no remoteproc registered for it yet\n", core->of_node);

	core->rproc = rproc;
	core->dev = rproc->dev.parent;
	snprintf(core->name, sizeof(core->name), "DSP core %s (index %u)", dev_name(core->dev),
		 core->index);

	err = thames_core_read_windows(core);
	if (err)
		goto err_put;

	err = thames_core_map_ipc(core);
	if (err)
		goto err_put;

	/*
	 * Before the doorbell: requesting it delivers at once a word the core
	 * wrote while no driver was loaded.
	 */
	err = thames_job_init(core);
	if (err)
		goto err_unmap;

	err = thames_core_request_doorbell(core);
	if (err)
		goto err_job;

	/*
	 * As late as possible, since a driver cannot drop a managed link: a
	 * probe that fails after this point leaves the link in place.  Through
	 * the link the PM core suspends this driver before the DSP, and an
	 * unbind of the K3 driver unbinds this one first.
	 */
	link = device_link_add(core->tdev->ddev.dev, core->dev, DL_FLAG_AUTOPROBE_CONSUMER);
	if (!link) {
		dev_err(core->tdev->ddev.dev, "Failed to link to %s\n", dev_name(core->dev));
		err = -EINVAL;
		goto err_doorbell;
	}

	/* An unbind of the K3 driver begun before the link does not wait for this one. */
	if (READ_ONCE(link->status) != DL_STATE_CONSUMER_PROBE) {
		err = dev_err_probe(core->tdev->ddev.dev, -EPROBE_DEFER,
				    "%s is not bound to its driver\n", dev_name(core->dev));
		goto err_doorbell;
	}

	return 0;

err_doorbell:
	thames_core_free_doorbell(core);
err_job:
	thames_job_fini(core);
err_unmap:
	thames_core_unmap_ipc(core);
err_put:
	rproc_put(rproc);
	core->rproc = NULL;
	return err;
}

/*
 * Unlike rpmsg's, this subdevice joins an rproc that is already registered, so
 * rproc->lock is held across rproc_add_subdev() and the state check.
 * remoteproc holds the same lock while it starts and stops the subdevices, so a
 * core found running attaches here, and one that starts later attaches in
 * thames_core_subdev_start().
 */
void thames_core_add_subdev(struct thames_core *core)
{
	struct rproc *rproc = core->rproc;
	int err;

	thames_core_test_and_set_offline(core);

	core->subdev.start = thames_core_subdev_start;
	core->subdev.stop = thames_core_subdev_stop;

	guard(mutex)(&rproc->lock);

	rproc_add_subdev(rproc, &core->subdev);

	if (rproc->state != RPROC_RUNNING && rproc->state != RPROC_ATTACHED) {
		dev_info(core->dev, THAMES_CORE_FMT
			 " is not running; it is offline until remoteproc starts it\n",
			 THAMES_CORE_ARG(core));
		return;
	}

	err = thames_core_attach(core);
	if (err)
		dev_err(core->dev, THAMES_CORE_FMT
			" did not attach (%d); it is offline until remoteproc stops and starts it, left running\n",
			THAMES_CORE_ARG(core), err);
}

void thames_core_fini(struct thames_core *core)
{
	scoped_guard(mutex, &core->rproc->lock)
		rproc_remove_subdev(core->rproc, &core->subdev);

	thames_job_drain(core);
	if (core->mbox_chan)
		thames_core_free_doorbell(core);
	thames_job_fini(core);
	/*
	 * Drop only our reference and keep the boot count: the core runs on
	 * for the next load to reattach to; only a reset or a suspend, which
	 * idle it first, stop it.
	 */
	rproc_put(core->rproc);
	core->rproc = NULL;
	thames_core_unmap_ipc(core);
	of_node_put(core->of_node);
	core->of_node = NULL;
}

/*
 * The system firmware accepts a stop only of a core in IDLE.  The firmware
 * idles once it has taken every entry on the Ring, and after its own fault,
 * which leaves the head on the faulting entry.
 */
bool thames_core_idles(struct thames_core *core)
{
	u32 head = READ_ONCE(core->ipc->ring.head);
	u32 slot = head % THAMES_RING_DEPTH;
	struct thames_fault_record *record = &core->ipc->fault_records[slot];

	if (head == core->ring_tail)
		return true;

	/* Read the fault record after the head that says it is there. */
	rmb();
	return READ_ONCE(record->kind) == DRM_THAMES_FAULT_FIRMWARE;
}

/* Runs on reset_wq, the ordered queue the timeout handler runs on. */
int thames_core_reset(struct thames_core *core)
{
	struct thames_caps caps = {};
	struct rproc *rproc = core->rproc;
	bool idle;
	int err;

	err = read_poll_timeout(thames_core_idles, idle, idle, USEC_PER_MSEC,
				THAMES_IDLE_TIMEOUT_MS * USEC_PER_MSEC, false, core);
	if (err) {
		dev_crit(core->dev, THAMES_CORE_FMT " is not known to idle; not stopping it\n",
			 THAMES_CORE_ARG(core));
		return -EBUSY;
	}

	dev_warn(core->dev, "Resetting " THAMES_CORE_FMT "\n", THAMES_CORE_ARG(core));

	err = thames_core_rproc_shutdown(core);
	if (!err && rproc->state != RPROC_OFFLINE) {
		dev_err(core->dev, THAMES_CORE_FMT " is kept running by another power count; not resetting it\n",
			THAMES_CORE_ARG(core));
		thames_core_rproc_boot(core);
		return -EBUSY;
	}
	if (err)
		return err;

	err = thames_core_rproc_boot(core);
	if (err)
		return err;

	err = thames_core_wait_handshake(core);
	if (err)
		return err;

	return thames_core_read_handshake(core, &caps);
}

/*
 * rproc_shutdown() stops the core only when it drops the last power count.  The
 * core holds one: the count remoteproc took to boot or attach it, or the one
 * the driver's own rproc_boot() took back after a reset or a resume.  A count
 * anyone else holds keeps the core running, and the suspend is refused.
 */
int thames_core_suspend(struct thames_core *core)
{
	struct rproc *rproc = core->rproc;
	int err;

	err = thames_job_suspend(core);
	if (err)
		return err;

	if (core->suspended)
		return 0;

	if (thames_core_is_dead(core)) {
		dev_warn(core->dev, THAMES_CORE_FMT " is offline; leaving it as it is across the suspend\n",
			 THAMES_CORE_ARG(core));
		return 0;
	}

	err = thames_core_rproc_shutdown(core);
	if (!err && rproc->state != RPROC_OFFLINE) {
		dev_err(core->dev, THAMES_CORE_FMT
			" is kept running by another power count; refusing the suspend\n",
			THAMES_CORE_ARG(core));
		thames_core_rproc_boot(core);
		err = -EBUSY;
	}
	if (err) {
		thames_job_resume(core);
		return err;
	}

	core->suspended = true;
	return 0;
}

/*
 * The firmware empties the Ring at boot and moves its head to the tail it
 * finds.
 */
int thames_core_resume(struct thames_core *core)
{
	struct thames_caps caps = {};
	u32 head, tail;
	int err = 0;

	if (!core->suspended || thames_core_is_dead(core))
		goto restart;

	err = thames_core_rproc_boot(core);
	if (err)
		goto offline;

	core->suspended = false;

	err = thames_core_wait_handshake(core);
	if (err)
		goto offline;

	err = thames_core_read_handshake(core, &caps);
	if (err)
		goto offline;

	head = READ_ONCE(core->ipc->ring.head);
	tail = READ_ONCE(core->ipc->ring.tail);
	if (head != tail) {
		dev_err(core->dev, "Ring on " THAMES_CORE_FMT
			" is not empty after its boot (tail %u, head %u)\n",
			THAMES_CORE_ARG(core), tail, head);
		err = -EIO;
		goto offline;
	}
	core->ring_tail = head;

	thames_context_rewrite_entries(core);
	thames_transfers_rewrite(core);
	goto restart;

offline:
	thames_core_test_and_set_offline(core);
	dev_crit(core->dev, THAMES_CORE_FMT
		 " did not come back from the suspend (%d); it is offline until it is stopped and started again through remoteproc\n",
		 THAMES_CORE_ARG(core), err);
restart:
	thames_job_resume(core);
	return err;
}
