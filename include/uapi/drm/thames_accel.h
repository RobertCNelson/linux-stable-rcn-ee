/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 Texas Instruments Incorporated - https://www.ti.com/ */
#ifndef _THAMES_DRM_H_
#define _THAMES_DRM_H_

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

/**
 * DOC: Terms
 *
 * Context: one client's address space on the DSP, a page table and the
 * buffers bound in it; a fault belongs to a Context, isolation is between
 * Contexts.
 *
 * Kernel: the compiled program a Job runs on a DSP core; never the Linux
 * kernel, which is "the kernel driver" here.
 *
 * Job: an object a client creates once and submits any number of times:
 * one Kernel with its parameters and its transfers.
 *
 * Ring: a core's queue of submitted Jobs, one entry each, run in order.
 *
 * Fence: the completion of a submitted Job, a dma-fence the kernel driver
 * signals when the Job ends, with an error when the Job failed.
 *
 * DRU: the Data Routing Unit, the DMA engine a Job's transfers program;
 * it addresses physical memory, not a Context.
 *
 * Dispatch: the Job type that runs a Kernel with its transfers, the only
 * type.
 */

/**
 * DOC: IOCTL IDs
 *
 * enum drm_thames_ioctl_id - IOCTL IDs
 *
 * Place new ioctls at the end, don't re-order, don't replace or remove entries.
 *
 * These IDs are not meant to be used directly. Use the DRM_IOCTL_THAMES_xxx
 * definitions instead.
 */
enum drm_thames_ioctl_id {
	/** @DRM_THAMES_BO_CREATE: Create a buffer object. */
	DRM_THAMES_BO_CREATE,

	/**
	 * @DRM_THAMES_BO_MMAP_OFFSET: Get the file offset to pass to
	 * mmap to map a GEM object.
	 */
	DRM_THAMES_BO_MMAP_OFFSET,

	/** @DRM_THAMES_DEV_QUERY: Query the device's capabilities. */
	DRM_THAMES_DEV_QUERY,

	/**
	 * @DRM_THAMES_BO_BIND: Bind buffers into the file's Context at the
	 * addresses the client chooses, or unbind them.
	 */
	DRM_THAMES_BO_BIND,
};

/**
 * DOC: IOCTL arguments
 */

/**
 * enum drm_thames_bo_flags - Buffer object flags, passed at creation time.
 *
 * A buffer with neither permission flag is user read-write and execute-never;
 * DRM_THAMES_BO_CONTIGUOUS chooses the backing, not the permissions.
 */
enum drm_thames_bo_flags {
	/**
	 * @DRM_THAMES_BO_READ_ONLY: Mapped user read-only in the Context.  For
	 * the params, the coefficients and the constants, so that a Kernel
	 * cannot alter the inputs of a Job's next run.
	 */
	DRM_THAMES_BO_READ_ONLY = 1 << 0,

	/**
	 * @DRM_THAMES_BO_EXECUTABLE: Mapped user read-execute and not
	 * writable.  Required of a Job's program.
	 */
	DRM_THAMES_BO_EXECUTABLE = 1 << 1,

	/**
	 * @DRM_THAMES_BO_CONTIGUOUS: Backed by one physically contiguous
	 * allocation, so that a transfer of a Job can name it.  For the buffers
	 * a DRU transfer reads or writes; any other buffer is backed page by
	 * page.  Its CPU mapping is write-combined, so reads through it are
	 * slow.
	 */
	DRM_THAMES_BO_CONTIGUOUS = 1 << 2,
};

/**
 * struct drm_thames_bo_create - Arguments passed to DRM_IOCTL_THAMES_BO_CREATE.
 *
 * Returns a handle and no address; the buffer is bound in no Context until
 * DRM_IOCTL_THAMES_BO_BIND.
 */
struct drm_thames_bo_create {
	/**
	 * @size: Requested size for the object
	 *
	 * The (page-aligned) allocated size for the object will be returned.
	 */
	__u64 size;

	/**
	 * @handle: MBZ on input; returns the object's handle, which is nonzero.
	 */
	__u32 handle;

	/** @flags: Combination of &enum drm_thames_bo_flags. */
	__u32 flags;
};

/**
 * struct drm_thames_bo_mmap_offset - Arguments passed to DRM_IOCTL_THAMES_BO_MMAP_OFFSET.
 */
struct drm_thames_bo_mmap_offset {
	/** @handle: Handle of the object we want an mmap offset for. */
	__u32 handle;

	/** @pad: MBZ. */
	__u32 pad;

	/** @offset: The fake offset to use for subsequent mmap calls. */
	__u64 offset;
};

/**
 * struct drm_thames_obj_array - An array of versioned objects passed by pointer.
 *
 * The stride is the size of the object userspace was built against, so a
 * structure can grow at its end under a minor bump.  A stride smaller than
 * the kernel's size has the rest read as zero, down to the size the
 * structure had when it entered the uAPI; a smaller stride is refused with
 * -EINVAL.  A larger stride is accepted only if the bytes the kernel does
 * not know are zero, and refused with -E2BIG otherwise.
 */
struct drm_thames_obj_array {
	/** @stride: Size of one element in bytes. */
	__u32 stride;

	/** @count: Number of elements. */
	__u32 count;

	/** @array: User pointer to the first element. */
	__u64 array;
};

/**
 * struct drm_thames_range - A range of the Context's address space.
 */
struct drm_thames_range {
	/** @dsp_va: Start of the range. */
	__u64 dsp_va;

	/** @size: Size of the range in bytes. */
	__u64 size;
};

/**
 * DOC: Bind operation flags
 *
 * - %DRM_THAMES_BIND_OP_UNBIND: Unbind the buffer from the Context instead
 *   of binding it; &drm_thames_bind_op.dsp_va must be 0.
 */
#define DRM_THAMES_BIND_OP_UNBIND	(1 << 0)

/**
 * struct drm_thames_bind_op - One operation of DRM_IOCTL_THAMES_BO_BIND
 *
 * A bind maps the whole buffer at @dsp_va in every page table of the file's
 * Context, with the permissions of its creation flags; an unbind removes the
 * mapping.  A buffer is bound at most once in a Context, at one address, over
 * no range another buffer is bound in.  A buffer shared through a dma-buf may
 * be bound in each importing file's Context, each at its own address.
 *
 * Unbinding a buffer a submitted Job still reaches through the MMU is the
 * client's error: the mapping goes at once, and until the Job ends it may
 * fault in the client's own Context as on any other fault, or still reach the
 * buffer's pages, which the kernel driver keeps until no Job of the Context
 * can run.  A Job's transfers keep the buffers they reach, whether bound or
 * not, until the Job is destroyed.  Closing the file's last handle to a bound
 * buffer unbinds it.
 *
 * A bind fails with -EINVAL for a @dsp_va not page-aligned or a buffer not
 * wholly inside &drm_thames_caps.dsp_va_range, -EBUSY for a buffer already
 * bound in the Context and -ENOSPC for a range another buffer is bound in;
 * an unbind of a buffer not bound fails with -EINVAL, and a handle that
 * names no buffer with -ENOENT.
 */
struct drm_thames_bind_op {
	/** @handle: The buffer. */
	__u32 handle;

	/**
	 * @flags: 0 to bind the buffer at @dsp_va,
	 * %DRM_THAMES_BIND_OP_UNBIND to unbind it.
	 */
	__u32 flags;

	/**
	 * @dsp_va: Where the buffer is bound in the DSP's address space,
	 * page-aligned, the buffer wholly inside
	 * &drm_thames_caps.dsp_va_range; 0 for an unbind.
	 *
	 * The address the core's MMU translates through the Context's page
	 * table, the same on every core.  It is the number userspace embeds
	 * in params and Kernel code.  It is neither the bus address the page
	 * table entries hold nor the CPU address mmap returns.
	 */
	__u64 dsp_va;
};

/**
 * struct drm_thames_bo_bind - Arguments passed to DRM_IOCTL_THAMES_BO_BIND
 *
 * The operations are applied in order and each is done when the call
 * returns.  The call stops at the first operation that fails and returns its
 * error; the operations before it hold, and @ops.count is set to their
 * number.
 */
struct drm_thames_bo_bind {
	/** @flags: MBZ. */
	__u32 flags;

	/** @pad: MBZ. */
	__u32 pad;

	/** @ops: Array of &struct drm_thames_bind_op, applied in order. */
	struct drm_thames_obj_array ops;
};

/**
 * enum drm_thames_dev_query_type - Query type
 *
 * Place new types at the end, don't re-order, don't remove or replace.
 */
enum drm_thames_dev_query_type {
	/** @DRM_THAMES_DEV_QUERY_CAPS: The capability query, &drm_thames_caps. */
	DRM_THAMES_DEV_QUERY_CAPS = 0,

};

/**
 * enum drm_thames_hardware_id - The hardware and firmware a core runs
 *
 * The key to the sizes, addresses and DRU limits the capability query does not
 * carry.  They are fixed for an id: a firmware that changes them gets a new id.
 */
enum drm_thames_hardware_id {
	/** @DRM_THAMES_HW_J722S_C7524: The C7524 cores of the J722S. */
	DRM_THAMES_HW_J722S_C7524 = 1,
};

/**
 * struct drm_thames_caps - The capability query
 */
struct drm_thames_caps {
	/**
	 * @hardware_id: The SoC and core the firmware was built for, one of
	 * &enum drm_thames_hardware_id; the key to the facts of the hardware
	 * the query does not carry.
	 */
	__u32 hardware_id;

	/**
	 * @max_transfers: The most transfers one Job may carry; 0 when the
	 * kernel driver accepts no transfers.
	 */
	__u32 max_transfers;

	/**
	 * @transfer_types: The transfer record types the kernel driver accepts,
	 * bit n for type n; 0 when it accepts none.
	 */
	__u32 transfer_types;

	/** @pad: Zero. */
	__u32 pad;

	/**
	 * @dsp_va_range: The span of the Context's address space the client
	 * binds its buffers in with DRM_IOCTL_THAMES_BO_BIND.  @user_region is
	 * above it.
	 */
	struct drm_thames_range dsp_va_range;

	/**
	 * @user_region: Where the kernel driver maps the Context's user stack
	 * and save area, outside @dsp_va_range.
	 */
	struct drm_thames_range user_region;
};

/**
 * struct drm_thames_dev_query - Arguments passed to DRM_IOCTL_THAMES_DEV_QUERY
 */
struct drm_thames_dev_query {
	/** @type: One of &enum drm_thames_dev_query_type. */
	__u32 type;

	/**
	 * @size: Size of the structure at @pointer.
	 *
	 * With @pointer NULL the driver writes the structure's size here and
	 * copies nothing.  Otherwise it copies min(@size, its own size) bytes
	 * and writes the count copied.
	 */
	__u32 size;

	/** @pointer: User pointer to the query type's structure. */
	__u64 pointer;
};

/*
 * Starts a new transfer group.  The transfers are cut into groups, in array
 * order: the first group starts at the first transfer, each later group at a
 * transfer carrying this flag, and a Job without the flag is one group.  The
 * firmware submits the first group before it enters the Kernel, and each
 * later group, whole, when the Kernel asks for it with system call 2.  The
 * flag on the first transfer, or a group holding more transfers on one
 * channel than the channel queue depth of &drm_thames_caps.hardware_id, is
 * refused with -EINVAL.
 */
#define DRM_THAMES_TRANSFER_GROUP	(1 << 0)

/**
 * struct drm_thames_transfer - One DRU transfer of a Job
 *
 * @words is a K3 DMA transfer record as the DRU takes it (SPRUIL1D 10.4.3.3,
 * Table 10-63 for type 15), with its source and destination address fields
 * holding a dsp_va of the Context.  &drm_thames_caps.transfer_types names
 * the record types the kernel accepts; type 8, the 4D block move, is the
 * only one.  A type 8 record walks both sides with the same counts, each
 * with its own strides; words 14 and 15 are reserved in it and must be
 * zero.
 *
 * The kernel computes the byte footprint of each side from the counts and
 * strides, and refuses with -EINVAL any type, flag or mode whose footprint
 * it cannot bound: a trigger other than global trigger 0, a nonzero format
 * word, a zero count, and the indirect-address flags, which would let a
 * record fetch addresses the kernel never checked.  A Kernel raises global
 * trigger 0 and polls its channels through the DRU's real-time page, which
 * every Context maps user read-write at the address the hardware fixes and
 * which reaches the channels of the core the Job runs on.  The record's own
 * flags say which loop level the trigger advances; a record with no
 * trigger runs to completion once submitted.
 *
 * A side addresses either a span of one buffer bound in the Context, or a
 * span of the L2 main or auxiliary aperture at the addresses the hardware
 * fixes, which reaches the L2 of the core the Job runs on.  The buffer must
 * have been created DRM_THAMES_BO_CONTIGUOUS, as the DRU walks physical
 * addresses linearly and only such a buffer is one physical run, and a
 * destination buffer must not have been created DRM_THAMES_BO_READ_ONLY or
 * DRM_THAMES_BO_EXECUTABLE.  A side that breaks either rule, or that is
 * not wholly inside one buffer or aperture, is refused with -EFAULT.
 *
 * The kernel translates both addresses once, at Job creation.  The firmware
 * submits the groups as DRM_THAMES_TRANSFER_GROUP describes, and waits for
 * the channels to drain after the Kernel returns, before the Job's fence
 * signals.  The Job holds a reference on each buffer a transfer resolves
 * to until the Job is destroyed and its last submission has completed.
 */
struct drm_thames_transfer {
	/**
	 * @channel: The DRU channel this transfer queues on, below the DRU
	 * channel count of &drm_thames_caps.hardware_id.
	 */
	__u32 channel;

	/** @flags: DRM_THAMES_TRANSFER_* bits; others MBZ. */
	__u32 flags;

	/** @words: The transfer record, sixteen 32-bit words, flags first. */
	__u32 words[16];
};

/**
 * DRM_IOCTL_THAMES() - Build a thames IOCTL number
 * @__access: Access type. Must be R, W or RW.
 * @__id: One of the DRM_THAMES_xxx id.
 * @__type: Suffix of the type being passed to the IOCTL.
 *
 * Don't use this macro directly, use the DRM_IOCTL_THAMES_xxx
 * values instead.
 *
 * Return: An IOCTL number to be passed to ioctl() from userspace.
 */
#define DRM_IOCTL_THAMES(__access, __id, __type) \
	DRM_IO ## __access(DRM_COMMAND_BASE + DRM_THAMES_ ## __id, \
			   struct drm_thames_ ## __type)

enum {
	DRM_IOCTL_THAMES_BO_CREATE =
		DRM_IOCTL_THAMES(WR, BO_CREATE, bo_create),
	DRM_IOCTL_THAMES_BO_MMAP_OFFSET =
		DRM_IOCTL_THAMES(WR, BO_MMAP_OFFSET, bo_mmap_offset),
	DRM_IOCTL_THAMES_DEV_QUERY =
		DRM_IOCTL_THAMES(WR, DEV_QUERY, dev_query),
	DRM_IOCTL_THAMES_BO_BIND =
		DRM_IOCTL_THAMES(WR, BO_BIND, bo_bind),
};

#if defined(__cplusplus)
}
#endif

#endif /* _THAMES_DRM_H_ */
