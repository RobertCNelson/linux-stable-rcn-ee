/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/* Copyright (C) 2026 Texas Instruments Incorporated - https://www.ti.com/ */
#ifndef __THAMES_ABI_H__
#define __THAMES_ABI_H__

/* Shared with the firmware, whose copy is byte-equal. */
#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/stddef.h>
#include <linux/build_bug.h>
#else
#include <stdint.h>
#include <stddef.h>
typedef uint8_t __u8;
typedef uint16_t __u16;
typedef uint32_t __u32;
typedef uint64_t __u64;
#endif

#ifndef THAMES_ABI_ASSERT
#ifdef __KERNEL__
#define THAMES_ABI_ASSERT(expr, msg) static_assert(expr, msg)
#else
#define THAMES_ABI_ASSERT(expr, msg) _Static_assert(expr, msg)
#endif
#endif

/*
 * The kernel driver refuses a firmware whose major differs; a newer minor on
 * either side is accepted.  A field appended under a minor reads zero from an
 * older firmware, which means "not reported".
 */
#define THAMES_ABI_MAJOR	1
#define THAMES_ABI_MINOR	0
#define THAMES_ABI_PATCH	0

#define THAMES_ABI_VERSION \
	((THAMES_ABI_MAJOR << 24) | (THAMES_ABI_MINOR << 12) | THAMES_ABI_PATCH)

#define THAMES_ABI_VERSION_MAJOR(version)	(((version) >> 24) & 0xff)
#define THAMES_ABI_VERSION_MINOR(version)	(((version) >> 12) & 0xfff)
#define THAMES_ABI_VERSION_PATCH(version)	((version) & 0xfff)

/*
 * No coherence line holds both a field the kernel driver writes and one the
 * firmware writes.
 */
#define THAMES_ABI_LINE_SIZE	128

#define THAMES_RING_DEPTH	64
#define THAMES_MAX_CONTEXTS	64

#define THAMES_USER_REGION_BASE		0x10000000000ull
#define THAMES_USER_REGION_SIZE		0x200000ull
/*
 * The save area sits on an 8 KiB boundary: TCSP keeps a nesting count in bits
 * 16:13 and reserves bits 12:0 (SPRUIP0 3.7.49.2, Table 3-76).
 */
#define THAMES_USER_SAVE_AREA_BASE	(THAMES_USER_REGION_BASE + 0x2000ull)
#define THAMES_USER_SAVE_AREA_SIZE	0x2000ull
#define THAMES_USER_STACK_BASE		(THAMES_USER_REGION_BASE + 0x5000ull)
#define THAMES_USER_STACK_SIZE		0x1000ull

/*
 * The uAPI's fault kinds, register indexes and hardware IDs, for the firmware,
 * which cannot include the uAPI header.
 */
#define THAMES_FAULT_KIND_KERNEL	1u
#define THAMES_FAULT_KIND_FIRMWARE	2u
#define THAMES_FAULT_KIND_TIMEOUT	3u

#define THAMES_FAULT_REG_IERR		0
#define THAMES_FAULT_REG_IEAR		1
#define THAMES_FAULT_REG_IESR		2
#define THAMES_FAULT_REG_NRP		3
#define THAMES_FAULT_REG_NTSR		4
#define THAMES_FAULT_REG_SE0_FAR	5
#define THAMES_FAULT_REG_SE0_FSR	6
#define THAMES_FAULT_REG_SE1_FAR	7
#define THAMES_FAULT_REG_SE1_FSR	8
#define THAMES_FAULT_REGISTERS		9

#define THAMES_HW_J722S_C7524		1u

/*
 * Written by the firmware at boot.  Its loop then copies the Ring's challenge
 * into challenge_echo, which tells this boot's handshake from one an earlier
 * firmware left in the IPC memory.
 *
 * @ipc_address: the address the firmware was linked for.
 * @dru_kernel_channel_first: the first of the dru_channel_count channels a
 *	Job's transfers name, all on one page of the DRU's real-time registers;
 *	the firmware's own channels are on another.
 */
struct thames_handshake {
	__u32 abi_version;
	__u32 pad0;
	__u64 ipc_address;
	__u32 dru_channel_count;
	__u32 dru_queue_depth;
	__u32 asid_bits;
	__u32 hardware_id;
	__u32 dru_channel_stride;
	__u32 dru_kernel_channel_first;
	__u32 timestamp_hz;
	__u32 pad1;
	__u64 challenge_echo;
	__u64 dru_capabilities;
	__u32 transfer_table_pool_size;
	__u8 reserved[2 * THAMES_ABI_LINE_SIZE - 68];
};
THAMES_ABI_ASSERT(sizeof(struct thames_handshake) == 2 * THAMES_ABI_LINE_SIZE,
		  "handshake must be two coherence lines");

/*
 * The firmware invalidates the core's TLB before a Job whose entry's
 * mapping_generation differs from the one it last honoured.  The page tables
 * take io-pgtable-arm's attribute indexes for ARM_64_LPAE_S1: 0 non-cacheable,
 * 1 cacheable, 2 device.
 */
struct thames_context_entry {
	__u64 page_table_base;
	__u64 mapping_generation;
	__u32 asid;
	__u8 reserved[THAMES_ABI_LINE_SIZE - 20];
};
THAMES_ABI_ASSERT(sizeof(struct thames_context_entry) == THAMES_ABI_LINE_SIZE,
		  "context entry must be one coherence line");

/*
 * SPRUIL1D 10.4.3.3; physical addresses: the DRU does not translate through
 * the core's MMU.
 */
struct thames_dru_record {
	__u32 words[16];
};
THAMES_ABI_ASSERT(sizeof(struct thames_dru_record) == 64, "a DRU record is 64 bytes");

/*
 * A transfer table holds transfer_count DRU records, then one byte per transfer
 * naming its channel, padded to 8 bytes, then one __u16 per group giving the
 * number of transfers in it, the groups in table order.  A table takes whole
 * coherence lines.
 */
#define THAMES_TRANSFER_TABLE_CHANNELS_OFFSET(transfer_count)	((transfer_count) * 64u)
#define THAMES_TRANSFER_TABLE_GROUPS_OFFSET(transfer_count) \
	((transfer_count) * 64u + (((transfer_count) + 7u) & ~7u))
#define THAMES_TRANSFER_TABLE_SIZE(transfer_count, group_count) \
	((THAMES_TRANSFER_TABLE_GROUPS_OFFSET(transfer_count) + (group_count) * 2u + \
	  THAMES_ABI_LINE_SIZE - 1u) & ~(THAMES_ABI_LINE_SIZE - 1u))

/*
 * @context_serial: a change makes the firmware clear what the last Context left
 *	in the core.
 * @timeout_ms: 0 is no device timeout.
 */
struct thames_ring_host {
	__u32 context_id;
	__u32 transfer_count;
	__u64 seqno;
	__u64 program_dsp_va;
	__u64 params_dsp_va;
	__u64 context_serial;
	__u32 transfer_table_offset;
	__u32 transfer_group_count;
	__u32 timeout_ms;
	__u8 reserved[THAMES_ABI_LINE_SIZE - 52];
};
THAMES_ABI_ASSERT(sizeof(struct thames_ring_host) == THAMES_ABI_LINE_SIZE,
		  "ring host half must be one coherence line");

/*
 * Stamps in ticks of the handshake's timestamp_hz.  kernel_entry_stamp and
 * kernel_exit_stamp are zero when no Kernel ran, and kernel_exit_stamp is set
 * also when the Kernel faulted or timed out.  For an entry the firmware
 * refuses, run_start_stamp and run_end_stamp equal doorbell_seen_stamp.
 */
struct thames_ring_fw {
	__u64 doorbell_seen_stamp;
	__u64 run_start_stamp;
	__u64 run_end_stamp;
	__u64 fence_value;
	__u64 kernel_entry_stamp;
	__u64 kernel_exit_stamp;
	__u8 reserved[THAMES_ABI_LINE_SIZE - 48];
};
THAMES_ABI_ASSERT(sizeof(struct thames_ring_fw) == THAMES_ABI_LINE_SIZE,
		  "ring firmware half must be one coherence line");

struct thames_ring_entry {
	struct thames_ring_host host;
	struct thames_ring_fw fw;
};
THAMES_ABI_ASSERT(sizeof(struct thames_ring_entry) ==
		  sizeof(struct thames_ring_host) + THAMES_ABI_LINE_SIZE, "");

struct thames_ring {
	__u32 tail;
	__u32 pad;
	__u64 challenge;
	__u8 tail_pad[THAMES_ABI_LINE_SIZE - 16];
	__u32 head;
	__u8 head_pad[THAMES_ABI_LINE_SIZE - sizeof(__u32)];
	struct thames_ring_entry entries[THAMES_RING_DEPTH];
};

struct thames_fence {
	__u64 seqno;
	__u8 reserved[THAMES_ABI_LINE_SIZE - 8];
};
THAMES_ABI_ASSERT(sizeof(struct thames_fence) == THAMES_ABI_LINE_SIZE,
		  "fence must be one coherence line");

/* The fence_value of a failed or refused Job; the Fence still advances past it. */
#define THAMES_FENCE_ERROR	(~(__u64)0)

/* @seqno tells a record from one an earlier Job left in the same Ring slot. */
struct thames_fault_record {
	__u32 kind;
	__u32 pad;
	__u64 seqno;
	__u64 registers[THAMES_FAULT_REGISTERS];
	__u8 reserved[THAMES_ABI_LINE_SIZE - 88];
};
THAMES_ABI_ASSERT(sizeof(struct thames_fault_record) == THAMES_ABI_LINE_SIZE,
		  "fault record must be one coherence line");

/*
 * The handshake's transfer_table_pool_size bytes follow the fixed part.  The
 * IPC memory is mapped in no Context, so a Kernel cannot change a transfer
 * record after the kernel driver checked it.
 */
struct thames_ipc {
	struct thames_handshake handshake;
	struct thames_context_entry context_table[THAMES_MAX_CONTEXTS];
	struct thames_ring ring;
	struct thames_fence fence;
	struct thames_fault_record fault_records[THAMES_RING_DEPTH];
	__u8 transfer_table_pool[];
};

#endif /* __THAMES_ABI_H__ */
