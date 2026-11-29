/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright 2026 Texas Instruments Incorporated - https://www.ti.com/ */

#ifndef __THAMES_TRANSFERS_H__
#define __THAMES_TRANSFERS_H__

#include <linux/bits.h>

#include <drm/drm_gem.h>
#include <drm/thames_accel.h>

#include "thames_abi.h"

struct drm_file;
struct thames_core;
struct thames_device;

#define THAMES_TRANSFER_SIDE_DDR	0xff

/*
 * Type 8, the 4D block move (SPRUIL1D 10.4.3.3), the one type whose footprint
 * thames_transfers_build() bounds.
 */
#define THAMES_TRANSFER_TYPES		BIT(8)
#define THAMES_JOB_MAX_TRANSFERS	512

struct thames_transfer {
	u8 channel;
	u8 side[2];
	struct thames_dru_record record;
};

struct thames_transfer_table {
	u32 offset;
	u32 size;
	u32 count;
	u32 group_count;
	struct drm_gem_object **bos;
	u32 bo_count;
	struct thames_transfer *records;
	u16 *group_counts;
	struct list_head node;
};

int thames_transfers_build(struct drm_file *file, const struct drm_thames_obj_array *transfers,
			   struct thames_transfer_table *table);

void thames_transfers_free(struct thames_device *tdev, struct thames_transfer_table *table);

void thames_transfers_rewrite(struct thames_core *core);

#endif
