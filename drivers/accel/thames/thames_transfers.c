// SPDX-License-Identifier: GPL-2.0-only
/* Copyright 2026 Texas Instruments Incorporated - https://www.ti.com/ */

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/bits.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_file.h>
#include <drm/drm_gem.h>

#include "thames_core.h"
#include "thames_device.h"
#include "thames_drv.h"
#include "thames_gem.h"
#include "thames_transfers.h"

/* SPRUIL1D 10.4.3.3. */
#define TR_FLAGS		0
#define TR_ICNT01		1
#define TR_ADDR_LO		2
#define TR_ADDR_HI		3
#define TR_DIM1			4
#define TR_ICNT23		5
#define TR_DIM2			6
#define TR_DIM3			7
#define TR_FMTFLAGS		8
#define TR_DDIM1		9
#define TR_DADDR_LO		10
#define TR_DADDR_HI		11
#define TR_DDIM2		12
#define TR_DDIM3		13
#define TR_DICNT01		14
#define TR_DICNT23		15

#define TR_FLAGS_TYPE		GENMASK(3, 0)
#define TR_FLAGS_STATIC		BIT(4)
#define TR_FLAGS_TRIGGER0	GENMASK(9, 8)
#define TR_FLAGS_TRIGGER1	GENMASK(13, 12)
#define TR_FLAGS_TRIGGER1_TYPE	GENMASK(15, 14)
#define TR_FLAGS_CFG		GENMASK(31, 24)
#define TR_FLAGS_SUPR_EVT	BIT(26)

#define TR_TRIGGER_NONE		0
#define TR_TRIGGER_GLOBAL0	1

#define THAMES_TRANSFER_VA_LIMIT	BIT_ULL(48)

/*
 * Only global trigger 0 of the record's own channel: any other trigger lets a
 * record wait on another channel's event; indirect addressing would fetch
 * addresses never checked.
 */
static bool thames_transfer_flags_ok(u32 flags)
{
	if (!(THAMES_TRANSFER_TYPES & BIT(FIELD_GET(TR_FLAGS_TYPE, flags))))
		return false;

	if (flags & TR_FLAGS_STATIC)
		return false;

	if (FIELD_GET(TR_FLAGS_TRIGGER0, flags) != TR_TRIGGER_NONE &&
	    FIELD_GET(TR_FLAGS_TRIGGER0, flags) != TR_TRIGGER_GLOBAL0)
		return false;

	if (flags & (TR_FLAGS_TRIGGER1 | TR_FLAGS_TRIGGER1_TYPE))
		return false;

	return !(flags & TR_FLAGS_CFG & ~TR_FLAGS_SUPR_EVT);
}

/* SPRUIL1D 10.4.3.3; the footprint includes the strides' gaps. */
static int thames_transfer_span(u64 base, const u32 icnt[4], const s32 dim[4],
				u64 *start, u64 *end)
{
	s64 lo = 0, hi = icnt[0];
	int i;

	for (i = 0; i < 4; i++)
		if (!icnt[i])
			return -EINVAL;

	for (i = 1; i < 4; i++) {
		s64 reach = (s64)(icnt[i] - 1) * dim[i];

		if (reach < 0)
			lo += reach;
		else
			hi += reach;
	}

	if (base >= THAMES_TRANSFER_VA_LIMIT || (s64)base + lo < 0)
		return -EFAULT;

	*start = base + lo;
	*end = base + hi;
	return 0;
}

static void thames_transfer_hold_bo(struct thames_transfer_table *table,
				    struct thames_gem_object *bo)
{
	struct drm_gem_object *obj = &bo->base.base;
	u32 i;

	for (i = 0; i < table->bo_count; i++) {
		if (table->bos[i] == obj) {
			drm_gem_object_put(obj);
			return;
		}
	}

	table->bos[table->bo_count++] = obj;
}

/*
 * An L2 side is kept as an offset into its aperture and rebased per core when
 * the transfer table is written: the DRU walks physical addresses.
 */
static int thames_transfer_side(struct thames_file_priv *file_priv, u64 start, u64 end, bool dest,
				struct thames_transfer_table *table, u8 *side, u64 *addr)
{
	static const enum thames_window l2[] = { THAMES_WINDOW_L2SRAM, THAMES_WINDOW_L2AUX };
	struct thames_device *tdev = file_priv->tdev;
	struct thames_gem_object *bo;
	unsigned int w;
	u64 offset;

	for (w = 0; w < ARRAY_SIZE(l2); w++) {
		u64 va = thames_window_va(tdev, l2[w]);

		if (start >= va && end <= va + tdev->caps.window_sizes[l2[w]]) {
			*side = l2[w];
			*addr = start - va;
			return 0;
		}
	}

	bo = thames_context_find_bo(file_priv, start, end, &offset);
	if (!bo)
		return -EFAULT;

	thames_transfer_hold_bo(table, bo);

	if (dest && (bo->flags & (DRM_THAMES_BO_READ_ONLY | DRM_THAMES_BO_EXECUTABLE)))
		return -EFAULT;

	/*
	 * The DRU walks physical addresses, so a transfer reaches only a
	 * contiguous buffer, whose DMA address is its physical address as the
	 * device has no IOMMU.
	 */
	if (!(bo->flags & DRM_THAMES_BO_CONTIGUOUS))
		return -EFAULT;

	*side = THAMES_TRANSFER_SIDE_DDR;
	*addr = bo->base.dma_addr + offset;
	return 0;
}

static int thames_transfer_translate(struct thames_file_priv *file_priv,
				     const struct drm_thames_transfer *t,
				     struct thames_transfer_table *table,
				     struct thames_transfer *out)
{
	const u32 *w = t->words;
	u32 icnt[4];
	s32 dim[4] = { 0 }, ddim[4] = { 0 };
	u64 src, dst, start, end, addr;
	int ret;

	/* Words 14 and 15 are reserved in a type 8 record. */
	if (!thames_transfer_flags_ok(w[TR_FLAGS]) || w[TR_FMTFLAGS] || w[TR_DICNT01] ||
	    w[TR_DICNT23])
		return -EINVAL;

	icnt[0] = w[TR_ICNT01] & 0xffff;
	icnt[1] = w[TR_ICNT01] >> 16;
	icnt[2] = w[TR_ICNT23] & 0xffff;
	icnt[3] = w[TR_ICNT23] >> 16;
	dim[1] = w[TR_DIM1];
	dim[2] = w[TR_DIM2];
	dim[3] = w[TR_DIM3];
	src = (u64)w[TR_ADDR_HI] << 32 | w[TR_ADDR_LO];

	ddim[1] = w[TR_DDIM1];
	ddim[2] = w[TR_DDIM2];
	ddim[3] = w[TR_DDIM3];
	dst = (u64)w[TR_DADDR_HI] << 32 | w[TR_DADDR_LO];

	memcpy(out->record.words, w, sizeof(out->record.words));
	out->channel = t->channel;

	ret = thames_transfer_span(src, icnt, dim, &start, &end);
	if (ret)
		return ret;
	ret = thames_transfer_side(file_priv, start, end, false, table, &out->side[0], &addr);
	if (ret)
		return ret;
	addr += src - start;
	out->record.words[TR_ADDR_LO] = lower_32_bits(addr);
	out->record.words[TR_ADDR_HI] = upper_32_bits(addr);

	ret = thames_transfer_span(dst, icnt, ddim, &start, &end);
	if (ret)
		return ret;
	ret = thames_transfer_side(file_priv, start, end, true, table, &out->side[1], &addr);
	if (ret)
		return ret;
	addr += dst - start;
	out->record.words[TR_DADDR_LO] = lower_32_bits(addr);
	out->record.words[TR_DADDR_HI] = upper_32_bits(addr);

	return 0;
}

void thames_transfers_free(struct thames_device *tdev, struct thames_transfer_table *table)
{
	u32 i;

	for (i = 0; i < table->bo_count; i++)
		drm_gem_object_put(table->bos[i]);
	kvfree(table->bos);
	table->bos = NULL;
	table->bo_count = 0;

	if (!table->size)
		return;

	scoped_guard(mutex, &tdev->transfer_table_pool_lock) {
		bitmap_clear(tdev->transfer_table_pool_map, table->offset / THAMES_ABI_LINE_SIZE,
			     table->size / THAMES_ABI_LINE_SIZE);
		list_del(&table->node);
	}

	kvfree(table->records);
	kvfree(table->group_counts);
	table->records = NULL;
	table->group_counts = NULL;
	table->size = 0;
}

/*
 * Written before the Job's handle reaches userspace and never changed while the
 * Job lives.
 */
static void thames_transfers_write_table(struct thames_core *core,
					 const struct thames_transfer_table *table)
{
	static const unsigned int addr_word[2] = { TR_ADDR_LO, TR_DADDR_LO };
	const struct thames_transfer *records = table->records;
	const u16 *group_counts = table->group_counts;
	void *base = core->ipc->transfer_table_pool + table->offset;
	struct thames_dru_record *out = base;
	u8 *channels = base + THAMES_TRANSFER_TABLE_CHANNELS_OFFSET(table->count);
	u32 i, s;

	for (i = 0; i < table->count; i++) {
		struct thames_dru_record record = records[i].record;

		for (s = 0; s < 2; s++) {
			u32 *lo = &record.words[addr_word[s]];
			u64 addr;

			if (records[i].side[s] == THAMES_TRANSFER_SIDE_DDR)
				continue;

			addr = ((u64)lo[1] << 32 | lo[0]) +
			       thames_core_window(core, records[i].side[s])->start;
			lo[0] = lower_32_bits(addr);
			lo[1] = upper_32_bits(addr);
		}

		memcpy(&out[i], &record, sizeof(record));
		channels[i] = records[i].channel;
	}

	memcpy(base + THAMES_TRANSFER_TABLE_GROUPS_OFFSET(table->count), group_counts,
	       table->group_count * sizeof(u16));
}

/* Same offsets, so the Ring entries of the Jobs still queued stay valid. */
void thames_transfers_rewrite(struct thames_core *core)
{
	struct thames_device *tdev = core->tdev;
	struct thames_transfer_table *table;

	guard(mutex)(&tdev->transfer_table_pool_lock);

	list_for_each_entry(table, &tdev->transfer_tables, node)
		thames_transfers_write_table(core, table);
}

static int thames_transfers_alloc_table(struct thames_device *tdev,
					struct thames_transfer_table *table)
{
	const unsigned long lines = tdev->caps.transfer_table_pool_size / THAMES_ABI_LINE_SIZE;
	unsigned long start, nr = table->size / THAMES_ABI_LINE_SIZE;
	u32 i;

	guard(mutex)(&tdev->transfer_table_pool_lock);

	start = bitmap_find_next_zero_area(tdev->transfer_table_pool_map, lines, 0, nr, 0);
	if (start + nr > lines)
		return -ENOSPC;

	bitmap_set(tdev->transfer_table_pool_map, start, nr);
	table->offset = start * THAMES_ABI_LINE_SIZE;

	for (i = 0; i < tdev->num_cores; i++)
		thames_transfers_write_table(&tdev->cores[i], table);

	list_add_tail(&table->node, &tdev->transfer_tables);
	return 0;
}

int thames_transfers_build(struct drm_file *file, const struct drm_thames_obj_array *transfers,
			   struct thames_transfer_table *table)
{
	struct thames_file_priv *file_priv = file->driver_priv;
	struct thames_device *tdev = file_priv->tdev;
	const struct thames_caps *caps = &tdev->caps;
	u16 per_channel[THAMES_MAX_DRU_CHANNELS] = { 0 };
	u16 *group_counts = NULL;
	u16 *group = NULL;
	struct drm_thames_transfer *in;
	struct thames_transfer *out;
	u32 i;
	int ret;

	memset(table, 0, sizeof(*table));

	if (!transfers->count)
		return 0;

	if (transfers->count > THAMES_JOB_MAX_TRANSFERS)
		return -EINVAL;

	in = thames_get_uobj_array(transfers, offsetofend(struct drm_thames_transfer, words),
				   sizeof(*in));
	if (IS_ERR(in))
		return PTR_ERR(in);

	out = kvcalloc(transfers->count, sizeof(*out), GFP_KERNEL);
	group_counts = kvcalloc(transfers->count, sizeof(u16), GFP_KERNEL);
	table->bos = kvcalloc(2 * transfers->count, sizeof(*table->bos), GFP_KERNEL);
	if (!out || !group_counts || !table->bos) {
		ret = -ENOMEM;
		goto err_free;
	}

	for (i = 0; i < transfers->count; i++) {
		if (in[i].flags & DRM_THAMES_TRANSFER_GROUP) {
			if (!group) {
				ret = -EINVAL;
				goto err_free;
			}
			memset(per_channel, 0, sizeof(per_channel));
			group = NULL;
		}

		if ((in[i].flags & ~DRM_THAMES_TRANSFER_GROUP) ||
		    in[i].channel >= caps->dru_channel_count ||
		    ++per_channel[in[i].channel] > caps->dru_queue_depth) {
			ret = -EINVAL;
			goto err_free;
		}

		ret = thames_transfer_translate(file_priv, &in[i], table, &out[i]);
		if (ret)
			goto err_free;

		if (!group)
			group = &group_counts[table->group_count++];
		(*group)++;
	}

	table->count = transfers->count;
	table->size = THAMES_TRANSFER_TABLE_SIZE(table->count, table->group_count);
	table->records = out;
	table->group_counts = group_counts;

	ret = thames_transfers_alloc_table(tdev, table);
	if (ret) {
		table->size = 0;
		goto err_free;
	}

	kvfree(in);
	return 0;

err_free:
	thames_transfers_free(tdev, table);
	memset(table, 0, sizeof(*table));
	kvfree(group_counts);
	kvfree(out);
	kvfree(in);
	return ret;
}
