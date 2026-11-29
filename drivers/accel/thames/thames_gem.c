// SPDX-License-Identifier: GPL-2.0-only
/* Copyright 2026 Texas Instruments Incorporated - https://www.ti.com/ */

#include <linux/bits.h>
#include <linux/dma-mapping.h>
#include <linux/dma-resv.h>
#include <linux/idr.h>
#include <linux/io-pgtable.h>
#include <linux/iommu.h>
#include <linux/minmax.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>

#include <drm/drm_device.h>
#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_timeout.h>
#include <drm/thames_accel.h>

#include "thames_abi.h"
#include "thames_device.h"
#include "thames_drv.h"
#include "thames_gem.h"

/* References the buffer, not the Context, whose destruction removes it. */
struct thames_binding {
	struct thames_gem_object *bo;
	struct thames_file_priv *priv;
	struct drm_mm_node mm;
	struct list_head bo_link;
	struct list_head context_link;
};

static int thames_bo_flags_to_prot(u32 flags)
{
	int prot = IOMMU_READ | IOMMU_CACHE;

	if (!(flags & DRM_THAMES_BO_EXECUTABLE))
		prot |= IOMMU_NOEXEC;
	if (!(flags & (DRM_THAMES_BO_READ_ONLY | DRM_THAMES_BO_EXECUTABLE)))
		prot |= IOMMU_WRITE;

	return prot;
}

static size_t thames_pgsize(u64 addr, size_t size, size_t pgsize_max, size_t *count)
{
	size_t blk_offset = -addr % SZ_2M;

	if (pgsize_max < SZ_2M || blk_offset || size < SZ_2M) {
		*count = min_not_zero(blk_offset, size) / SZ_4K;
		return SZ_4K;
	}

	*count = size / SZ_2M;
	return SZ_2M;
}

static void thames_pgtable_unmap(struct io_pgtable_ops *ops, u64 dsp_va, u64 size,
				 size_t pgsize_max)
{
	u64 offset = 0;

	while (offset < size) {
		size_t pgcount, unmapped;
		size_t pgsize = thames_pgsize(dsp_va + offset, size - offset, pgsize_max,
					      &pgcount);

		unmapped = ops->unmap_pages(ops, dsp_va + offset, pgsize, pgcount, NULL);
		if (WARN_ON(!unmapped))
			break;

		offset += unmapped;
	}
}

static int thames_pgtable_map(struct io_pgtable_ops *ops, u64 dsp_va, int prot,
			      phys_addr_t paddr, size_t size, size_t pgsize_max)
{
	size_t offset = 0;

	while (offset < size) {
		size_t pgcount, mapped = 0;
		size_t pgsize = thames_pgsize((dsp_va + offset) | (paddr + offset),
					      size - offset, pgsize_max, &pgcount);
		int ret = ops->map_pages(ops, dsp_va + offset, paddr + offset, pgsize, pgcount,
					 prot, GFP_KERNEL, &mapped);

		if (!ret && !mapped)
			ret = -ENOMEM;
		if (ret) {
			thames_pgtable_unmap(ops, dsp_va, offset, pgsize_max);
			return ret;
		}

		offset += mapped;
	}

	return 0;
}

/*
 * The device has no IOMMU, so a DMA address is the physical address a page
 * table entry holds.
 */
static int thames_context_map(struct thames_file_priv *priv, u64 dsp_va, int prot,
			      phys_addr_t paddr, size_t size)
{
	unsigned int c;
	int ret;

	for (c = 0; c < priv->tdev->num_cores; c++) {
		ret = thames_pgtable_map(priv->pgtbl_ops[c], dsp_va, prot, paddr, size,
					 SZ_4K);
		if (ret) {
			while (c--)
				thames_pgtable_unmap(priv->pgtbl_ops[c], dsp_va, size, SZ_4K);
			return ret;
		}
	}

	return 0;
}

static void thames_context_unmap(struct thames_file_priv *priv, u64 dsp_va, u64 size)
{
	unsigned int c;

	for (c = 0; c < priv->tdev->num_cores; c++)
		thames_pgtable_unmap(priv->pgtbl_ops[c], dsp_va, size, SZ_4K);
}

struct thames_gem_object *thames_context_find_bo(struct thames_file_priv *priv, u64 start,
						 u64 end, u64 *offset)
{
	struct thames_binding *binding;
	struct thames_gem_object *bo;
	struct drm_mm_node *node;
	unsigned int i;

	guard(mutex)(&priv->mm_lock);

	node = __drm_mm_interval_first(&priv->mm, start, start);
	if (node == &priv->mm.head_node || node == &priv->first_page ||
	    node == &priv->user_region)
		return NULL;

	for (i = 0; i < THAMES_NUM_WINDOWS; i++) {
		if (node == &priv->window_nodes[i])
			return NULL;
	}

	binding = container_of(node, struct thames_binding, mm);
	bo = binding->bo;
	if (end > node->start + bo->base.base.size)
		return NULL;

	drm_gem_object_get(&bo->base.base);

	*offset = start - node->start;

	return bo;
}

static struct thames_binding *thames_bo_find_binding(struct thames_gem_object *bo,
						     struct thames_file_priv *priv)
{
	struct thames_binding *binding;

	lockdep_assert_held(&priv->tdev->bindings_lock);

	list_for_each_entry(binding, &bo->bindings, bo_link) {
		if (binding->priv == priv)
			return binding;
	}

	return NULL;
}

u64 thames_bo_dsp_va(struct thames_gem_object *bo, struct thames_file_priv *priv)
{
	struct thames_binding *binding;

	guard(mutex)(&priv->tdev->bindings_lock);
	binding = thames_bo_find_binding(bo, priv);

	return binding ? binding->mm.start : 0;
}

/* Cyclic, so a freed ASID is not handed out again at once. */
static int thames_asid_alloc(struct thames_device *tdev)
{
	u32 max = BIT(tdev->caps.asid_bits) - 1;
	int asid = -ENOSPC;

	guard(mutex)(&tdev->asid_lock);

	if (tdev->asid_next <= max)
		asid = ida_alloc_range(&tdev->asid_ida, tdev->asid_next, max, GFP_KERNEL);
	if (asid == -ENOSPC)
		asid = ida_alloc_range(&tdev->asid_ida, 1, max, GFP_KERNEL);
	if (asid < 0)
		return asid;

	tdev->asid_next = asid + 1;

	return asid;
}

/*
 * io-pgtable-arm writes MAIR attribute indexes into the page table entries:
 * 0 non-cacheable, 1 cacheable, 2 device.  The firmware programs its own MAIR
 * with the same indexes, its cacheable attribute 0x7d where io-pgtable-arm's is
 * 0xff.  The check against this word catches an io-pgtable-arm that moves an
 * index.
 */
#define THAMES_PGTABLE_MAIR_LOW	0xf404ff44u

static void thames_context_pgtable_fini(struct thames_file_priv *priv)
{
	unsigned int c;

	for (c = 0; c < THAMES_MAX_CORES; c++) {
		if (priv->pgtbl_ops[c])
			free_io_pgtable_ops(priv->pgtbl_ops[c]);
		priv->pgtbl_ops[c] = NULL;
	}
}

/*
 * Also for offline cores, so a core that attaches later finds a page table for
 * every Context already open.
 */
static int thames_context_pgtable_init(struct thames_file_priv *priv)
{
	struct thames_device *tdev = priv->tdev;
	unsigned int c;

	for (c = 0; c < tdev->num_cores; c++) {
		struct io_pgtable_cfg cfg = {
			.pgsize_bitmap = SZ_4K | SZ_2M,
			.ias = 48,
			.oas = 40,
			.coherent_walk = false,
			.iommu_dev = tdev->ddev.dev,
		};
		struct io_pgtable *iop;

		priv->pgtbl_ops[c] = alloc_io_pgtable_ops(ARM_64_LPAE_S1, &cfg, priv);
		if (!priv->pgtbl_ops[c])
			return -ENOMEM;

		iop = io_pgtable_ops_to_pgtable(priv->pgtbl_ops[c]);
		if (WARN_ON((iop->cfg.arm_lpae_s1_cfg.mair & 0xffffffffU) !=
			    THAMES_PGTABLE_MAIR_LOW))
			return -EINVAL;

		priv->page_table_base[c] = iop->cfg.arm_lpae_s1_cfg.ttbr;
	}

	return 0;
}

static struct thames_context_entry *thames_context_entry(struct thames_core *core,
							 struct thames_file_priv *priv)
{
	return &core->ipc->context_table[priv->context_id];
}

/*
 * Every core set up, offline ones included: a core taken offline after a
 * timeout may still run the Jobs on its Ring, which read these entries.
 */
#define for_each_core(tdev, core) \
	for ((core) = (tdev)->cores; (core) < (tdev)->cores + (tdev)->num_cores; (core)++)

static int thames_context_map_core_regions(struct thames_file_priv *priv)
{
	struct thames_device *tdev = priv->tdev;
	unsigned int c, i;
	int ret;

	for (c = 0; c < tdev->num_cores; c++) {
		const struct thames_core *core = &tdev->cores[c];

		for (i = 0; i < THAMES_NUM_WINDOWS; i++) {
			const struct resource *window = thames_core_window(core, i);
			int prot = IOMMU_READ | IOMMU_WRITE | IOMMU_NOEXEC;
			phys_addr_t paddr = window->start;
			u64 size = resource_size(window);

			if (i == THAMES_WINDOW_DRU) {
				prot |= IOMMU_MMIO;
				paddr += (u64)core->dru_kernel_channel_first *
					 tdev->caps.dru_channel_stride;
				size = tdev->caps.window_sizes[THAMES_WINDOW_DRU];
			} else {
				prot |= IOMMU_CACHE;
			}

			ret = thames_pgtable_map(priv->pgtbl_ops[c], thames_window_va(tdev, i),
						 prot, paddr, size, SZ_2M);
			if (ret)
				return ret;
		}
	}

	return 0;
}

static const struct drm_gem_object_funcs thames_gem_funcs;
static const struct drm_gem_object_funcs thames_gem_shmem_funcs;

struct drm_gem_object *thames_gem_create_object(struct drm_device *ddev, size_t size)
{
	struct thames_gem_object *bo;

	bo = kzalloc_obj(*bo, GFP_KERNEL);
	if (!bo)
		return ERR_PTR(-ENOMEM);

	INIT_LIST_HEAD(&bo->bindings);
	bo->base.base.funcs = &thames_gem_funcs;

	return &bo->base.base;
}

/*
 * The DSP reaches these pages only through the page tables, never by a DRU
 * transfer.
 */
static struct thames_gem_object *thames_gem_create_shmem(struct drm_device *ddev, size_t size)
{
	struct thames_gem_object *bo;
	struct sg_table *sgt;
	int ret;

	bo = kzalloc_obj(*bo, GFP_KERNEL);
	if (!bo)
		return ERR_PTR(-ENOMEM);

	INIT_LIST_HEAD(&bo->bindings);
	bo->shmem.base.funcs = &thames_gem_shmem_funcs;

	ret = drm_gem_shmem_init(ddev, &bo->shmem, PAGE_ALIGN(size));
	if (ret) {
		kfree(bo);
		return ERR_PTR(ret);
	}

	sgt = drm_gem_shmem_get_pages_sgt(&bo->shmem);
	if (IS_ERR(sgt)) {
		drm_gem_object_put(&bo->shmem.base);
		return ERR_CAST(sgt);
	}

	return bo;
}

static struct drm_gem_dma_object *thames_context_alloc_user_pages(struct thames_file_priv *priv,
								  u64 dsp_va, size_t size)
{
	int prot = IOMMU_READ | IOMMU_WRITE | IOMMU_NOEXEC | IOMMU_CACHE;
	struct drm_gem_dma_object *dma_obj;
	int ret;

	dma_obj = drm_gem_dma_create(&priv->tdev->ddev, size);
	if (IS_ERR(dma_obj))
		return dma_obj;

	ret = thames_context_map(priv, dsp_va, prot, dma_obj->dma_addr, dma_obj->base.size);
	if (ret) {
		drm_gem_object_put(&dma_obj->base);
		return ERR_PTR(ret);
	}

	return dma_obj;
}

static int thames_context_map_user_pages(struct thames_file_priv *priv)
{
	struct drm_gem_dma_object *dma_obj;

	dma_obj = thames_context_alloc_user_pages(priv, THAMES_USER_STACK_BASE,
						  THAMES_USER_STACK_SIZE);
	if (IS_ERR(dma_obj))
		return PTR_ERR(dma_obj);
	priv->user_stack = dma_obj;

	dma_obj = thames_context_alloc_user_pages(priv, THAMES_USER_SAVE_AREA_BASE,
						  THAMES_USER_SAVE_AREA_SIZE);
	if (IS_ERR(dma_obj))
		return PTR_ERR(dma_obj);
	priv->save_area = dma_obj;

	return 0;
}

/* Only after the page tables are freed, so none maps a page given back. */
static void thames_context_free_user_pages(struct thames_file_priv *priv)
{
	if (priv->save_area)
		drm_gem_object_put(&priv->save_area->base);
	if (priv->user_stack)
		drm_gem_object_put(&priv->user_stack->base);
	priv->save_area = NULL;
	priv->user_stack = NULL;
}

/* Every core's entry: a removed mapping may still sit in either core's TLB. */
static void thames_context_bump_generation(struct thames_file_priv *priv)
{
	u64 generation = atomic64_inc_return(&priv->tdev->mapping_generation);
	struct thames_core *core;
	int idx;

	if (!drm_dev_enter(&priv->tdev->ddev, &idx))
		return;

	for_each_core(priv->tdev, core)
		WRITE_ONCE(thames_context_entry(core, priv)->mapping_generation, generation);
	/* Order the generation before the next submission. */
	wmb();

	drm_dev_exit(idx);
}

static void thames_context_write_entry(struct thames_file_priv *priv)
{
	struct thames_core *core;

	for_each_core(priv->tdev, core) {
		struct thames_context_entry *entry = thames_context_entry(core, priv);

		entry->page_table_base = priv->page_table_base[core->index];
		entry->asid = priv->asid;
	}
	thames_context_bump_generation(priv);
}

/*
 * A new generation, so the restarted firmware invalidates its TLB whatever it
 * remembers.
 */
void thames_context_rewrite_entries(struct thames_core *core)
{
	struct thames_device *tdev = core->tdev;
	struct thames_file_priv *priv;

	guard(mutex)(&tdev->contexts_lock);

	list_for_each_entry(priv, &tdev->contexts, context_node) {
		struct thames_context_entry *entry = thames_context_entry(core, priv);

		entry->page_table_base = priv->page_table_base[core->index];
		entry->asid = priv->asid;
		thames_context_bump_generation(priv);
	}
}

/* Offline cores too: their entry would otherwise name a freed page table. */
static void thames_context_clear_entry(struct thames_file_priv *priv)
{
	struct thames_core *core;
	int idx;

	if (!drm_dev_enter(&priv->tdev->ddev, &idx))
		return;

	for_each_core(priv->tdev, core)
		memset(thames_context_entry(core, priv), 0, sizeof(struct thames_context_entry));
	/* Order the cleared entry before the id is freed. */
	wmb();

	drm_dev_exit(idx);
}

#define THAMES_DSP_VA_SIZE (1ULL << 47)

static int thames_context_reserve(struct thames_file_priv *priv, struct drm_mm_node *node,
				  u64 start, u64 size)
{
	node->start = start;
	node->size = size;

	return drm_mm_reserve_node(&priv->mm, node);
}

void thames_context_va_fini(struct thames_file_priv *priv)
{
	unsigned int i;

	for (i = 0; i < THAMES_NUM_WINDOWS; i++) {
		if (drm_mm_node_allocated(&priv->window_nodes[i]))
			drm_mm_remove_node(&priv->window_nodes[i]);
	}
	if (drm_mm_node_allocated(&priv->user_region))
		drm_mm_remove_node(&priv->user_region);
	if (drm_mm_node_allocated(&priv->first_page))
		drm_mm_remove_node(&priv->first_page);

	drm_mm_takedown(&priv->mm);
}

static int thames_context_va_init(struct thames_file_priv *priv)
{
	struct thames_device *tdev = priv->tdev;
	unsigned int i;
	int ret;

	drm_mm_init(&priv->mm, 0, THAMES_DSP_VA_SIZE);

	ret = thames_context_reserve(priv, &priv->first_page, 0, PAGE_SIZE);
	if (ret)
		goto err_fini;

	ret = thames_context_reserve(priv, &priv->user_region, THAMES_USER_REGION_BASE,
				     THAMES_USER_REGION_SIZE);
	if (ret)
		goto err_fini;

	for (i = 0; i < THAMES_NUM_WINDOWS; i++) {
		ret = thames_context_reserve(priv, &priv->window_nodes[i],
					     thames_window_va(tdev, i),
					     resource_size(thames_core_window(&tdev->cores[0], i)));
		if (ret)
			goto err_fini;
	}

	return 0;

err_fini:
	thames_context_va_fini(priv);
	return ret;
}

int thames_context_create(struct thames_file_priv *priv)
{
	struct thames_device *tdev = priv->tdev;
	int ret, asid;

	ret = ida_alloc_range(&tdev->ctx_ida, 1, THAMES_MAX_CONTEXTS - 1, GFP_KERNEL);
	if (ret < 0)
		return ret;

	priv->context_id = ret;
	priv->context_serial = atomic64_inc_return(&tdev->last_context_serial);
	INIT_LIST_HEAD(&priv->bindings);
	INIT_LIST_HEAD(&priv->retired);
	spin_lock_init(&priv->retire_lock);

	ret = thames_context_va_init(priv);
	if (ret)
		goto err_free_id;

	ret = thames_context_pgtable_init(priv);
	if (ret)
		goto err_free_pgtable;

	ret = thames_context_map_core_regions(priv);
	if (ret)
		goto err_free_pgtable;

	ret = thames_context_map_user_pages(priv);
	if (ret)
		goto err_free_pgtable;

	asid = thames_asid_alloc(tdev);
	if (asid < 0) {
		ret = asid;
		goto err_free_pgtable;
	}
	priv->asid = asid;
	dev_dbg(tdev->ddev.dev, "Context %u: ASID %d\n", priv->context_id, asid);

	thames_context_write_entry(priv);

	scoped_guard(mutex, &tdev->contexts_lock)
		list_add_tail(&priv->context_node, &tdev->contexts);

	return 0;

err_free_pgtable:
	thames_context_pgtable_fini(priv);
	thames_context_free_user_pages(priv);
	thames_context_va_fini(priv);
err_free_id:
	ida_free(&tdev->ctx_ida, priv->context_id);
	return ret;
}

/*
 * Unmaps the binding and moves it to the Context's retired list while the
 * Context has a Job, or else to @put, whose buffer references the caller drops
 * after releasing bindings_lock.
 */
static void thames_binding_remove(struct thames_binding *binding, struct list_head *put)
{
	struct thames_file_priv *priv = binding->priv;

	lockdep_assert_held(&priv->tdev->bindings_lock);

	thames_context_unmap(priv, binding->mm.start, binding->mm.size);
	thames_context_bump_generation(priv);

	scoped_guard(mutex, &priv->mm_lock)
		drm_mm_remove_node(&binding->mm);

	list_del(&binding->bo_link);

	/*
	 * After the new generation, so the firmware invalidates the TLB before
	 * any Job counted from here on.
	 */
	scoped_guard(spinlock, &priv->retire_lock)
		list_move_tail(&binding->context_link, priv->job_count ? &priv->retired : put);
}

static void thames_bindings_put(struct list_head *put)
{
	struct thames_binding *binding, *tmp;

	list_for_each_entry_safe(binding, tmp, put, context_link) {
		drm_gem_object_put(&binding->bo->base.base);
		kfree(binding);
	}
}

void thames_context_add_job(struct thames_file_priv *priv)
{
	guard(spinlock)(&priv->retire_lock);
	priv->job_count++;
}

void thames_context_remove_job(struct thames_file_priv *priv)
{
	LIST_HEAD(put);

	scoped_guard(spinlock, &priv->retire_lock) {
		if (!--priv->job_count)
			list_splice_init(&priv->retired, &put);
	}

	thames_bindings_put(&put);
}

void thames_context_destroy(struct thames_file_priv *priv)
{
	struct thames_device *tdev = priv->tdev;
	struct thames_binding *binding, *tmp;
	LIST_HEAD(put);

	/*
	 * Each submitted Job holds a reference on the Context until the Job is
	 * cleaned up, so no Job can run on the mappings removed here.
	 */
	scoped_guard(mutex, &tdev->bindings_lock) {
		list_for_each_entry_safe(binding, tmp, &priv->bindings, context_link)
			thames_binding_remove(binding, &put);
	}

	scoped_guard(mutex, &tdev->contexts_lock)
		list_del(&priv->context_node);

	thames_context_clear_entry(priv);

	thames_context_pgtable_fini(priv);
	thames_context_free_user_pages(priv);
	thames_bindings_put(&put);
	ida_free(&tdev->asid_ida, priv->asid);
	ida_free(&tdev->ctx_ida, priv->context_id);

	dev_dbg(tdev->ddev.dev, "Context %u: destroyed, ASID %u back in the pool\n",
		priv->context_id, priv->asid);
}

static int thames_context_map_sgt(struct thames_file_priv *priv, u64 dsp_va, int prot,
				  struct sg_table *sgt)
{
	struct scatterlist *sg;
	u64 offset = 0;
	unsigned int i;
	int ret;

	for_each_sgtable_dma_sg(sgt, sg, i) {
		ret = thames_context_map(priv, dsp_va + offset, prot, sg_dma_address(sg),
					 sg_dma_len(sg));
		if (ret) {
			thames_context_unmap(priv, dsp_va, offset);
			return ret;
		}

		offset += sg_dma_len(sg);
	}

	return 0;
}

static int thames_bo_bind(struct thames_file_priv *priv, struct thames_gem_object *bo,
			  u64 dsp_va)
{
	size_t size = bo->base.base.size;
	int prot = thames_bo_flags_to_prot(bo->flags);
	struct thames_binding *binding;
	int ret;

	if (!IS_ALIGNED(dsp_va, PAGE_SIZE))
		return -EINVAL;

	if (dsp_va < THAMES_BIND_VA_START || dsp_va > THAMES_BIND_VA_END ||
	    size > THAMES_BIND_VA_END - dsp_va)
		return -EINVAL;

	binding = kzalloc_obj(*binding);
	if (!binding)
		return -ENOMEM;

	binding->bo = bo;
	binding->priv = priv;
	binding->mm.start = dsp_va;
	binding->mm.size = size;

	mutex_lock(&priv->tdev->bindings_lock);

	if (thames_bo_find_binding(bo, priv)) {
		ret = -EBUSY;
		goto err_unlock;
	}

	scoped_guard(mutex, &priv->mm_lock)
		ret = drm_mm_reserve_node(&priv->mm, &binding->mm);
	if (ret)
		goto err_unlock;

	if (bo->flags & DRM_THAMES_BO_CONTIGUOUS)
		ret = thames_context_map(priv, dsp_va, prot, bo->base.dma_addr, size);
	else
		ret = thames_context_map_sgt(priv, dsp_va, prot, bo->shmem.sgt);
	if (ret) {
		scoped_guard(mutex, &priv->mm_lock)
			drm_mm_remove_node(&binding->mm);
		goto err_unlock;
	}

	drm_gem_object_get(&bo->base.base);
	list_add_tail(&binding->bo_link, &bo->bindings);
	list_add_tail(&binding->context_link, &priv->bindings);
	mutex_unlock(&priv->tdev->bindings_lock);

	return 0;

err_unlock:
	mutex_unlock(&priv->tdev->bindings_lock);
	kfree(binding);
	return ret;
}

static int thames_bo_unbind(struct thames_file_priv *priv, struct thames_gem_object *bo)
{
	struct thames_binding *binding;
	LIST_HEAD(put);
	int ret = 0;

	mutex_lock(&priv->tdev->bindings_lock);

	binding = thames_bo_find_binding(bo, priv);
	if (binding)
		thames_binding_remove(binding, &put);
	else
		ret = -EINVAL;

	mutex_unlock(&priv->tdev->bindings_lock);

	thames_bindings_put(&put);

	return ret;
}

/*
 * Whether @file holds another handle to @obj, so that closing one handle of
 * several keeps the binding.  A handle being deleted is already out of the
 * file's table when this runs; at file close every handle is still in it, so a
 * buffer with more than one handle, in any file, keeps its binding until the
 * Context is destroyed.
 */
static bool thames_file_has_other_handle(struct drm_file *file, struct drm_gem_object *obj)
{
	struct drm_gem_object *iter;
	int id;

	if (READ_ONCE(obj->handle_count) == 1)
		return false;

	guard(spinlock)(&file->table_lock);
	idr_for_each_entry(&file->object_idr, iter, id) {
		if (iter == obj)
			return true;
	}

	return false;
}

static void thames_gem_close(struct drm_gem_object *obj, struct drm_file *file)
{
	struct thames_file_priv *priv = file->driver_priv;
	struct thames_binding *binding;
	LIST_HEAD(put);

	if (thames_file_has_other_handle(file, obj))
		return;

	scoped_guard(mutex, &priv->tdev->bindings_lock) {
		binding = thames_bo_find_binding(to_thames_bo(obj), priv);
		if (binding)
			thames_binding_remove(binding, &put);
	}

	thames_bindings_put(&put);
}

static void thames_gem_bo_free(struct drm_gem_object *obj)
{
	drm_gem_dma_free(to_drm_gem_dma_obj(obj));
}

static void thames_gem_shmem_bo_free(struct drm_gem_object *obj)
{
	struct thames_gem_object *bo = to_thames_bo(obj);

	drm_gem_free_mmap_offset(obj);
	drm_gem_shmem_free(&bo->shmem);
}

/*
 * Every page installed now, dirty and writable: they are pinned for the
 * object's life, and the helper would take two faults on each.
 */
static int thames_gem_shmem_mmap(struct drm_gem_object *obj, struct vm_area_struct *vma)
{
	struct thames_gem_object *bo = to_thames_bo(obj);
	unsigned long addr = vma->vm_start;
	struct scatterlist *sg;
	pgprot_t prot;
	unsigned int i;
	int ret;

	if (vma_is_cow_mapping(vma))
		return -EINVAL;

	vm_flags_set(vma, VM_PFNMAP | VM_DONTEXPAND | VM_DONTDUMP);

	prot = vm_get_page_prot(vma->vm_flags);
	if (vma->vm_flags & VM_WRITE)
		prot = pte_pgprot(pte_mkdirty(pte_mkwrite_novma(pfn_pte(0, prot))));
	vma->vm_page_prot = prot;

	for_each_sgtable_sg(bo->shmem.sgt, sg, i) {
		unsigned long len = min_t(unsigned long, sg->length, vma->vm_end - addr);

		ret = remap_pfn_range(vma, addr, page_to_pfn(sg_page(sg)), len, prot);
		if (ret)
			return ret;

		addr += len;
		if (addr == vma->vm_end)
			break;
	}

	return 0;
}

/* Only the GEM reference: the pages are pinned for the object's life. */
static const struct vm_operations_struct thames_gem_shmem_vm_ops = {
	.open = drm_gem_vm_open,
	.close = drm_gem_vm_close,
};

static const struct drm_gem_object_funcs thames_gem_funcs = {
	.free = thames_gem_bo_free,
	.close = thames_gem_close,
	.print_info = drm_gem_dma_object_print_info,
	.get_sg_table = drm_gem_dma_object_get_sg_table,
	.vmap = drm_gem_dma_object_vmap,
	.mmap = drm_gem_dma_object_mmap,
	.vm_ops = &drm_gem_dma_vm_ops,
};

static const struct drm_gem_object_funcs thames_gem_shmem_funcs = {
	.free = thames_gem_shmem_bo_free,
	.close = thames_gem_close,
	.print_info = drm_gem_shmem_object_print_info,
	.pin = drm_gem_shmem_object_pin,
	.unpin = drm_gem_shmem_object_unpin,
	.get_sg_table = drm_gem_shmem_object_get_sg_table,
	.vmap = drm_gem_shmem_object_vmap,
	.vunmap = drm_gem_shmem_object_vunmap,
	.mmap = thames_gem_shmem_mmap,
	.vm_ops = &thames_gem_shmem_vm_ops,
};

int thames_ioctl_bo_create(struct drm_device *ddev, void *data, struct drm_file *file)
{
	struct drm_thames_bo_create *args = data;
	struct thames_gem_object *bo;
	struct drm_gem_dma_object *mem;
	int ret;

	if (args->handle)
		return -EINVAL;

	if (!args->size)
		return -EINVAL;

	if (args->flags & ~(DRM_THAMES_BO_READ_ONLY | DRM_THAMES_BO_EXECUTABLE |
			    DRM_THAMES_BO_CONTIGUOUS))
		return -EINVAL;

	if (args->flags & DRM_THAMES_BO_CONTIGUOUS) {
		mem = drm_gem_dma_create(ddev, args->size);
		if (IS_ERR(mem)) {
			dev_err_ratelimited(ddev->dev,
					    "Failed to allocate a contiguous buffer of %llu bytes, the CMA pool may be too small (see the cma= kernel parameter)\n",
					    args->size);
			return PTR_ERR(mem);
		}
		bo = to_thames_bo(&mem->base);
	} else {
		bo = thames_gem_create_shmem(ddev, args->size);
		if (IS_ERR(bo))
			return PTR_ERR(bo);
	}

	bo->flags = args->flags;
	/* Once it has a handle, another thread of the client can free it. */
	args->size = bo->base.base.size;

	ret = drm_gem_handle_create(file, &bo->base.base, &args->handle);
	drm_gem_object_put(&bo->base.base);
	if (ret)
		dev_err(ddev->dev, "Failed to create gem handle: %d", ret);

	return ret;
}

static int thames_bind_exec_op(struct drm_file *file, const struct drm_thames_bind_op *op)
{
	struct thames_file_priv *priv = file->driver_priv;
	struct drm_gem_object *obj;
	int ret;

	if (op->flags & ~DRM_THAMES_BIND_OP_UNBIND)
		return -EINVAL;

	if ((op->flags & DRM_THAMES_BIND_OP_UNBIND) && op->dsp_va)
		return -EINVAL;

	obj = drm_gem_object_lookup(file, op->handle);
	if (!obj)
		return -ENOENT;

	if (op->flags & DRM_THAMES_BIND_OP_UNBIND)
		ret = thames_bo_unbind(priv, to_thames_bo(obj));
	else
		ret = thames_bo_bind(priv, to_thames_bo(obj), op->dsp_va);

	drm_gem_object_put(obj);

	return ret;
}

int thames_ioctl_bo_bind(struct drm_device *ddev, void *data, struct drm_file *file)
{
	struct drm_thames_bo_bind *args = data;
	struct drm_thames_bind_op *ops;
	int ret = 0;
	u32 i;

	if (args->flags || args->pad)
		return -EINVAL;

	ops = thames_get_uobj_array(&args->ops, sizeof(*ops), sizeof(*ops));
	if (IS_ERR(ops))
		return PTR_ERR(ops);

	for (i = 0; i < args->ops.count; i++) {
		ret = thames_bind_exec_op(file, &ops[i]);
		if (ret) {
			args->ops.count = i;
			break;
		}
	}

	kvfree(ops);

	return ret;
}

int thames_ioctl_bo_mmap_offset(struct drm_device *ddev, void *data, struct drm_file *file)
{
	struct drm_thames_bo_mmap_offset *args = data;
	struct drm_gem_object *obj;

	if (args->pad)
		return -EINVAL;

	obj = drm_gem_object_lookup(file, args->handle);
	if (!obj)
		return -ENOENT;

	args->offset = drm_vma_node_offset_addr(&obj->vma_node);
	drm_gem_object_put(obj);

	return 0;
}

int thames_ioctl_bo_prep(struct drm_device *ddev, void *data, struct drm_file *file)
{
	struct drm_thames_bo_prep *args = data;
	struct thames_gem_object *bo;
	struct drm_gem_object *gem_obj;
	unsigned long timeout = drm_timeout_abs_to_jiffies(args->timeout_ns);
	long ret = 0;

	if (args->reserved != 0)
		return -EINVAL;

	gem_obj = drm_gem_object_lookup(file, args->handle);
	if (!gem_obj)
		return -ENOENT;

	ret = dma_resv_wait_timeout(gem_obj->resv, DMA_RESV_USAGE_READ, true, timeout);
	if (ret == 0)
		ret = timeout ? -ETIMEDOUT : -EBUSY;
	else if (ret > 0)
		ret = 0;
	if (ret)
		goto out_put;

	bo = to_thames_bo(gem_obj);
	if (!(bo->flags & DRM_THAMES_BO_CONTIGUOUS))
		dma_sync_sgtable_for_cpu(ddev->dev, bo->shmem.sgt, DMA_BIDIRECTIONAL);
	/* Order the cache maintenance before the CPU reads. */
	mb();

out_put:
	drm_gem_object_put(gem_obj);

	return ret;
}

int thames_ioctl_bo_fini(struct drm_device *ddev, void *data, struct drm_file *file)
{
	struct drm_thames_bo_fini *args = data;
	struct thames_gem_object *bo;
	struct drm_gem_object *gem_obj;

	if (args->reserved != 0)
		return -EINVAL;

	gem_obj = drm_gem_object_lookup(file, args->handle);
	if (!gem_obj)
		return -ENOENT;

	bo = to_thames_bo(gem_obj);
	if (!(bo->flags & DRM_THAMES_BO_CONTIGUOUS))
		dma_sync_sgtable_for_device(ddev->dev, bo->shmem.sgt, DMA_BIDIRECTIONAL);

	/*
	 * Order the cache maintenance before a later submit hands the buffer to
	 * the DSP.
	 */
	mb();

	drm_gem_object_put(gem_obj);

	return 0;
}
