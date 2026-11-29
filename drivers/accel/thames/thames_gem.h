/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright 2026 Texas Instruments Incorporated - https://www.ti.com/ */

#ifndef __THAMES_GEM_H__
#define __THAMES_GEM_H__

#include <linux/sizes.h>

#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_mm.h>

#include "thames_abi.h"

/*
 * Bindings start above the windows, which sit below 4 GiB because Kernels load
 * their addresses with 32-bit moves.
 */
#define THAMES_BIND_VA_START	SZ_4G
#define THAMES_BIND_VA_END	THAMES_USER_REGION_BASE

struct thames_core;
struct thames_device;
struct thames_file_priv;

struct thames_gem_object {
	/*
	 * Both start with their drm_gem_object, so base.base is the GEM object
	 * either way.
	 */
	union {
		struct drm_gem_dma_object base;
		struct drm_gem_shmem_object shmem;
	};

	struct list_head bindings;

	u32 flags;
};


struct drm_gem_object *thames_gem_create_object(struct drm_device *ddev, size_t size);

int thames_ioctl_bo_create(struct drm_device *ddev, void *data, struct drm_file *file);

int thames_ioctl_bo_mmap_offset(struct drm_device *ddev, void *data, struct drm_file *file);

int thames_ioctl_bo_prep(struct drm_device *ddev, void *data, struct drm_file *file);

int thames_ioctl_bo_fini(struct drm_device *ddev, void *data, struct drm_file *file);

int thames_ioctl_bo_bind(struct drm_device *ddev, void *data, struct drm_file *file);

int thames_context_create(struct thames_file_priv *priv);

void thames_context_destroy(struct thames_file_priv *priv);
void thames_context_rewrite_entries(struct thames_core *core);

void thames_context_va_fini(struct thames_file_priv *priv);

void thames_context_add_job(struct thames_file_priv *priv);
void thames_context_remove_job(struct thames_file_priv *priv);

struct thames_gem_object *thames_context_find_bo(struct thames_file_priv *priv, u64 start,
						 u64 end, u64 *offset);

u64 thames_bo_dsp_va(struct thames_gem_object *bo, struct thames_file_priv *priv);

static inline struct thames_gem_object *to_thames_bo(struct drm_gem_object *obj)
{
	return container_of(obj, struct thames_gem_object, base.base);
}

#endif
