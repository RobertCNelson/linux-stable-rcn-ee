/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright 2026 Texas Instruments Incorporated - https://www.ti.com/ */

#ifndef __THAMES_GEM_H__
#define __THAMES_GEM_H__

#include <linux/sizes.h>

#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_mm.h>

#include "thames_abi.h"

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
};


struct drm_gem_object *thames_gem_create_object(struct drm_device *ddev, size_t size);

int thames_context_create(struct thames_file_priv *priv);

void thames_context_destroy(struct thames_file_priv *priv);
void thames_context_rewrite_entries(struct thames_core *core);

void thames_context_va_fini(struct thames_file_priv *priv);

static inline struct thames_gem_object *to_thames_bo(struct drm_gem_object *obj)
{
	return container_of(obj, struct thames_gem_object, base.base);
}

#endif
