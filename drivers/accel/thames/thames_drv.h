/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright 2026 Texas Instruments Incorporated - https://www.ti.com/ */

#ifndef __THAMES_DRV_H__
#define __THAMES_DRV_H__

#include <linux/io-pgtable.h>
#include <linux/kref.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/xarray.h>

#include <drm/drm_mm.h>

#include "thames_device.h"

struct drm_gem_dma_object;

struct thames_file_priv {
	struct thames_device *tdev;

	/*
	 * Held by the open file and by each submitted Job until the Job is
	 * cleaned up.  A binding holds none, as a buffer can outlive its file
	 * through an mmap or an export; destroying the Context removes its
	 * bindings instead.
	 */
	struct kref refcount;

};

void thames_file_priv_put(struct thames_file_priv *priv);

#endif
