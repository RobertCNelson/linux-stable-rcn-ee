// SPDX-License-Identifier: GPL-2.0-only
/* Copyright 2026 Texas Instruments Incorporated - https://www.ti.com/ */

#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/idr.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include <drm/drm_accel.h>
#include <drm/drm_drv.h>
#include <drm/drm_gem.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_managed.h>
#include <drm/thames_accel.h>

#include "thames_core.h"
#include "thames_drv.h"
#include "thames_gem.h"
#include "thames_job.h"
#include "thames_transfers.h"

static struct platform_device *drm_dev;
static struct thames_device *tdev;

static const struct of_device_id thames_dsp_of_match[] = {
	{ .compatible = "ti,am62a-c7xv-dsp" },
	{}
};

static int thames_open(struct drm_device *dev, struct drm_file *file)
{
	struct thames_device *tdev = to_thames_device(dev);
	struct thames_file_priv *thames_priv;
	int ret, idx;

	if (!drm_dev_enter(dev, &idx))
		return -ENODEV;

	/* Pairs with thames_core_attach(). */
	if (!smp_load_acquire(&tdev->has_caps)) {
		ret = -ENODEV;
		goto err_exit;
	}

	thames_priv = kzalloc_obj(*thames_priv, GFP_KERNEL);
	if (!thames_priv) {
		ret = -ENOMEM;
		goto err_exit;
	}

	thames_priv->tdev = tdev;
	kref_init(&thames_priv->refcount);
	mutex_init(&thames_priv->mm_lock);
	spin_lock_init(&thames_priv->fault_lock);

	file->driver_priv = thames_priv;

	ret = thames_job_open(thames_priv);
	if (ret)
		goto err_free;

	ret = thames_context_create(thames_priv);
	if (ret)
		goto err_close_job;

	scoped_guard(mutex, &tdev->files_lock)
		list_add_tail(&thames_priv->file_node, &tdev->files);

	drm_dev_exit(idx);
	return 0;

err_close_job:
	thames_job_close(thames_priv);
err_free:
	kfree(thames_priv);
err_exit:
	drm_dev_exit(idx);
	return ret;
}

static void thames_file_priv_release(struct kref *kref)
{
	struct thames_file_priv *priv = container_of(kref, struct thames_file_priv, refcount);

	thames_context_destroy(priv);
	thames_context_va_fini(priv);
	mutex_destroy(&priv->mm_lock);
	kfree(priv);
}

void thames_file_priv_put(struct thames_file_priv *priv)
{
	kref_put(&priv->refcount, thames_file_priv_release);
}

/*
 * Each submitted Job holds a reference on the Context until the Job is cleaned
 * up, so the Context outlives the file while any of its Jobs may still run.
 */
static void thames_postclose(struct drm_device *dev, struct drm_file *file)
{
	struct thames_file_priv *thames_priv = file->driver_priv;
	struct thames_device *tdev = thames_priv->tdev;

	scoped_guard(mutex, &tdev->files_lock) {
		if (!list_empty(&thames_priv->file_node)) {
			list_del_init(&thames_priv->file_node);
			thames_job_close(thames_priv);
		}
	}

	dev_dbg(dev->dev, "Context %u: file closed, %u references left\n",
		thames_priv->context_id, kref_read(&thames_priv->refcount) - 1);

	thames_file_priv_put(thames_priv);
}

void *thames_get_uobj_array(const struct drm_thames_obj_array *in, u32 min_stride, u32 obj_size)
{
	void __user *in_ptr = u64_to_user_ptr(in->array);
	void *out, *out_ptr;
	int ret;
	u32 i;

	if (!in->count)
		return NULL;

	if (in->stride < min_stride)
		return ERR_PTR(-EINVAL);

	if (in->stride == obj_size)
		return vmemdup_array_user(in_ptr, in->count, obj_size);

	out = kvmalloc_array(in->count, obj_size, GFP_KERNEL);
	if (!out)
		return ERR_PTR(-ENOMEM);

	out_ptr = out;
	for (i = 0; i < in->count; i++) {
		ret = copy_struct_from_user(out_ptr, obj_size, in_ptr, in->stride);
		if (ret) {
			kvfree(out);
			return ERR_PTR(ret);
		}

		out_ptr += obj_size;
		in_ptr += in->stride;
	}

	return out;
}

#define THAMES_DRIVER_MAJOR 1
#define THAMES_DRIVER_MINOR 0

static int thames_query_copy_out(struct drm_thames_dev_query *args, const void *data,
				 size_t size)
{
	u32 copied = min_t(size_t, args->size, size);

	if (copy_to_user(u64_to_user_ptr(args->pointer), data, copied))
		return -EFAULT;

	args->size = copied;

	return 0;
}

static int thames_query_job_fault(struct thames_file_priv *file_priv,
				  struct drm_thames_dev_query *args)
{
	struct drm_thames_job_fault fault = {};
	int ret;

	if (args->size < offsetofend(struct drm_thames_job_fault, job))
		return -EINVAL;

	if (get_user(fault.job, (u32 __user *)u64_to_user_ptr(args->pointer)))
		return -EFAULT;

	ret = thames_job_query_fault(file_priv, &fault);
	if (ret)
		return ret;

	return thames_query_copy_out(args, &fault, sizeof(fault));
}

static int thames_query_caps(struct drm_device *dev, struct drm_thames_dev_query *args)
{
	struct thames_device *tdev = to_thames_device(dev);
	const struct thames_caps *reported = &tdev->caps;
	struct drm_thames_caps caps = {
		.hardware_id = reported->hardware_id,
		.max_transfers = THAMES_JOB_MAX_TRANSFERS,
		.transfer_types = THAMES_TRANSFER_TYPES,
		.dsp_va_range.dsp_va = THAMES_BIND_VA_START,
		.dsp_va_range.size = THAMES_BIND_VA_END - THAMES_BIND_VA_START,
		.user_region.dsp_va = THAMES_USER_REGION_BASE,
		.user_region.size = THAMES_USER_REGION_SIZE,
	};

	return thames_query_copy_out(args, &caps, sizeof(caps));
}

static int thames_ioctl_dev_query(struct drm_device *dev, void *data, struct drm_file *file)
{
	struct thames_file_priv *file_priv = file->driver_priv;
	struct drm_thames_dev_query *args = data;

	switch (args->type) {
	case DRM_THAMES_DEV_QUERY_CAPS:
		if (!args->pointer) {
			args->size = sizeof(struct drm_thames_caps);
			return 0;
		}
		return thames_query_caps(dev, args);
	case DRM_THAMES_DEV_QUERY_JOB_FAULT:
		if (!args->pointer) {
			args->size = sizeof(struct drm_thames_job_fault);
			return 0;
		}
		return thames_query_job_fault(file_priv, args);
	default:
		return -EINVAL;
	}
}

/*
 * BO_PREP is not entered: it may wait as long as the client asks and touches
 * only the CPU caches.
 */
#define THAMES_IOCTL_ENTERED(func)						\
static int thames_ioctl_##func##_entered(struct drm_device *dev, void *data,	\
					 struct drm_file *file)			\
{										\
	int ret, idx;								\
										\
	if (!drm_dev_enter(dev, &idx))						\
		return -ENODEV;							\
										\
	ret = thames_ioctl_##func(dev, data, file);				\
	drm_dev_exit(idx);							\
										\
	return ret;								\
}

THAMES_IOCTL_ENTERED(bo_create)
THAMES_IOCTL_ENTERED(bo_mmap_offset)
THAMES_IOCTL_ENTERED(bo_fini)
THAMES_IOCTL_ENTERED(dev_query)
THAMES_IOCTL_ENTERED(job_create)
THAMES_IOCTL_ENTERED(job_submit)
THAMES_IOCTL_ENTERED(job_destroy)
THAMES_IOCTL_ENTERED(bo_bind)

static const struct drm_ioctl_desc thames_drm_driver_ioctls[] = {
#define THAMES_IOCTL(n, func) DRM_IOCTL_DEF_DRV(THAMES_##n, thames_ioctl_##func, 0)
	THAMES_IOCTL(BO_CREATE, bo_create_entered),
	THAMES_IOCTL(BO_MMAP_OFFSET, bo_mmap_offset_entered),
	THAMES_IOCTL(BO_PREP, bo_prep),
	THAMES_IOCTL(BO_FINI, bo_fini_entered),
	THAMES_IOCTL(DEV_QUERY, dev_query_entered),
	THAMES_IOCTL(JOB_CREATE, job_create_entered),
	THAMES_IOCTL(JOB_SUBMIT, job_submit_entered),
	THAMES_IOCTL(JOB_DESTROY, job_destroy_entered),
	THAMES_IOCTL(BO_BIND, bo_bind_entered),
};

DEFINE_DRM_ACCEL_FOPS(thames_accel_driver_fops);

static const struct drm_driver thames_drm_driver = {
	.driver_features = DRIVER_COMPUTE_ACCEL | DRIVER_GEM | DRIVER_SYNCOBJ |
			   DRIVER_SYNCOBJ_TIMELINE,
	.open = thames_open,
	.postclose = thames_postclose,
	.gem_create_object = thames_gem_create_object,
	.ioctls = thames_drm_driver_ioctls,
	.num_ioctls = ARRAY_SIZE(thames_drm_driver_ioctls),
	.fops = &thames_accel_driver_fops,
	.name = "thames",
	.desc = "thames DRM",
	.major = THAMES_DRIVER_MAJOR,
	.minor = THAMES_DRIVER_MINOR,
};

static void thames_device_release(struct drm_device *ddev, void *data)
{
	struct thames_device *tdev = to_thames_device(ddev);

	ida_destroy(&tdev->ctx_ida);
	ida_destroy(&tdev->asid_ida);
}

static struct thames_device *thames_device_init(struct platform_device *pdev,
						const struct drm_driver *thames_drm_driver)
{
	struct device *dev = &pdev->dev;
	struct thames_device *tdev;
	u64 seed;
	int err;

	tdev = devm_drm_dev_alloc(dev, thames_drm_driver, struct thames_device, ddev);
	if (IS_ERR(tdev))
		return tdev;

	/*
	 * Live as long as the DRM device: a client's buffers and last Jobs
	 * reach them after an unbind.
	 */
	ida_init(&tdev->ctx_ida);
	ida_init(&tdev->asid_ida);
	err = drmm_add_action_or_reset(&tdev->ddev, thames_device_release, NULL);
	if (err)
		return ERR_PTR(err);

	dev_set_drvdata(dev, tdev);

	dma_set_max_seg_size(dev, UINT_MAX);

	err = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(40));
	if (err)
		return ERR_PTR(err);

	err = drmm_mutex_init(&tdev->ddev, &tdev->sched_lock);
	if (err)
		return ERR_PTR(err);

	err = drmm_mutex_init(&tdev->ddev, &tdev->attach_lock);
	if (err)
		return ERR_PTR(err);

	err = drmm_mutex_init(&tdev->ddev, &tdev->transfer_table_pool_lock);
	if (err)
		return ERR_PTR(err);

	err = drmm_mutex_init(&tdev->ddev, &tdev->asid_lock);
	if (err)
		return ERR_PTR(err);

	err = drmm_mutex_init(&tdev->ddev, &tdev->contexts_lock);
	if (err)
		return ERR_PTR(err);

	err = drmm_mutex_init(&tdev->ddev, &tdev->bindings_lock);
	if (err)
		return ERR_PTR(err);

	err = drmm_mutex_init(&tdev->ddev, &tdev->files_lock);
	if (err)
		return ERR_PTR(err);

	INIT_LIST_HEAD(&tdev->transfer_tables);
	INIT_LIST_HEAD(&tdev->contexts);
	INIT_LIST_HEAD(&tdev->files);

	tdev->asid_next = 1;
	/*
	 * Above every number the previous load handed out, which counted up by
	 * one from an earlier reading of the same clock.
	 */
	seed = ktime_get_boottime_ns();
	atomic64_set(&tdev->last_context_serial, seed);
	atomic64_set(&tdev->mapping_generation, seed);

	tdev->reset_wq = alloc_ordered_workqueue("thames-reset", 0);
	if (!tdev->reset_wq)
		return ERR_PTR(-ENOMEM);

	return tdev;
}

static void thames_device_fini(struct thames_device *tdev)
{
	WARN_ON(tdev->num_cores > 0);

	destroy_workqueue(tdev->reset_wq);
}

static int thames_platform_probe(struct platform_device *pdev)
{
	size_t pool_offset = offsetof(struct thames_ipc, transfer_table_pool);
	size_t pool_size = 0;
	struct device_node *np;
	unsigned int core = 0;
	int err;

	tdev = thames_device_init(pdev, &thames_drm_driver);
	if (IS_ERR(tdev)) {
		err = PTR_ERR(tdev);
		tdev = NULL;
		return err;
	}

	for_each_matching_node(np, thames_dsp_of_match) {
		if (!of_device_is_available(np))
			continue;

		if (core >= THAMES_MAX_CORES) {
			of_node_put(np);
			break;
		}

		tdev->cores[core].tdev = tdev;
		tdev->cores[core].index = core;
		tdev->cores[core].of_node = of_node_get(np);

		err = thames_core_init(&tdev->cores[core]);
		if (err == -EPROBE_DEFER) {
			of_node_put(np);
			of_node_put(np);
			goto err_fini_cores;
		}
		if (err) {
			dev_warn(&pdev->dev, "Leaving out the core at %pOF: %d\n", np, err);
			of_node_put(np);
			memset(&tdev->cores[core], 0, sizeof(tdev->cores[core]));
			continue;
		}

		tdev->sched_list[core] = &tdev->cores[core].sched;
		tdev->num_cores++;
		pool_size = max(pool_size, tdev->cores[core].ipc_size - pool_offset);
		thames_core_add_subdev(&tdev->cores[core]);
		core++;
	}

	if (!tdev->num_cores) {
		dev_err(&pdev->dev, "No DSP core set up\n");
		err = -ENODEV;
		goto err_fini_dev;
	}

	/*
	 * A core may attach only after the probe, so the map is sized from the
	 * largest IPC memory, which holds any pool thames_core_read_caps()
	 * accepts.
	 */
	tdev->transfer_table_pool_map =
		drmm_kcalloc(&tdev->ddev, BITS_TO_LONGS(pool_size / THAMES_ABI_LINE_SIZE),
			     sizeof(unsigned long), GFP_KERNEL);
	if (!tdev->transfer_table_pool_map) {
		err = -ENOMEM;
		goto err_fini_cores;
	}

	err = drm_dev_register(&tdev->ddev, 0);
	if (err)
		goto err_fini_cores;

	return 0;

err_fini_cores:
	while (core--)
		thames_core_fini(&tdev->cores[core]);
	tdev->num_cores = 0;
err_fini_dev:
	thames_device_fini(tdev);
	tdev = NULL;
	return err;
}

static void thames_platform_remove(struct platform_device *pdev)
{
	unsigned int core;

	if (!tdev)
		return;

	drm_dev_unplug(&tdev->ddev);

	scoped_guard(mutex, &tdev->files_lock) {
		struct thames_file_priv *priv, *tmp;

		list_for_each_entry_safe(priv, tmp, &tdev->files, file_node) {
			list_del_init(&priv->file_node);
			thames_job_close(priv);
		}
	}

	for (core = 0; core < tdev->num_cores; core++)
		thames_core_fini(&tdev->cores[core]);
	tdev->num_cores = 0;

	thames_device_fini(tdev);
	tdev = NULL;
}

static int thames_pm_suspend(struct device *dev)
{
	struct thames_device *tdev = dev_get_drvdata(dev);
	unsigned int core;
	int err;

	for (core = 0; core < tdev->num_cores; core++) {
		err = thames_core_suspend(&tdev->cores[core]);
		if (err)
			goto err_resume;
	}

	return 0;

err_resume:
	while (core--)
		thames_core_resume(&tdev->cores[core]);
	return err;
}

static int thames_pm_resume(struct device *dev)
{
	struct thames_device *tdev = dev_get_drvdata(dev);
	unsigned int core;
	int err, ret = 0;

	for (core = 0; core < tdev->num_cores; core++) {
		err = thames_core_resume(&tdev->cores[core]);
		if (err && !ret)
			ret = err;
	}

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(thames_pm_ops, thames_pm_suspend, thames_pm_resume);

static struct platform_driver thames_platform_driver = {
	.probe = thames_platform_probe,
	.remove = thames_platform_remove,
	.driver = {
		.name = "thames",
		.pm = pm_sleep_ptr(&thames_pm_ops),
	},
};

static struct device_node *thames_first_available_node(void)
{
	struct device_node *np;

	for_each_matching_node(np, thames_dsp_of_match) {
		if (of_device_is_available(np))
			return np;
	}

	return NULL;
}

static int __init thames_register(void)
{
	struct device_node *np;
	int ret;

	ret = platform_driver_register(&thames_platform_driver);
	if (ret)
		return ret;

	np = thames_first_available_node();
	if (np) {
		of_node_put(np);

		drm_dev = platform_device_register_simple("thames", -1, NULL, 0);
		if (IS_ERR(drm_dev)) {
			platform_driver_unregister(&thames_platform_driver);
			return PTR_ERR(drm_dev);
		}
	}

	return 0;
}

static void __exit thames_unregister(void)
{
	platform_driver_unregister(&thames_platform_driver);

	platform_device_unregister(drm_dev);
}

module_init(thames_register);
module_exit(thames_unregister);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("DRM driver for Texas Instruments' C7x accelerator cores");
MODULE_AUTHOR("Tomeu Vizoso");
