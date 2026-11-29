# SPDX-License-Identifier: GPL-2.0-only

obj-$(CONFIG_DRM_ACCEL_THAMES) := thames.o

thames-y := \
	thames_core.o \
	thames_drv.o \
	thames_gem.o \
	thames_job.o \
	thames_transfers.o

CFLAGS_thames_job.o := -I$(src)
