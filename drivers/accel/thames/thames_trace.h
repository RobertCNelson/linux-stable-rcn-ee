/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright 2026 Texas Instruments Incorporated - https://www.ti.com/ */

#undef TRACE_SYSTEM
#define TRACE_SYSTEM thames

#if !defined(__THAMES_TRACE_H__) || defined(TRACE_HEADER_MULTI_READ)
#define __THAMES_TRACE_H__

#include <linux/math64.h>
#include <linux/time64.h>
#include <linux/tracepoint.h>
#include <linux/types.h>

#include "thames_core.h"
#include "thames_device.h"
#include "thames_drv.h"
#include "thames_job.h"

/* Every stamp is the SoC's system counter in microseconds, so any two subtract. */
TRACE_EVENT(thames_job_done,
	    TP_PROTO(const struct thames_core *core, const struct thames_sched_job *job,
		     u64 signalled),

	    TP_ARGS(core, job, signalled),

	    TP_STRUCT__entry(__string(dev_name, dev_name(core->dev))
			     __field(u32, core)
			     __field(u32, context)
			     __field(u64, seqno)
			     __field(int, error)
			     __field(u64, submit_us)
			     __field(u64, doorbell_seen_us)
			     __field(u64, run_start_us)
			     __field(u64, kernel_entry_us)
			     __field(u64, kernel_exit_us)
			     __field(u64, run_end_us)
			     __field(u64, signalled_us)),

	    TP_fast_assign(u32 hz = core->tdev->caps.timestamp_hz;

			   __assign_str(dev_name);
			   __entry->core = core->index;
			   __entry->context = job->file_priv->context_id;
			   __entry->seqno = job->seqno;
			   __entry->error = job->done_fence->error;
			   __entry->submit_us =
				mul_u64_u32_div(job->stamps[0], USEC_PER_SEC, hz);
			   __entry->doorbell_seen_us =
				mul_u64_u32_div(job->stamps[1], USEC_PER_SEC, hz);
			   __entry->run_start_us =
				mul_u64_u32_div(job->stamps[2], USEC_PER_SEC, hz);
			   __entry->run_end_us =
				mul_u64_u32_div(job->stamps[3], USEC_PER_SEC, hz);
			   __entry->kernel_entry_us =
				mul_u64_u32_div(job->stamps[4], USEC_PER_SEC, hz);
			   __entry->kernel_exit_us =
				mul_u64_u32_div(job->stamps[5], USEC_PER_SEC, hz);
			   __entry->signalled_us =
				mul_u64_u32_div(signalled, USEC_PER_SEC, hz);),

	    TP_printk("%s: core=%u context=%u seqno=%llu error=%d submit_us=%llu doorbell_seen_us=%llu run_start_us=%llu kernel_entry_us=%llu kernel_exit_us=%llu run_end_us=%llu signalled_us=%llu",
		      __get_str(dev_name), __entry->core, __entry->context,
		      __entry->seqno, __entry->error, __entry->submit_us,
		      __entry->doorbell_seen_us, __entry->run_start_us,
		      __entry->kernel_entry_us, __entry->kernel_exit_us,
		      __entry->run_end_us, __entry->signalled_us)
);

#endif /* __THAMES_TRACE_H__ */

#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH .
#undef TRACE_INCLUDE_FILE
#define TRACE_INCLUDE_FILE thames_trace

#include <trace/define_trace.h>
