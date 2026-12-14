/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Google LWIS Debug Utilities
 *
 * Copyright (c) 2020 Google, LLC
 */

#ifndef LWIS_DEBUG_H_
#define LWIS_DEBUG_H_

#include <linux/sched/clock.h>

#include "lwis_device.h"

/* Functions to print debugging info */
int lwis_debug_print_device_info(struct lwis_device *lwis_dev);
int lwis_debug_print_event_states_info(struct lwis_device *lwis_dev, int lwis_event_dump_cnt);
int lwis_debug_print_transaction_info(struct lwis_device *lwis_dev);
int lwis_debug_print_register_io_history(struct lwis_device *lwis_dev);
int lwis_debug_print_buffer_info(struct lwis_device *lwis_dev);

/*
 * lwis_debug_crash_info_dump:
 * Use the customized function handle to print information from each device registered in LWIS
 * when usersapce crash.
 */
void lwis_debug_crash_info_dump(struct lwis_device *lwis_dev);

/* DebugFS specific functions */
int lwis_device_debugfs_setup(struct lwis_device *lwis_dev, struct dentry *dbg_root);
int lwis_device_debugfs_cleanup(struct lwis_device *lwis_dev);

enum lwis_perf_lat {
	LWIS_PERF_LAT_IRQ = 0,
	LWIS_PERF_LAT_IRQ_MMIO,
	LWIS_PERF_LAT_REG_IO,
	LWIS_PERF_LAT_REG_HIST,
	LWIS_PERF_LAT_IOCTL,
	LWIS_PERF_LAT_IOCTL_LOCK,
	LWIS_PERF_LAT_TX_SUBMIT,
	LWIS_PERF_LAT_TX_PROC,
	LWIS_PERF_LAT_EVT_EMIT,
	LWIS_PERF_LAT_EVT_DEQ,
	LWIS_PERF_LAT_POLL,
	LWIS_PERF_LAT_TOP_SUB,
	LWIS_PERF_LAT_BUF_ENROLL,
	LWIS_PERF_LAT_BUF_DISENROLL,
	LWIS_PERF_LAT_BUF_CPU_ACC,
	LWIS_PERF_LAT_FENCE_SIG,
	LWIS_PERF_LAT_FIND_DEV,
	LWIS_PERF_LAT_DPM_QOS,
	LWIS_PERF_LAT_DPM_CLK,
	LWIS_PERF_LAT_COUNT,
};

enum lwis_perf_cnt {
	LWIS_PERF_CNT_IRQ_ZERO_SRC = 0,
	LWIS_PERF_CNT_IRQ_EN_ONCE_SCAN,
	LWIS_PERF_CNT_IOREG_LOCK,
	LWIS_PERF_CNT_TX_HEAP_CMD,
	LWIS_PERF_CNT_TX_WRITE_ONLY,
	LWIS_PERF_CNT_TX_HIST_COPY,
	LWIS_PERF_CNT_BUS_WAKE,
	LWIS_PERF_CNT_BUS_CLIENT_SCAN,
	LWIS_PERF_CNT_EVT_PEND_PUSH,
	LWIS_PERF_CNT_EVT_WAKEUP_TOTAL,
	LWIS_PERF_CNT_EVT_WAKEUP_NONEMPTY,
	LWIS_PERF_CNT_TOP_NOTIFY,
	LWIS_PERF_CNT_FENCE_COND_MEMSET,
	LWIS_PERF_CNT_FENCE_WEAK_TX,
	LWIS_PERF_CNT_TRACE_SCNPRINTF,
	LWIS_PERF_CNT_COUNT,
};

#if IS_ENABLED(CONFIG_LWIS_PERF_STAT)
void lwis_perf_record_lat(enum lwis_perf_lat idx, u64 delta_ns);
void lwis_perf_inc(enum lwis_perf_cnt idx);
int lwis_perf_stat_init(struct class *cls);
void lwis_perf_stat_exit(struct class *cls);

static inline u64 lwis_perf_now(void)
{
	return local_clock();
}
#else
static inline u64 lwis_perf_now(void)
{
	return 0;
}

static inline void lwis_perf_record_lat(enum lwis_perf_lat idx, u64 delta_ns)
{
}

static inline void lwis_perf_inc(enum lwis_perf_cnt idx)
{
}

static inline int lwis_perf_stat_init(struct class *cls)
{
	return 0;
}

static inline void lwis_perf_stat_exit(struct class *cls)
{
}
#endif

#endif /* LWIS_DEBUG_H_ */
