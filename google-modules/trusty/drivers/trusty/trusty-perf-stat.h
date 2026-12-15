/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Opt-in performance statistics for Trusty core, virtio, and IPC drivers.
 */

#ifndef __TRUSTY_PERF_STAT_H
#define __TRUSTY_PERF_STAT_H

#include <linux/device.h>
#include <linux/ktime.h>

enum trusty_perf_lat {
	TRUSTY_LAT_STD_CALL,
	TRUSTY_LAT_NOP_SMC,
	TRUSTY_LAT_DAIF_MASKED,
	TRUSTY_LAT_MEM_SHARE,
	TRUSTY_LAT_MEM_RECLAIM,
	TRUSTY_LAT_CHECK_VQS,
	TRUSTY_LAT_TX_QUEUE,
	TRUSTY_LAT_RX_READ,
	TRUSTY_LAT_SHM_RELEASE,
	TRUSTY_LAT_MAX,
};

enum trusty_perf_cnt {
	TRUSTY_CNT_IRQ_NORMAL_LOCK,
	TRUSTY_CNT_CPU_IDLE_COMPLETE,
	TRUSTY_CNT_NOP_LOCK_DEQUEUE,
	TRUSTY_CNT_NICE_CHANGES,
	TRUSTY_CNT_SCHED_SHARE_WRITES,
	TRUSTY_CNT_CALL_NOTIFY_QUEUED,
	TRUSTY_CNT_CHECK_VQS_RUNS,
	TRUSTY_CNT_CHECK_VQS_EMPTY,
	TRUSTY_CNT_VDS_LOCK,
	TRUSTY_CNT_DN_LOCK_COPY,
	TRUSTY_CNT_SHM_HEAP_ALLOC,
	TRUSTY_CNT_MAX,
};

#if IS_ENABLED(CONFIG_TRUSTY_PERF_STAT)

extern struct device_attribute dev_attr_perf_stat;

void trusty_perf_lat_add(enum trusty_perf_lat id, u64 start_ns);
void trusty_perf_cnt_add(enum trusty_perf_cnt id, s64 delta);

static inline u64 trusty_perf_ts(void)
{
	return ktime_get_ns();
}

static inline void trusty_perf_cnt_inc(enum trusty_perf_cnt id)
{
	trusty_perf_cnt_add(id, 1);
}

#else

static inline u64 trusty_perf_ts(void) { return 0; }
static inline void trusty_perf_lat_add(enum trusty_perf_lat id, u64 start_ns) {}
static inline void trusty_perf_cnt_add(enum trusty_perf_cnt id, s64 delta) {}
static inline void trusty_perf_cnt_inc(enum trusty_perf_cnt id) {}

#endif /* CONFIG_TRUSTY_PERF_STAT */

#endif /* __TRUSTY_PERF_STAT_H */
