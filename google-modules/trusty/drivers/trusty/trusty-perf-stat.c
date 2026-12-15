// SPDX-License-Identifier: GPL-2.0-only
/*
 * Opt-in performance statistics for Trusty core, virtio, and IPC drivers.
 */

#include <linux/atomic.h>
#include <linux/device.h>
#include <linux/export.h>
#include <linux/ktime.h>
#include <linux/sysfs.h>

#include "trusty-perf-stat.h"

struct trusty_lat_stat {
	atomic64_t count;
	atomic64_t total_ns;
	atomic64_t max_ns;
};

static struct trusty_lat_stat trusty_lats[TRUSTY_LAT_MAX];
static atomic64_t trusty_cnts[TRUSTY_CNT_MAX];

static const char *const trusty_lat_names[TRUSTY_LAT_MAX] = {
	[TRUSTY_LAT_STD_CALL] = "std_call",
	[TRUSTY_LAT_NOP_SMC] = "nop_smc",
	[TRUSTY_LAT_DAIF_MASKED] = "daif_masked",
	[TRUSTY_LAT_MEM_SHARE] = "mem_share",
	[TRUSTY_LAT_MEM_RECLAIM] = "mem_reclaim",
	[TRUSTY_LAT_CHECK_VQS] = "check_vqs",
	[TRUSTY_LAT_TX_QUEUE] = "tx_queue",
	[TRUSTY_LAT_RX_READ] = "rx_read",
	[TRUSTY_LAT_SHM_RELEASE] = "shm_release",
};

static const char *const trusty_cnt_names[TRUSTY_CNT_MAX] = {
	[TRUSTY_CNT_IRQ_NORMAL_LOCK] = "irq_normal_lock",
	[TRUSTY_CNT_CPU_IDLE_COMPLETE] = "cpu_idle_complete",
	[TRUSTY_CNT_NOP_LOCK_DEQUEUE] = "nop_lock_dequeue",
	[TRUSTY_CNT_NICE_CHANGES] = "nice_changes",
	[TRUSTY_CNT_SCHED_SHARE_WRITES] = "sched_share_writes",
	[TRUSTY_CNT_CALL_NOTIFY_QUEUED] = "call_notify_queued",
	[TRUSTY_CNT_CHECK_VQS_RUNS] = "check_vqs_runs",
	[TRUSTY_CNT_CHECK_VQS_EMPTY] = "check_vqs_empty",
	[TRUSTY_CNT_VDS_LOCK] = "vds_lock",
	[TRUSTY_CNT_DN_LOCK_COPY] = "dn_lock_copy",
	[TRUSTY_CNT_SHM_HEAP_ALLOC] = "shm_heap_alloc",
};

void trusty_perf_lat_add(enum trusty_perf_lat id, u64 start_ns)
{
	struct trusty_lat_stat *st = &trusty_lats[id];
	s64 delta = (s64)(ktime_get_ns() - start_ns);
	s64 cur;

	if (delta < 0)
		delta = 0;

	atomic64_inc(&st->count);
	atomic64_add(delta, &st->total_ns);
	cur = atomic64_read(&st->max_ns);
	while (delta > cur) {
		if (atomic64_try_cmpxchg(&st->max_ns, &cur, delta))
			break;
	}
}
EXPORT_SYMBOL_GPL(trusty_perf_lat_add);

void trusty_perf_cnt_add(enum trusty_perf_cnt id, s64 delta)
{
	atomic64_add(delta, &trusty_cnts[id]);
}
EXPORT_SYMBOL_GPL(trusty_perf_cnt_add);

static ssize_t perf_stat_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	int i;
	ssize_t len = 0;

	for (i = 0; i < TRUSTY_LAT_MAX; i++) {
		s64 cnt = atomic64_read(&trusty_lats[i].count);
		s64 tot = atomic64_read(&trusty_lats[i].total_ns);
		s64 mx = atomic64_read(&trusty_lats[i].max_ns);
		s64 avg = cnt ? div64_s64(tot, cnt) : 0;

		len += sysfs_emit_at(buf, len,
				     "lat.%-18s cnt=%lld avg_ns=%lld max_ns=%lld\n",
				     trusty_lat_names[i], cnt, avg, mx);
	}

	for (i = 0; i < TRUSTY_CNT_MAX; i++) {
		len += sysfs_emit_at(buf, len, "cnt.%-18s %lld\n",
				     trusty_cnt_names[i],
				     atomic64_read(&trusty_cnts[i]));
	}

	return len;
}

static ssize_t perf_stat_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	int i;

	for (i = 0; i < TRUSTY_LAT_MAX; i++) {
		atomic64_set(&trusty_lats[i].count, 0);
		atomic64_set(&trusty_lats[i].total_ns, 0);
		atomic64_set(&trusty_lats[i].max_ns, 0);
	}

	for (i = 0; i < TRUSTY_CNT_MAX; i++)
		atomic64_set(&trusty_cnts[i], 0);

	return count;
}

DEVICE_ATTR_RW(perf_stat);
