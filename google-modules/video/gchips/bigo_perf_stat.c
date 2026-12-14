// SPDX-License-Identifier: GPL-2.0-only
/*
 * Opt-in per-CPU hot-path performance statistics for BigOcean.
 */

#include <linux/cpumask.h>
#include <linux/device.h>
#include <linux/irqflags.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/percpu.h>
#include <linux/sysfs.h>

#include "bigo_perf_stat.h"

struct bigo_perf_lat {
	u64 cnt;
	u64 sum_ns;
	u64 max_ns;
};

struct bigo_perf_pcpu {
	struct bigo_perf_lat lat[BIGO_LAT_MAX];
	u64 cnt[BIGO_CNT_MAX];
};

static DEFINE_PER_CPU(struct bigo_perf_pcpu, bigo_perf_pcpu);

static const char *const bigo_lat_names[BIGO_LAT_MAX] = {
	[BIGO_LAT_IOCTL_PROC] = "ioctl_proc",
	[BIGO_LAT_HW_RUN] = "hw_run",
	[BIGO_LAT_DISPATCH] = "dispatch_delay",
	[BIGO_LAT_RETURN] = "return_delay",
};

static const char *const bigo_cnt_names[BIGO_CNT_MAX] = {
	[BIGO_CNT_WORKER_WAKE] = "worker_wakeups",
	[BIGO_CNT_PRIOQ_LOCK] = "prioq_locks",
	[BIGO_CNT_KREF_OP] = "kref_ops",
	[BIGO_CNT_QOS_UPDATE] = "qos_updates",
};

void bigo_perf_lat_add(enum bigo_perf_lat_id id, u64 start_ns)
{
	u64 delta = ktime_get_ns() - start_ns;
	unsigned long flags;
	struct bigo_perf_lat *l;

	local_irq_save(flags);
	l = &this_cpu_ptr(&bigo_perf_pcpu)->lat[id];
	l->cnt++;
	l->sum_ns += delta;
	if (delta > l->max_ns)
		l->max_ns = delta;
	local_irq_restore(flags);
}

void bigo_perf_cnt_add(enum bigo_perf_cnt_id id, u64 delta)
{
	unsigned long flags;

	local_irq_save(flags);
	this_cpu_ptr(&bigo_perf_pcpu)->cnt[id] += delta;
	local_irq_restore(flags);
}

static ssize_t perf_stat_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct bigo_perf_lat tot_lat[BIGO_LAT_MAX] = {};
	u64 tot_cnt[BIGO_CNT_MAX] = {};
	int cpu, i, len = 0;

	for_each_possible_cpu(cpu) {
		const struct bigo_perf_pcpu *p = &per_cpu(bigo_perf_pcpu, cpu);

		for (i = 0; i < BIGO_LAT_MAX; i++) {
			u64 c = READ_ONCE(p->lat[i].cnt);
			u64 s = READ_ONCE(p->lat[i].sum_ns);
			u64 m = READ_ONCE(p->lat[i].max_ns);

			tot_lat[i].cnt += c;
			tot_lat[i].sum_ns += s;
			if (m > tot_lat[i].max_ns)
				tot_lat[i].max_ns = m;
		}
		for (i = 0; i < BIGO_CNT_MAX; i++)
			tot_cnt[i] += READ_ONCE(p->cnt[i]);
	}

	for (i = 0; i < BIGO_LAT_MAX; i++) {
		u64 avg = tot_lat[i].cnt ?
			div64_u64(tot_lat[i].sum_ns, tot_lat[i].cnt) : 0;

		len += sysfs_emit_at(buf, len,
				     "lat.%-15s cnt=%llu avg_ns=%llu max_ns=%llu\n",
				     bigo_lat_names[i], tot_lat[i].cnt,
				     avg, tot_lat[i].max_ns);
	}

	for (i = 0; i < BIGO_CNT_MAX; i++) {
		len += sysfs_emit_at(buf, len, "cnt.%-15s %llu\n",
				     bigo_cnt_names[i], tot_cnt[i]);
	}

	return len;
}

static ssize_t perf_stat_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	int cpu;

	for_each_possible_cpu(cpu)
		memset(&per_cpu(bigo_perf_pcpu, cpu), 0,
		       sizeof(struct bigo_perf_pcpu));

	return count;
}

struct device_attribute bigo_dev_attr_perf_stat =
	__ATTR(perf_stat, 0644, perf_stat_show, perf_stat_store);
