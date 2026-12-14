// SPDX-License-Identifier: GPL-2.0
/*
 * Opt-in per-CPU hot-path performance statistics for Exynos MFC.
 */

#include <linux/cpumask.h>
#include <linux/device.h>
#include <linux/irqflags.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/percpu.h>
#include <linux/sysfs.h>

#include "mfc_perf_stat.h"

struct mfc_perf_lat {
	u64 cnt;
	u64 sum_ns;
	u64 max_ns;
};

struct mfc_perf_pcpu {
	struct mfc_perf_lat lat[MFC_LAT_MAX];
	u64 cnt[MFC_CNT_MAX];
};

static DEFINE_PER_CPU(struct mfc_perf_pcpu, mfc_perf_pcpu);

static const char *const mfc_lat_names[MFC_LAT_MAX] = {
	[MFC_LAT_TOP_IRQ] = "top_irq",
	[MFC_LAT_NAL_Q_ENQ] = "nal_q_enq",
	[MFC_LAT_NAL_Q_ENQ_IRQOFF] = "nal_q_enq_irqoff",
	[MFC_LAT_NAL_Q_DEQ] = "nal_q_deq",
	[MFC_LAT_RM_QSTATE] = "rm_qstate",
	[MFC_LAT_RM_REQ_WORK] = "rm_req_work",
	[MFC_LAT_TO_CTX_CTRLS] = "to_ctx_ctrls",
	[MFC_LAT_TO_BUF_CTRLS] = "to_buf_ctrls",
};

static const char *const mfc_cnt_names[MFC_CNT_MAX] = {
	[MFC_CNT_BUTLER_WAKE] = "butler_wake",
	[MFC_CNT_GET_NEW_CTX_ITERS] = "get_new_ctx_iters",
	[MFC_CNT_INTLOCK_REL_MUTEX] = "intlock_rel_mutex",
	[MFC_CNT_DRC_MUTEX] = "drc_mutex",
	[MFC_CNT_CORELOCK_QSTATE] = "corelock_qstate",
	[MFC_CNT_TO_CTX_CTRL_ITERS] = "to_ctx_ctrl_iters",
	[MFC_CNT_TO_BUF_CTRL_ITERS] = "to_buf_ctrl_iters",
	[MFC_CNT_BTS_CHURN] = "bts_churn",
	[MFC_CNT_CLK_GET] = "clk_get",
};

void mfc_perf_lat_add(enum mfc_perf_lat_id id, u64 start_ns)
{
	u64 delta = ktime_get_ns() - start_ns;
	unsigned long flags;
	struct mfc_perf_lat *l;

	local_irq_save(flags);
	l = &this_cpu_ptr(&mfc_perf_pcpu)->lat[id];
	l->cnt++;
	l->sum_ns += delta;
	if (delta > l->max_ns)
		l->max_ns = delta;
	local_irq_restore(flags);
}

void mfc_perf_cnt_add(enum mfc_perf_cnt_id id, u64 delta)
{
	unsigned long flags;

	local_irq_save(flags);
	this_cpu_ptr(&mfc_perf_pcpu)->cnt[id] += delta;
	local_irq_restore(flags);
}

static ssize_t perf_stat_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct mfc_perf_lat tot_lat[MFC_LAT_MAX] = {};
	u64 tot_cnt[MFC_CNT_MAX] = {};
	int cpu, i, len = 0;

	for_each_possible_cpu(cpu) {
		const struct mfc_perf_pcpu *p = &per_cpu(mfc_perf_pcpu, cpu);

		for (i = 0; i < MFC_LAT_MAX; i++) {
			u64 c = READ_ONCE(p->lat[i].cnt);
			u64 s = READ_ONCE(p->lat[i].sum_ns);
			u64 m = READ_ONCE(p->lat[i].max_ns);

			tot_lat[i].cnt += c;
			tot_lat[i].sum_ns += s;
			if (m > tot_lat[i].max_ns)
				tot_lat[i].max_ns = m;
		}
		for (i = 0; i < MFC_CNT_MAX; i++)
			tot_cnt[i] += READ_ONCE(p->cnt[i]);
	}

	for (i = 0; i < MFC_LAT_MAX; i++) {
		u64 avg = tot_lat[i].cnt ?
			div64_u64(tot_lat[i].sum_ns, tot_lat[i].cnt) : 0;

		len += sysfs_emit_at(buf, len,
				     "lat.%-16s cnt=%llu avg_ns=%llu max_ns=%llu\n",
				     mfc_lat_names[i], tot_lat[i].cnt,
				     avg, tot_lat[i].max_ns);
	}

	for (i = 0; i < MFC_CNT_MAX; i++) {
		len += sysfs_emit_at(buf, len, "cnt.%-17s %llu\n",
				     mfc_cnt_names[i], tot_cnt[i]);
	}

	return len;
}

static ssize_t perf_stat_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	int cpu;

	for_each_possible_cpu(cpu)
		memset(&per_cpu(mfc_perf_pcpu, cpu), 0,
		       sizeof(struct mfc_perf_pcpu));

	return count;
}

struct device_attribute mfc_dev_attr_perf_stat =
	__ATTR(perf_stat, 0644, perf_stat_show, perf_stat_store);
