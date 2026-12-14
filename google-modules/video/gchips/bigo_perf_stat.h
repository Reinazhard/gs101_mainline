/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Opt-in per-CPU hot-path performance statistics for BigOcean.
 */

#ifndef _BIGO_PERF_STAT_H_
#define _BIGO_PERF_STAT_H_

#include <linux/types.h>

enum bigo_perf_lat_id {
	BIGO_LAT_IOCTL_PROC = 0,
	BIGO_LAT_HW_RUN,
	BIGO_LAT_DISPATCH,
	BIGO_LAT_RETURN,
	BIGO_LAT_MAX,
};

enum bigo_perf_cnt_id {
	BIGO_CNT_WORKER_WAKE = 0,
	BIGO_CNT_PRIOQ_LOCK,
	BIGO_CNT_KREF_OP,
	BIGO_CNT_QOS_UPDATE,
	BIGO_CNT_MAX,
};

#if IS_ENABLED(CONFIG_GCHIPS_PERF_STAT)

#include <linux/device.h>
#include <linux/ktime.h>

extern struct device_attribute bigo_dev_attr_perf_stat;

void bigo_perf_lat_add(enum bigo_perf_lat_id id, u64 start_ns);
void bigo_perf_cnt_add(enum bigo_perf_cnt_id id, u64 delta);

static inline u64 bigo_perf_ts(void)
{
	return ktime_get_ns();
}

static inline void bigo_perf_cnt_inc(enum bigo_perf_cnt_id id)
{
	bigo_perf_cnt_add(id, 1);
}

#else

static inline u64 bigo_perf_ts(void)
{
	return 0;
}

static inline void bigo_perf_lat_add(enum bigo_perf_lat_id id, u64 start_ns)
{
}

static inline void bigo_perf_cnt_add(enum bigo_perf_cnt_id id, u64 delta)
{
}

static inline void bigo_perf_cnt_inc(enum bigo_perf_cnt_id id)
{
}

#endif /* CONFIG_GCHIPS_PERF_STAT */
#endif /* _BIGO_PERF_STAT_H_ */
