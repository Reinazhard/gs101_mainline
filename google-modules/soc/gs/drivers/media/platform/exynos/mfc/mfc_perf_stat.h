/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Opt-in per-CPU hot-path performance statistics for Exynos MFC.
 */

#ifndef __MFC_PERF_STAT_H__
#define __MFC_PERF_STAT_H__

#include <linux/types.h>

enum mfc_perf_lat_id {
	MFC_LAT_TOP_IRQ = 0,
	MFC_LAT_NAL_Q_ENQ,
	MFC_LAT_NAL_Q_ENQ_IRQOFF,
	MFC_LAT_NAL_Q_DEQ,
	MFC_LAT_RM_QSTATE,
	MFC_LAT_RM_REQ_WORK,
	MFC_LAT_TO_CTX_CTRLS,
	MFC_LAT_TO_BUF_CTRLS,
	MFC_LAT_MAX,
};

enum mfc_perf_cnt_id {
	MFC_CNT_BUTLER_WAKE = 0,
	MFC_CNT_GET_NEW_CTX_ITERS,
	MFC_CNT_INTLOCK_REL_MUTEX,
	MFC_CNT_DRC_MUTEX,
	MFC_CNT_CORELOCK_QSTATE,
	MFC_CNT_TO_CTX_CTRL_ITERS,
	MFC_CNT_TO_BUF_CTRL_ITERS,
	MFC_CNT_BTS_CHURN,
	MFC_CNT_CLK_GET,
	MFC_CNT_MAX,
};

#if IS_ENABLED(CONFIG_GCHIPS_PERF_STAT)

#include <linux/device.h>
#include <linux/ktime.h>

extern struct device_attribute mfc_dev_attr_perf_stat;

void mfc_perf_lat_add(enum mfc_perf_lat_id id, u64 start_ns);
void mfc_perf_cnt_add(enum mfc_perf_cnt_id id, u64 delta);

static inline u64 mfc_perf_ts(void)
{
	return ktime_get_ns();
}

static inline void mfc_perf_cnt_inc(enum mfc_perf_cnt_id id)
{
	mfc_perf_cnt_add(id, 1);
}

#else

static inline u64 mfc_perf_ts(void)
{
	return 0;
}

static inline void mfc_perf_lat_add(enum mfc_perf_lat_id id, u64 start_ns)
{
}

static inline void mfc_perf_cnt_add(enum mfc_perf_cnt_id id, u64 delta)
{
}

static inline void mfc_perf_cnt_inc(enum mfc_perf_cnt_id id)
{
}

#endif /* CONFIG_GCHIPS_PERF_STAT */
#endif /* __MFC_PERF_STAT_H__ */
