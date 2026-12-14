/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright 2020-2021 Google LLC.
 *
 * Author: Sidath Senanayake <sidaths@google.com>
 */

#ifndef _PIXEL_GPU_CONTROL_H_
#define _PIXEL_GPU_CONTROL_H_

#include <linux/ktime.h>
#include <linux/percpu.h>
#include <linux/types.h>

struct kbase_device;
struct kbase_context;

enum pixel_gpu_perf_lat {
	GPU_PERF_LAT_PWR_ON,
	GPU_PERF_LAT_PWR_OFF,
	GPU_PERF_LAT_JOB_DONE,
	GPU_PERF_LAT_SUBMIT,
	GPU_PERF_LAT_JD_DONE,
	GPU_PERF_LAT_DVFS_SET,
	GPU_PERF_LAT_MAX,
};

enum pixel_gpu_perf_cnt {
	GPU_PERF_CNT_SOFT_RESET,
	GPU_PERF_CNT_BCL_RATIO,
	GPU_PERF_CNT_PM_UPD_IRQ,
	GPU_PERF_CNT_RAWSTAT_RD,
	GPU_PERF_CNT_PM_LOCK_REL,
	GPU_PERF_CNT_JS_SCHED,
	GPU_PERF_CNT_JS_SCHED_NOOP,
	GPU_PERF_CNT_DVFS_TOP_IPC,
	GPU_PERF_CNT_DVFS_TOP_SKIP,
	GPU_PERF_CNT_DVFS_SHD_IPC,
	GPU_PERF_CNT_SLC_LIVENESS,
	GPU_PERF_CNT_SLC_TICK,
	GPU_PERF_CNT_POOL_SYNC_LOCKED,
	GPU_PERF_CNT_VMALLOC_ALLOCS,
	GPU_PERF_CNT_MAX,
};

#ifdef CONFIG_MALI_PIXEL_PERF_STAT

struct pixel_gpu_perf_cpu {
	u64 lat_cnt[GPU_PERF_LAT_MAX];
	u64 lat_ns[GPU_PERF_LAT_MAX];
	u64 lat_max_ns[GPU_PERF_LAT_MAX];
	u64 cnt[GPU_PERF_CNT_MAX];
	u64 mmu_ins_cnt;
	u64 mmu_ins_pages;
	u64 mmu_ins_ns;
	u64 syncset_cnt;
	u64 syncset_pages;
	u64 syncset_ns;
};

DECLARE_PER_CPU(struct pixel_gpu_perf_cpu, pixel_gpu_perf_stats);

static inline u64 pixel_gpu_perf_now(void)
{
	return ktime_get_ns();
}

static inline void pixel_gpu_perf_record_lat(enum pixel_gpu_perf_lat id,
					     u64 delta_ns)
{
	unsigned long flags;
	struct pixel_gpu_perf_cpu *s;

	local_irq_save(flags);
	s = this_cpu_ptr(&pixel_gpu_perf_stats);
	s->lat_cnt[id]++;
	s->lat_ns[id] += delta_ns;
	if (delta_ns > s->lat_max_ns[id])
		s->lat_max_ns[id] = delta_ns;
	local_irq_restore(flags);
}

static inline void pixel_gpu_perf_inc(enum pixel_gpu_perf_cnt id)
{
	unsigned long flags;

	local_irq_save(flags);
	this_cpu_ptr(&pixel_gpu_perf_stats)->cnt[id]++;
	local_irq_restore(flags);
}

static inline void pixel_gpu_perf_record_mmu_ins(u64 pages, u64 delta_ns)
{
	unsigned long flags;
	struct pixel_gpu_perf_cpu *s;

	local_irq_save(flags);
	s = this_cpu_ptr(&pixel_gpu_perf_stats);
	s->mmu_ins_cnt++;
	s->mmu_ins_pages += pages;
	s->mmu_ins_ns += delta_ns;
	local_irq_restore(flags);
}

static inline void pixel_gpu_perf_record_syncset(u64 pages, u64 delta_ns)
{
	unsigned long flags;
	struct pixel_gpu_perf_cpu *s;

	local_irq_save(flags);
	s = this_cpu_ptr(&pixel_gpu_perf_stats);
	s->syncset_cnt++;
	s->syncset_pages += pages;
	s->syncset_ns += delta_ns;
	local_irq_restore(flags);
}

#else

static inline u64 pixel_gpu_perf_now(void)
{
	return 0;
}

static inline void pixel_gpu_perf_record_lat(enum pixel_gpu_perf_lat id,
					     u64 delta_ns)
{
}

static inline void pixel_gpu_perf_inc(enum pixel_gpu_perf_cnt id)
{
}

static inline void pixel_gpu_perf_record_mmu_ins(u64 pages, u64 delta_ns)
{
}

static inline void pixel_gpu_perf_record_syncset(u64 pages, u64 delta_ns)
{
}

#endif /* CONFIG_MALI_PIXEL_PERF_STAT */

/* Power management */
#ifdef CONFIG_MALI_PIXEL_GPU_PM
bool gpu_pm_get_power_state_nolock(struct kbase_device *kbdev);
bool gpu_pm_get_power_state(struct kbase_device *kbdev);
int gpu_pm_init(struct kbase_device *kbdev);
void gpu_pm_term(struct kbase_device *kbdev);
void* gpu_pm_get_rail_state_log(struct kbase_device *kbdev);
unsigned int gpu_pm_get_rail_state_log_size(struct kbase_device *kbdev);
#else
static bool __maybe_unused gpu_pm_get_power_state(struct kbase_device *kbdev) { return true; }
static int __maybe_unused gpu_pm_init(struct kbase_device *kbdev) { return 0; }
static void __maybe_unused gpu_pm_term(struct kbase_device *kbdev) {}
static void* __maybe_unused gpu_pm_get_rail_state_log(struct kbase_device *kbdev) { return NULL; }
static unsigned int __maybe_unused gpu_pm_get_rail_state_log_size(struct kbase_device *kbdev) {return 0; }
#endif

/* DVFS */
#ifdef CONFIG_MALI_MIDGARD_DVFS
void gpu_dvfs_event_power_on(struct kbase_device *kbdev);
void gpu_dvfs_event_power_off(struct kbase_device *kbdev);

int gpu_dvfs_init(struct kbase_device *kbdev);
void gpu_dvfs_term(struct kbase_device *kbdev);
void gpu_dvfs_disable_updates(struct kbase_device *kbdev);
void gpu_dvfs_enable_updates(struct kbase_device *kbdev);
#else
static int __maybe_unused gpu_dvfs_init(struct kbase_device *kbdev) { return 0; }
static void __maybe_unused gpu_dvfs_term(struct kbase_device *kbdev) {}
static void __maybe_unused gpu_dvfs_disable_updates(struct kbase_device *kbdev) {}
static void __maybe_unused gpu_dvfs_enable_updates(struct kbase_device *kbdev) {}
#endif

/* sysfs */
#ifdef CONFIG_MALI_MIDGARD_DVFS
int gpu_sysfs_init(struct kbase_device *kbdev);
void gpu_sysfs_term(struct kbase_device *kbdev);
#else
static int __maybe_unused gpu_sysfs_init(struct kbase_device *kbdev) { return 0; }
static void __maybe_unused gpu_sysfs_term(struct kbase_device *kbdev) {}
#endif

/* Kernel context callbacks */
#ifdef CONFIG_MALI_MIDGARD_DVFS
int gpu_dvfs_kctx_init(struct kbase_context *kctx);
void gpu_dvfs_kctx_term(struct kbase_context *kctx);
#else
static inline int __maybe_unused gpu_dvfs_kctx_init(struct kbase_context *kctx) { return 0; }
static inline void __maybe_unused gpu_dvfs_kctx_term(struct kbase_context *kctx) {}
#endif

/* ITMON notifier */
#if IS_ENABLED(CONFIG_EXYNOS_ITMON)
int gpu_itmon_init(struct kbase_device *kbdev);
void gpu_itmon_term(struct kbase_device *kbdev);
#endif

/**
 * pixel_gpu_debugfs_init() - Create a debugfs entry for the Pixel integration
 *
 * @kbdev: Pointer to the GPU device for which to create the debugfs entry
 */
#if IS_ENABLED(CONFIG_DEBUG_FS)
void pixel_gpu_debugfs_init(struct kbase_device *kbdev);
#else
static inline void __maybe_unused pixel_gpu_debugfs_init(struct kbase_device *kbdev) {}
#endif /* CONFIG_DEBUG_FS */


#endif /* _PIXEL_GPU_CONTROL_H_ */
