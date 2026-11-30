// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2019-2023 Sultan Alsawaf <sultan@kerneltoast.com>.
 */

#define pr_fmt(fmt) "simple_lmk: " fmt

#include <linux/freezer.h>
#include <linux/kthread.h>
#include <linux/mm.h>
#include <linux/moduleparam.h>
#include <linux/oom.h>
#include <linux/psi.h>
#include <linux/sched/deadline.h>
#include <linux/sched/mm.h>
#include <linux/sched/signal.h>
#include <linux/sched/task.h>
#include <linux/simple_lmk.h>
#include <linux/sort.h>
#include <linux/swap.h>
#include <linux/vmstat.h>
#include <uapi/linux/sched/types.h>

/* Minimum physical RAM pages to free per reclaim and baseline scarcity floor */
#define MIN_FREE_PAGES (CONFIG_ANDROID_SIMPLE_LMK_MINFREE * (SZ_1M / PAGE_SIZE))

/* Maximum victims tracked per reclaim cycle */
#define MAX_VICTIMS 1024

/* Completion and reaper retry deadline in jiffies */
#define RECLAIM_EXPIRES msecs_to_jiffies(CONFIG_ANDROID_SIMPLE_LMK_TIMEOUT_MSEC)

/*
 * 200 ms PSI tracking window yields a 20 ms rtpoll sampling interval and limits
 * deferred trigger wakeups to 200 ms instead of 1 s.
 */
#define PSI_WINDOW_US (200 * USEC_PER_MSEC)
#define PSI_SOME_THRESHOLD_US (50 * USEC_PER_MSEC)
#define PSI_FULL_THRESHOLD_US (20 * USEC_PER_MSEC)

struct victim_info {
	struct task_struct *tsk;
	struct mm_struct *mm;
	unsigned long size;
};

static struct victim_info victims[MAX_VICTIMS] __cacheline_aligned_in_smp;
static struct task_struct *task_bucket[OOM_SCORE_ADJ_MAX + 1] __cacheline_aligned;
static DECLARE_WAIT_QUEUE_HEAD(oom_waitq);
static DECLARE_WAIT_QUEUE_HEAD(reaper_waitq);
static DECLARE_WAIT_QUEUE_HEAD(oom_notify_waitq);
static DECLARE_COMPLETION(reclaim_done);
static __cacheline_aligned_in_smp DEFINE_RWLOCK(mm_free_lock);
static int nr_victims;
static bool reclaim_active;
static atomic_t needs_reclaim = ATOMIC_INIT(0);
static atomic_t needs_reap = ATOMIC_INIT(0);
static atomic_t nr_killed = ATOMIC_INIT(0);
static atomic_t reclaim_seq = ATOMIC_INIT(0);
static atomic_t last_reclaim_kills = ATOMIC_INIT(0);
static struct psi_trigger *psi_some_trigger;
static struct psi_trigger *psi_full_trigger;

static int victim_cmp(const void *lhs_ptr, const void *rhs_ptr)
{
	const struct victim_info *lhs = lhs_ptr;
	const struct victim_info *rhs = rhs_ptr;

	return cmp_int(rhs->size, lhs->size);
}

static bool zones_below_low_wmark(void)
{
	struct zone *zone;

	for_each_populated_zone(zone) {
		if (zone_page_state(zone, NR_FREE_PAGES) < low_wmark_pages(zone))
			return true;
	}

	return false;
}

/*
 * PSI stall notifications fire on non-scarcity events as well (kswapd aging
 * clean cache, kcompactd defragmentation, cold file workingset reads, or
 * deferred end-of-window triggers). Verify live kernel VM scarcity before
 * killing anything, and size the target to restore hysteresis in one pass.
 */
static unsigned long get_target_pages(bool from_oom, bool full_stall)
{
	unsigned long avail = max(0L, si_mem_available());
	unsigned long target = 0;

	if (from_oom || avail < MIN_FREE_PAGES)
		target = MIN_FREE_PAGES +
			 (avail < MIN_FREE_PAGES ? MIN_FREE_PAGES - avail : 0);

#ifdef CONFIG_SWAP
	if (total_swap_pages > 0) {
		long free_swap = get_nr_swap_pages();
		long swap_floor = total_swap_pages / 10;

		if (free_swap < swap_floor &&
		    (full_stall || avail < MIN_FREE_PAGES * 2 ||
		     (free_swap < total_swap_pages / 20 &&
		      zones_below_low_wmark()))) {
			unsigned long swap_ram_deficit;

			swap_ram_deficit = (unsigned long)(swap_floor -
					   max(0L, free_swap)) >> 2;
			target = max(target, max_t(unsigned long,
						   MIN_FREE_PAGES,
						   swap_ram_deficit));
		}
	}
#endif

	if (!target && full_stall && avail < MIN_FREE_PAGES * 2 &&
	    zones_below_low_wmark())
		target = MIN_FREE_PAGES;

	return target;
}

/*
 * Estimate physical RAM pages released by killing @mm: resident anonymous and
 * shmem pages 1:1, plus 25% of swap entries to conservatively reflect zsmalloc
 * compressed backing pages (~3.2:1 to 4:1 zRAM ratio). Fall back to exact
 * per-CPU sums if fast counters read zero due to per-CPU batch drift.
 */
static unsigned long get_victim_ram_pages(struct mm_struct *mm)
{
	unsigned long pages;

	pages = get_mm_counter(mm, MM_ANONPAGES) +
		get_mm_counter(mm, MM_SHMEMPAGES);
#ifdef CONFIG_SWAP
	pages += get_mm_counter(mm, MM_SWAPENTS) >> 2;
#endif
	if (pages)
		return pages;

	pages = get_mm_counter_sum(mm, MM_ANONPAGES) +
		get_mm_counter_sum(mm, MM_SHMEMPAGES);
#ifdef CONFIG_SWAP
	pages += get_mm_counter_sum(mm, MM_SWAPENTS) >> 2;
#endif
	return pages;
}

static unsigned long find_victims(int *vindex, unsigned long target_pages)
{
	short i, min_adj = OOM_SCORE_ADJ_MAX, max_adj = 0;
	unsigned long pages_found = 0;
	struct task_struct *tsk;

	rcu_read_lock();
	for_each_process(tsk) {
		struct signal_struct *sig = tsk->signal;
		short adj = READ_ONCE(sig->oom_score_adj);

		/*
		 * Target only positive adjs (1..OOM_SCORE_ADJ_MAX), naturally
		 * excluding kthreads, init, root daemons, the foreground app
		 * (adj 0), and tasks already marked OOM_SCORE_ADJ_MIN.
		 */
		if (adj <= 0 || adj > OOM_SCORE_ADJ_MAX ||
		    (sig->flags & SIGNAL_GROUP_EXIT) ||
		    (thread_group_empty(tsk) && (tsk->flags & PF_EXITING)))
			continue;

		get_task_struct(tsk);
		tsk->simple_lmk_next = task_bucket[adj];
		task_bucket[adj] = tsk;

		if (adj > max_adj)
			max_adj = adj;
		if (adj < min_adj)
			min_adj = adj;
	}
	rcu_read_unlock();

	if (!max_adj)
		return 0;

	/* Evaluate buckets from least important (highest adj) downward */
	for (i = max_adj; i >= min_adj; i--) {
		int old_vindex;
		struct task_struct *next;

		tsk = task_bucket[i];
		if (!tsk)
			continue;

		task_bucket[i] = NULL;
		old_vindex = *vindex;

		do {
			struct task_struct *vtsk;
			unsigned long pages;

			next = tsk->simple_lmk_next;

			if (*vindex == MAX_VICTIMS) {
				put_task_struct(tsk);
				continue;
			}

			rcu_read_lock();
			vtsk = find_lock_task_mm(tsk);
			if (!vtsk) {
				rcu_read_unlock();
				put_task_struct(tsk);
				continue;
			}

			if (mm_flags_test(MMF_OOM_SKIP, vtsk->mm) ||
			    mm_flags_test(MMF_SIMPLE_LMK_VICTIM, vtsk->mm)) {
				task_unlock(vtsk);
				rcu_read_unlock();
				put_task_struct(tsk);
				continue;
			}

			pages = get_victim_ram_pages(vtsk->mm);
			if (!pages) {
				task_unlock(vtsk);
				rcu_read_unlock();
				put_task_struct(tsk);
				continue;
			}

			get_task_struct(vtsk);
			task_unlock(vtsk);
			rcu_read_unlock();
			put_task_struct(tsk);

			victims[*vindex].tsk = vtsk;
			victims[*vindex].mm = NULL;
			victims[*vindex].size = pages;
			pages_found += pages;
			(*vindex)++;
		} while ((tsk = next));

		if (*vindex == old_vindex)
			continue;

		/* Prioritize killing larger tasks within the same adj */
		sort(&victims[old_vindex], *vindex - old_vindex,
		     sizeof(*victims), victim_cmp, NULL);

		if (*vindex == MAX_VICTIMS || pages_found >= target_pages) {
			for (i--; i >= min_adj; i--) {
				tsk = task_bucket[i];
				task_bucket[i] = NULL;
				while (tsk) {
					next = tsk->simple_lmk_next;
					put_task_struct(tsk);
					tsk = next;
				}
			}
			break;
		}
	}

	return pages_found;
}

static int process_victims(int vlen, unsigned long target_pages)
{
	unsigned long pages_found = 0;
	int i, nr_to_kill = 0;

	for (i = 0; i < vlen; i++) {
		struct victim_info *victim = &victims[i];

		if (pages_found >= target_pages) {
			put_task_struct(victim->tsk);
			victim->tsk = NULL;
		} else {
			pages_found += victim->size;
			nr_to_kill++;
		}
	}

	return nr_to_kill;
}

static void set_task_rt_prio(struct task_struct *tsk, int priority)
{
	const struct sched_param rt_prio = {
		.sched_priority = priority
	};

	sched_setscheduler_nocheck(tsk, SCHED_RR, &rt_prio);
}

static int scan_and_kill(unsigned long target_pages)
{
	int i, nr_to_kill = 0, nr_found = 0;
	unsigned long pages_found;

	/*
	 * Reset nr_victims so simple_lmk_mm_freed() and the reaper thread stop
	 * inspecting leftover slots from any earlier timed-out reclaim cycle.
	 */
	write_lock(&mm_free_lock);
	nr_victims = 0;
	write_unlock(&mm_free_lock);

	pages_found = find_victims(&nr_found, target_pages);
	if (unlikely(!nr_found)) {
		pr_err_ratelimited("No processes available to kill!\n");
		return 0;
	}

	if (pages_found > target_pages) {
		/* First round trims unneeded tasks from the lowest adj bucket */
		nr_to_kill = process_victims(nr_found, target_pages);

		/*
		 * Sort chosen victims descending by size so larger tasks can
		 * satisfy target_pages with fewer total kills, and so the
		 * reaper unmaps the largest footprints first.
		 */
		sort(victims, nr_to_kill, sizeof(*victims), victim_cmp, NULL);

		/* Second round drops smaller high-adj tasks now redundant */
		nr_to_kill = process_victims(nr_to_kill, target_pages);
	} else {
		sort(victims, nr_found, sizeof(*victims), victim_cmp, NULL);
		nr_to_kill = nr_found;
	}

	/* Arm deterministic completion tracking before dispatching SIGKILL */
	write_lock(&mm_free_lock);
	reinit_completion(&reclaim_done);
	atomic_set(&nr_killed, 0);
	for (i = 0; i < nr_to_kill; i++)
		victims[i].mm = NULL;
	nr_victims = nr_to_kill;
	WRITE_ONCE(reclaim_active, true);
	write_unlock(&mm_free_lock);

	for (i = 0; i < nr_to_kill; i++) {
		static const struct sched_param min_rt_prio = {
			.sched_priority = 1
		};
		struct victim_info *victim = &victims[i];
		struct task_struct *orig_tsk = victim->tsk;
		struct task_struct *t, *vtsk;
		struct mm_struct *mm;
		short adj;

		victim->tsk = NULL;

		rcu_read_lock();
		vtsk = find_lock_task_mm(orig_tsk);
		if (!vtsk) {
			rcu_read_unlock();
			put_task_struct(orig_tsk);
			if (atomic_inc_return_relaxed(&nr_killed) == nr_to_kill)
				complete(&reclaim_done);
			continue;
		}

		mm = vtsk->mm;
		if (mm_flags_test(MMF_OOM_SKIP, mm) ||
		    mm_flags_test_and_set(MMF_SIMPLE_LMK_VICTIM, mm)) {
			task_unlock(vtsk);
			rcu_read_unlock();
			put_task_struct(orig_tsk);
			if (atomic_inc_return_relaxed(&nr_killed) == nr_to_kill)
				complete(&reclaim_done);
			continue;
		}

		/*
		 * Publish mm under task_lock(vtsk) while vtsk->mm is non-NULL
		 * (mm_users >= 1). exit_mm() must acquire task_lock(vtsk)
		 * before mmput(), guaranteeing victims[i].mm is visible before
		 * __mmput() can reach simple_lmk_mm_freed().
		 */
		WRITE_ONCE(victim->mm, mm);
		adj = READ_ONCE(vtsk->signal->oom_score_adj);
		get_task_struct(vtsk);
		task_unlock(vtsk);
		rcu_read_unlock();
		put_task_struct(orig_tsk);

		pr_info("Killing %s with adj %d to free %lu KiB\n", vtsk->comm,
			adj, victim->size << (PAGE_SHIFT - 10));

		do_send_sig_info(SIGKILL, SEND_SIG_PRIV, vtsk, PIDTYPE_TGID);
		WRITE_ONCE(vtsk->signal->oom_score_adj, OOM_SCORE_ADJ_MIN);

		/*
		 * Grant emergency memory reserves and elevate every thread in
		 * the group to SCHED_RR priority 1 so whichever thread drops
		 * the final mm reference completes exit_mmap() promptly.
		 */
		rcu_read_lock();
		for_each_thread(vtsk, t) {
			set_tsk_thread_flag(t, TIF_MEMDIE);
			if (!dl_task(t))
				sched_setscheduler_nocheck(t, SCHED_RR,
							   &min_rt_prio);
		}
		rcu_read_unlock();

		thaw_process(vtsk);
		set_cpus_allowed_ptr(vtsk, cpu_possible_mask);
		put_task_struct(vtsk);
	}

	atomic_set_release(&needs_reap, 1);
	wake_up_interruptible(&reaper_waitq);

	if (!wait_for_completion_timeout(&reclaim_done, RECLAIM_EXPIRES))
		pr_info("Timeout hit waiting for victims to die, proceeding\n");

	write_lock(&mm_free_lock);
	WRITE_ONCE(reclaim_active, false);
	write_unlock(&mm_free_lock);

	return nr_to_kill;
}

static bool psi_event_pending(void)
{
	return READ_ONCE(psi_some_trigger->event) ||
	       READ_ONCE(psi_full_trigger->event);
}

static int simple_lmk_reclaim_thread(void *data)
{
	set_task_rt_prio(current, MAX_RT_PRIO - 1);
	set_freezable();

	while (!kthread_should_stop()) {
		bool from_oom, full_stall;
		unsigned long target;
		int killed;

		wait_event_freezable(oom_waitq,
				     psi_event_pending() ||
				     atomic_read_acquire(&needs_reclaim) ||
				     kthread_should_stop());
		if (kthread_should_stop())
			break;

		do {
			full_stall = xchg(&psi_full_trigger->event, 0) != 0;
			xchg(&psi_some_trigger->event, 0);
			from_oom = atomic_xchg(&needs_reclaim, 0) != 0;

			target = get_target_pages(from_oom, full_stall);
			if (!target)
				break;

			killed = scan_and_kill(target);
			atomic_set(&last_reclaim_kills, killed);
			atomic_inc_return_release(&reclaim_seq);
			wake_up_all(&oom_notify_waitq);
		} while (killed > 0 &&
			 (unsigned long)max(0L, si_mem_available()) < MIN_FREE_PAGES &&
			 !kthread_should_stop());
	}

	return 0;
}

static struct mm_struct *next_reap_victim(int *cursor, bool force)
{
	struct mm_struct *mm = NULL;
	bool should_retry = false;
	int i, count;

	/* Hold write_lock so simple_lmk_mm_freed() cannot let an mm vanish */
	write_lock(&mm_free_lock);
	count = nr_victims;
	for (i = 0; i < count; i++, mm = NULL) {
		int idx = (*cursor + i) % count;

		mm = READ_ONCE(victims[idx].mm);
		if (!mm || mm_flags_test(MMF_OOM_SKIP, mm))
			continue;

		if (!mmap_read_trylock(mm)) {
			if (force)
				mm_flags_set(MMF_OOM_SKIP, mm);
			else
				should_retry = true;
			continue;
		}

		/*
		 * Re-check MMF_OOM_SKIP under mmap_read_lock: exit_mmap() sets
		 * MMF_OOM_SKIP and acquires mmap_write_lock() before tearing
		 * down page tables or reaching simple_lmk_mm_freed(), so a
		 * non-skipped mm stays valid until mmap_read_unlock().
		 */
		if (!mm_flags_test(MMF_OOM_SKIP, mm)) {
			*cursor = (idx + 1) % count;
			break;
		}
		mmap_read_unlock(mm);
	}

	if (!mm) {
		*cursor = 0;
		if (should_retry)
			mm = ERR_PTR(-EAGAIN);
		else if (!reclaim_active)
			nr_victims = 0;
	}
	write_unlock(&mm_free_lock);

	return mm;
}

static void reap_victims(void)
{
	unsigned long deadline = 0;
	struct mm_struct *mm;
	bool force = false;
	int cursor = 0;

	while ((mm = next_reap_victim(&cursor, force))) {
		if (IS_ERR(mm)) {
			if (!deadline) {
				deadline = jiffies + RECLAIM_EXPIRES;
			} else if (time_after_eq(jiffies, deadline)) {
				force = true;
				deadline = 0;
			}
			schedule_timeout_uninterruptible(1);
			continue;
		}

		if (__oom_reap_task_mm(mm)) {
			mm_flags_set(MMF_OOM_SKIP, mm);
		} else if (!deadline) {
			deadline = jiffies + RECLAIM_EXPIRES;
		} else if (time_after_eq(jiffies, deadline)) {
			mm_flags_set(MMF_OOM_SKIP, mm);
		}

		mmap_read_unlock(mm);

		/* Sleep one jiffy only after a full sweep wraps around */
		if (!cursor && deadline && !force)
			schedule_timeout_uninterruptible(1);
		else
			cond_resched();
	}
}

static int simple_lmk_reaper_thread(void *data)
{
	set_task_rt_prio(current, MAX_RT_PRIO - 2);
	set_freezable();

	while (!kthread_should_stop()) {
		wait_event_freezable(reaper_waitq,
				     atomic_cmpxchg_acquire(&needs_reap, 1, 0) ||
				     kthread_should_stop());
		if (kthread_should_stop())
			break;
		reap_victims();
	}

	return 0;
}

void simple_lmk_mm_freed(struct mm_struct *mm)
{
	int i;

	if (!mm_flags_test(MMF_SIMPLE_LMK_VICTIM, mm))
		return;

	read_lock(&mm_free_lock);
	for (i = 0; i < nr_victims; i++) {
		if (READ_ONCE(victims[i].mm) == mm) {
			WRITE_ONCE(victims[i].mm, NULL);
			if (reclaim_active &&
			    atomic_inc_return_relaxed(&nr_killed) == nr_victims)
				complete(&reclaim_done);
			break;
		}
	}
	read_unlock(&mm_free_lock);
}

static int simple_lmk_oom_notify(struct notifier_block *self,
				 unsigned long val, void *data)
{
	unsigned long *freed = data;
	int seq = atomic_read_acquire(&reclaim_seq);

	if (!READ_ONCE(reclaim_active)) {
		atomic_set(&last_reclaim_kills, 0);
		atomic_set_release(&needs_reclaim, 1);
		wake_up_interruptible(&oom_waitq);
	}

	wait_event_timeout(oom_notify_waitq,
			   atomic_read_acquire(&reclaim_seq) != seq,
			   RECLAIM_EXPIRES);

	if (READ_ONCE(reclaim_active) || atomic_read(&last_reclaim_kills) > 0)
		*freed = 1;

	return NOTIFY_OK;
}

static struct notifier_block simple_lmk_oom_nb = {
	.notifier_call = simple_lmk_oom_notify,
};

static struct psi_trigger *simple_lmk_create_psi_trigger(const char *type,
							 unsigned long thresh_us)
{
	bool need_rtpoll_worker = false;
	struct psi_trigger *t;
	char buf[48];
	int ret;

	snprintf(buf, sizeof(buf), "%s %lu %lu", type, thresh_us,
		 (unsigned long)PSI_WINDOW_US);
	t = psi_trigger_create(&psi_system, buf, PSI_MEM, NULL, NULL,
			       &need_rtpoll_worker);
	if (IS_ERR(t))
		return t;

	if (need_rtpoll_worker) {
		ret = psi_trigger_create_rtpoll_worker(&psi_system);
		if (ret) {
			psi_trigger_destroy(t);
			return ERR_PTR(ret);
		}
	}

	psi_trigger_set_waitq(t, &oom_waitq);
	return t;
}

/* Initialize Simple LMK when Android userspace writes to minfree */
static int simple_lmk_init_set(const char *val, const struct kernel_param *kp)
{
	static atomic_t init_done = ATOMIC_INIT(0);
	struct task_struct *reaper_thread = NULL;
	struct task_struct *reclaim_thread = NULL;
	int ret;

	if (atomic_cmpxchg(&init_done, 0, 1))
		return 0;

	psi_some_trigger = simple_lmk_create_psi_trigger("some",
							 PSI_SOME_THRESHOLD_US);
	if (IS_ERR(psi_some_trigger)) {
		ret = PTR_ERR(psi_some_trigger);
		psi_some_trigger = NULL;
		goto err;
	}

	psi_full_trigger = simple_lmk_create_psi_trigger("full",
							 PSI_FULL_THRESHOLD_US);
	if (IS_ERR(psi_full_trigger)) {
		ret = PTR_ERR(psi_full_trigger);
		psi_full_trigger = NULL;
		goto err;
	}

	reaper_thread = kthread_run(simple_lmk_reaper_thread, NULL,
				    "simple_lmkd_reaper");
	if (IS_ERR(reaper_thread)) {
		ret = PTR_ERR(reaper_thread);
		reaper_thread = NULL;
		goto err;
	}

	reclaim_thread = kthread_run(simple_lmk_reclaim_thread, NULL,
				     "simple_lmkd");
	if (IS_ERR(reclaim_thread)) {
		ret = PTR_ERR(reclaim_thread);
		reclaim_thread = NULL;
		goto err;
	}

	ret = register_oom_notifier(&simple_lmk_oom_nb);
	if (ret)
		goto err;

	return 0;

err:
	if (reclaim_thread)
		kthread_stop(reclaim_thread);
	if (reaper_thread)
		kthread_stop(reaper_thread);
	if (psi_full_trigger) {
		psi_trigger_destroy(psi_full_trigger);
		psi_full_trigger = NULL;
	}
	if (psi_some_trigger) {
		psi_trigger_destroy(psi_some_trigger);
		psi_some_trigger = NULL;
	}
	atomic_set(&init_done, 0);
	return ret;
}

static const struct kernel_param_ops simple_lmk_init_ops = {
	.set = simple_lmk_init_set
};

/* Needed to prevent Android from thinking there's no LMK and thus rebooting */
#undef MODULE_PARAM_PREFIX
#define MODULE_PARAM_PREFIX "lowmemorykiller."
module_param_cb(minfree, &simple_lmk_init_ops, NULL, 0200);
