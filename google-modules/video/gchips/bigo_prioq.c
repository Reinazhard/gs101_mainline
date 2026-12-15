// SPDX-License-Identifier: GPL-2.0-only
/*
 * Priority queue and direct HW handoff for BigOcean
 *
 * Copyright 2021 Google LLC.
 *
 * Author: Ruofei Ma <ruofeim@google.com>
 */

#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/workqueue.h>

#include "bigo_io.h"
#include "bigo_prioq.h"
#include "bigo_perf_stat.h"

static struct bigo_job *dequeue_prioq_locked(struct bigo_core *core)
{
	int high_prio;
	struct list_head *queue;
	struct bigo_job *j;

	high_prio = ffs(core->prioq.bitmap) - 1;
	if (high_prio < 0)
		return NULL;

	queue = &core->prioq.queue[high_prio];
	j = list_first_entry_or_null(queue, struct bigo_job, list);
	if (j) {
		list_del_init(&j->list);
		if (list_empty(queue))
			__clear_bit(high_prio, &core->prioq.bitmap);
	}
	return j;
}

static bool clear_job_from_prioq_locked(struct bigo_core *core,
					struct bigo_inst *inst)
{
	struct bigo_job *job = &inst->job;

	if (list_empty(&job->list))
		return false;

	list_del_init(&job->list);
	if (list_empty(&core->prioq.queue[job->prio]))
		__clear_bit(job->prio, &core->prioq.bitmap);
	return true;
}

int bigo_acquire_hw(struct bigo_core *core, struct bigo_inst *inst)
{
	struct bigo_job *job = &inst->job;
	int prio;
	long ret;

	spin_lock(&core->prioq.lock);
	bigo_perf_cnt_inc(BIGO_CNT_PRIOQ_LOCK);
	if (unlikely(core->removing)) {
		spin_unlock(&core->prioq.lock);
		return -ENODEV;
	}
	if (likely(!core->hw_busy)) {
		core->hw_busy = true;
		spin_unlock(&core->prioq.lock);
		return 0;
	}

	if (unlikely(!list_empty(&job->list))) {
		spin_unlock(&core->prioq.lock);
		return -EINVAL;
	}

	prio = clamp_val(READ_ONCE(inst->priority), 0, BO_MAX_PRIO - 1);
	job->prio = prio;
	job->hw_granted = false;
	job->aborted = false;
	list_add_tail(&job->list, &core->prioq.queue[prio]);
	__set_bit(prio, &core->prioq.bitmap);
	spin_unlock(&core->prioq.lock);

	ret = wait_event_timeout(inst->job_wait,
				 READ_ONCE(job->hw_granted) ||
				 READ_ONCE(job->aborted),
				 msecs_to_jiffies(JOB_COMPLETE_TIMEOUT_MS * 16));
	if (unlikely(!ret)) {
		bool granted;

		spin_lock(&core->prioq.lock);
		bigo_perf_cnt_inc(BIGO_CNT_PRIOQ_LOCK);
		clear_job_from_prioq_locked(core, inst);
		granted = job->hw_granted;
		spin_unlock(&core->prioq.lock);
		if (granted)
			bigo_release_hw(core);
		return -ETIMEDOUT;
	}

	if (unlikely(READ_ONCE(job->aborted)))
		return -ENODEV;

	return 0;
}

void bigo_release_hw(struct bigo_core *core)
{
	struct bigo_job *next;
	bool idle = false;

	spin_lock(&core->prioq.lock);
	bigo_perf_cnt_inc(BIGO_CNT_PRIOQ_LOCK);
	if (likely(!core->removing))
		next = dequeue_prioq_locked(core);
	else
		next = NULL;

	if (next) {
		struct bigo_inst *next_inst =
			container_of(next, struct bigo_inst, job);

		/* Direct HW ownership handoff: hw_busy stays true. */
		WRITE_ONCE(next->hw_granted, true);
		wake_up(&next_inst->job_wait);
	} else {
		WRITE_ONCE(core->hw_busy, false);
		WRITE_ONCE(core->last_job_jiffies, jiffies);
		idle = true;
		if (unlikely(core->removing))
			wake_up_all(&core->hw_idle_wq);
	}
	spin_unlock(&core->prioq.lock);

	if (idle && !READ_ONCE(core->removing) &&
	    !delayed_work_pending(&core->idle_work))
		schedule_delayed_work(&core->idle_work,
				      msecs_to_jiffies(1000));
}

void bigo_abort_prioq(struct bigo_core *core)
{
	struct bigo_job *j;

	spin_lock(&core->prioq.lock);
	bigo_perf_cnt_inc(BIGO_CNT_PRIOQ_LOCK);
	core->removing = true;
	while ((j = dequeue_prioq_locked(core)) != NULL) {
		struct bigo_inst *inst = container_of(j, struct bigo_inst, job);

		WRITE_ONCE(j->aborted, true);
		wake_up(&inst->job_wait);
	}
	spin_unlock(&core->prioq.lock);
}

bool clear_job_from_prioq(struct bigo_core *core, struct bigo_inst *inst)
{
	bool found;

	if (!core || !inst)
		return false;

	spin_lock(&core->prioq.lock);
	bigo_perf_cnt_inc(BIGO_CNT_PRIOQ_LOCK);
	found = clear_job_from_prioq_locked(core, inst);
	spin_unlock(&core->prioq.lock);
	return found;
}
