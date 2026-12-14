// SPDX-License-Identifier: GPL-2.0-only
/*
 * Priority queue impletation with BigOcean
 *
 * Copyright 2021 Google LLC.
 *
 * Author: Ruofei Ma <ruofeim@google.com>
 */

#include <linux/kthread.h>
#include <linux/module.h>

#include "bigo_prioq.h"
#include "bigo_perf_stat.h"

int enqueue_prioq(struct bigo_core *core, struct bigo_inst *inst)
{
	struct bigo_job *job;
	int prio;

	if (!core || !inst)
		return -EINVAL;

	job = &inst->job;
	spin_lock(&core->prioq.lock);
	bigo_perf_cnt_inc(BIGO_CNT_PRIOQ_LOCK);

	if (!list_empty(&job->list)) {
		spin_unlock(&core->prioq.lock);
		return -EINVAL;
	}

	prio = clamp_val(READ_ONCE(inst->priority), 0, BO_MAX_PRIO - 1);
	job->prio = prio;
	list_add_tail(&job->list, &core->prioq.queue[prio]);
	__set_bit(prio, &core->prioq.bitmap);
	spin_unlock(&core->prioq.lock);

	bigo_perf_cnt_inc(BIGO_CNT_WORKER_WAKE);
	wake_up(&core->worker);
	return 0;
}

bool dequeue_prioq(struct bigo_core *core, struct bigo_job **job,
			bool *should_stop)
{
	int high_prio;
	struct bigo_job *j = NULL;
	struct list_head *queue;

	if (!core || !job || !should_stop)
		return false;

	*should_stop = false;
	if (kthread_should_stop()) {
		*should_stop = true;
		return true;
	}

	spin_lock(&core->prioq.lock);
	bigo_perf_cnt_inc(BIGO_CNT_PRIOQ_LOCK);
	high_prio = ffs(core->prioq.bitmap) - 1;
	if (high_prio < 0)
		goto exit;

	queue = &core->prioq.queue[high_prio];
	j = list_first_entry_or_null(queue, struct bigo_job, list);
	if (j) {
		list_del_init(&j->list);
		if (list_empty(queue))
			__clear_bit(high_prio, &core->prioq.bitmap);
	}

exit:
	spin_unlock(&core->prioq.lock);
	*job = j;
	return *job != NULL;
}

bool clear_job_from_prioq(struct bigo_core *core, struct bigo_inst *inst)
{
	struct bigo_job *job;
	bool found = false;

	if (!core || !inst)
		return false;

	job = &inst->job;
	spin_lock(&core->prioq.lock);
	bigo_perf_cnt_inc(BIGO_CNT_PRIOQ_LOCK);
	if (!list_empty(&job->list)) {
		list_del_init(&job->list);
		if (list_empty(&core->prioq.queue[job->prio]))
			__clear_bit(job->prio, &core->prioq.bitmap);
		found = true;
	}
	spin_unlock(&core->prioq.lock);
	return found;
}

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Ruofei Ma <ruofeim@google.com>");
