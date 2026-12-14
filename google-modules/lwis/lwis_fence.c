// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google LWIS Fence
 *
 * Copyright (c) 2022 Google, LLC
 */

#include <linux/dev_printk.h>
#include <linux/errno.h>
#include <linux/container_of.h>
#include <linux/err.h>
#include <linux/anon_inodes.h>
#include <linux/file.h>
#include <linux/irq_work.h>
#include <linux/mm.h>
#include <linux/poll.h>
#include <linux/dma-fence.h>
#include <linux/sync_file.h>
#include <linux/types.h>

#include "lwis_commands.h"
#include "lwis_fence.h"
#include "lwis_transaction.h"
#include "lwis_debug.h"

bool lwis_fence_debug;
module_param(lwis_fence_debug, bool, 0644);

/*
 *  lwis_fence_release: Closing an instance of a LWIS fence
 */
static int lwis_fence_file_release(struct inode *node, struct file *fp)
{
	struct lwis_fence *lwis_fence = fp->private_data;

	dma_fence_put(&lwis_fence->dma_fence);
	return 0;
}

/*
 *  dma_to_lwis_fence_status: Gets the DMA fence status and convert it back to
 *  LWIS fence status API.
 */
static int dma_to_lwis_fence_status(int dma_fence_status)
{
	/* Coming from the dma_fence_get_status doc. */
	switch (dma_fence_status) {
	case LWIS_FENCE_STATUS_NOT_SIGNALED:
		return LWIS_FENCE_V0_STATUS_NOT_SIGNALED;
	case LWIS_FENCE_STATUS_SUCCESSFULLY_SIGNALED:
		return 0;
	default:
		return dma_fence_status == -ECANCELED ? 1 : dma_fence_status;
	}
}

/*
 *  lwis_fence_get_status: Read the LWIS fence's status
 */
static ssize_t lwis_fence_read_status_legacy(struct file *fp, char __user *user_buffer, size_t len,
					     loff_t *offset)
{
	int status = 0;
	struct lwis_fence *lwis_fence = fp->private_data;

	if (!lwis_fence)
		return -EFAULT;

	if (*offset < 0 || *offset >= sizeof(status))
		return 0;

	len = min_t(size_t, len, sizeof(status) - *offset);

	if (WARN_ON(!lwis_fence->legacy_lwis_fence)) {
		if (lwis_fence->lwis_top_dev)
			dev_err(lwis_fence->lwis_top_dev->dev,
				"Not using legacy fence. This must be a bug.");
		else
			pr_err("Not using legacy fence. This must be a bug.\n");
		return -EBADFD;
	}
	status = dma_to_lwis_fence_status(dma_fence_get_status(&lwis_fence->dma_fence));
	if (copy_to_user((void __user *)user_buffer, (const char *)&status + *offset, len))
		return -EFAULT;

	*offset += len;
	return len;
}

/*
 *  lwis_status_to_errno: Gets a LWIS fence status and converts it to an errno value.
 */
static int lwis_status_to_errno(int lwis_fence_status)
{
	if (lwis_fence_status == 1) {
		return -ECANCELED;
	} else if (lwis_fence_status > 0) {
		/* If we got any other C++ canonical error value, lets convert it to an error. */
		return -ERANGE;
	} else {
		return lwis_fence_status;
	}
}

/*
 *  lwis_fence_write_status: Signal fence with the error code from user
 */
static ssize_t lwis_fence_write_status(struct file *fp, const char __user *user_buffer, size_t len,
				       loff_t *offset)
{
	int ret = 0;
	int status = 0;
	int errno;
	struct lwis_fence *lwis_fence = fp->private_data;

	if (!lwis_fence)
		return -EFAULT;

	if (len != sizeof(status)) {
		if (lwis_fence->lwis_top_dev)
			dev_err(lwis_fence->lwis_top_dev->dev,
				"Signal lwis_fence %p with incorrect buffer length\n", lwis_fence);
		return -EINVAL;
	}

	if (copy_from_user(&status, (void __user *)user_buffer, len)) {
		if (lwis_fence->lwis_top_dev)
			dev_err(lwis_fence->lwis_top_dev->dev,
				"Failed to copy all the status from user space\n");
		return -EFAULT;
	}

	if (lwis_fence->legacy_lwis_fence) {
		if (status == LWIS_FENCE_V0_STATUS_NOT_SIGNALED) {
			if (lwis_fence->lwis_top_dev)
				dev_err(lwis_fence->lwis_top_dev->dev,
					"Cannot signal lwis_fence with 'not signaled' status.");
			return -EINVAL;
		}
		errno = lwis_status_to_errno(status);
	} else {
		errno = status;
	}

	if (errno > 0 || errno < -MAX_ERRNO) {
		if (lwis_fence->lwis_top_dev)
			dev_err(lwis_fence->lwis_top_dev->dev,
				"Wrong errno=%d value. lwis_fence must be signaled with errno values.",
				errno);
		return -EINVAL;
	}

	ret = lwis_dma_fence_signal_with_status(&lwis_fence->dma_fence, errno);
	if (ret)
		return ret;

	return len;
}

/*
 *  lwis_fence_poll: Poll status function of LWIS fence
 */
static unsigned int lwis_fence_poll_legacy(struct file *fp, poll_table *wait)
{
	struct lwis_fence *lwis_fence = fp->private_data;

	if (!lwis_fence)
		return POLLERR;

	poll_wait(fp, &lwis_fence->status_wait_queue, wait);

	return dma_fence_is_signaled(&lwis_fence->dma_fence) ? POLLIN : 0;
}

static struct dma_fence_ops lwis_fence_dma_fence_ops;

int lwis_dma_fence_signal_with_status(struct dma_fence *fence, int errno)
{
	unsigned long flags;
	bool is_lwis_legacy = false;
	u64 perf_start = lwis_perf_now();

	if (errno > 0 || errno < -MAX_ERRNO)
		return -EINVAL;

	dma_fence_lock_irqsave(fence, flags);
	if (dma_fence_is_signaled_locked(fence)) {
		dma_fence_unlock_irqrestore(fence, flags);
		return -EINVAL;
	}

	if (errno != 0)
		dma_fence_set_error(fence, errno);

	if (rcu_access_pointer(fence->ops) == &lwis_fence_dma_fence_ops) {
		struct lwis_fence *lwis_fence =
			container_of(fence, struct lwis_fence, dma_fence);

		is_lwis_legacy = lwis_fence->legacy_lwis_fence;
	}

	dma_fence_signal_locked(fence);
	dma_fence_unlock_irqrestore(fence, flags);
	lwis_perf_record_lat(LWIS_PERF_LAT_FENCE_SIG, lwis_perf_now() - perf_start);

	if (unlikely(is_lwis_legacy)) {
		struct lwis_fence *lwis_fence =
			container_of(fence, struct lwis_fence, dma_fence);

		wake_up_interruptible(&lwis_fence->status_wait_queue);
	}

	return 0;
}

int lwis_dma_fence_get_status_lockless(struct dma_fence *fence)
{
	if (!dma_fence_test_signaled_flag(fence))
		return 0;
	smp_rmb();
	return READ_ONCE(fence->error) ?: 1;
}

static const char *lwis_fence_get_driver_name(struct dma_fence *fence)
{
	return "lwis";
}

static const char *lwis_fence_get_timeline_name(struct dma_fence *fence)
{
	return "unbound";
}

static void lwis_dma_fence_release(struct dma_fence *fence)
{
	struct lwis_fence *lwis_fence = container_of(fence, struct lwis_fence, dma_fence);

	BUILD_BUG_ON(offsetof(struct lwis_fence, dma_fence) != 0);
	if (lwis_fence->lwis_top_dev)
		lwis_debug_dev_info(lwis_fence->lwis_top_dev->dev, "Releasing lwis_fence %p",
				    lwis_fence);

	dma_fence_free(fence);
}

static struct dma_fence_ops lwis_fence_dma_fence_ops = {
	.get_driver_name = lwis_fence_get_driver_name,
	.get_timeline_name = lwis_fence_get_timeline_name,
	.release = lwis_dma_fence_release,
};

static struct lwis_fence *fence_create(struct lwis_device *lwis_dev)
{
	struct lwis_fence *new_fence;

	/* Allocate a new instance of lwis_fence struct */
	new_fence = kzalloc_obj(*new_fence);
	if (!new_fence)
		return ERR_PTR(-ENOMEM);

	spin_lock_init(&new_fence->lock);
	init_waitqueue_head(&new_fence->status_wait_queue);
	new_fence->lwis_top_dev = lwis_dev->top_dev;

	/* Init DMA fence; each fence owns a unique context so seqno 1 suffices. */
	dma_fence_init64(&new_fence->dma_fence, &lwis_fence_dma_fence_ops, &new_fence->lock,
			 dma_fence_context_alloc(1), 1);

	return new_fence;
}

static const struct file_operations fence_file_ops = {
	.owner = THIS_MODULE,
	.release = lwis_fence_file_release,
	.write = lwis_fence_write_status,
};

struct lwis_fence_fds lwis_fence_create(struct lwis_device *lwis_dev)
{
	struct lwis_fence *new_fence;
	struct sync_file *sync_file = NULL;
	int fd, signal_fd;
	int ret;

	new_fence = fence_create(lwis_dev);
	if (IS_ERR(new_fence)) {
		return (struct lwis_fence_fds){
			.error = PTR_ERR(new_fence),
			.fd = -1,
			.signal_fd = -1,
		};
	}

	new_fence->legacy_lwis_fence = false;

	/* Open DMA fence fd for the new fence */
	ret = get_unused_fd_flags(O_CLOEXEC);
	if (ret < 0)
		goto error;

	fd = ret;
	sync_file = sync_file_create(&new_fence->dma_fence);
	if (sync_file == NULL) {
		ret = -ENOMEM;
		goto error_put_fd;
	}

	/* Open LWIS fd for the new fence */
	ret = anon_inode_getfd("lwis_fence_file", &fence_file_ops, new_fence, O_RDWR | O_CLOEXEC);
	if (ret < 0)
		goto error_put_sync_file;

	signal_fd = ret;

	/* We install the sync_file only after we know there won't be errors. */
	fd_install(fd, sync_file->file);

	lwis_debug_dev_info(lwis_dev->dev, "new lwis_fence=%p created fd=%d signal_fd=%d",
			    new_fence, fd, signal_fd);
	return (struct lwis_fence_fds){
		.error = 0,
		.fd = fd,
		.signal_fd = signal_fd,
	};

error_put_sync_file:
	fput(sync_file->file);
error_put_fd:
	put_unused_fd(fd);
error:
	dma_fence_put(&new_fence->dma_fence);
	dev_err(lwis_dev->dev, "Failed to create a new file instance for lwis_fence\n");
	return (struct lwis_fence_fds){
		.error = ret,
		.fd = -1,
		.signal_fd = -1,
	};
}

static const struct file_operations fence_file_ops_legacy = {
	.owner = THIS_MODULE,
	.release = lwis_fence_file_release,
	.read = lwis_fence_read_status_legacy,
	.write = lwis_fence_write_status,
	.poll = lwis_fence_poll_legacy,
};

struct lwis_fence_fds lwis_fence_legacy_create(struct lwis_device *lwis_dev)
{
	struct lwis_fence *new_fence;
	int fd_or_err;

	new_fence = fence_create(lwis_dev);
	if (IS_ERR(new_fence)) {
		return (struct lwis_fence_fds){
			.error = PTR_ERR(new_fence),
			.fd = -1,
			.signal_fd = -1,
		};
	}

	new_fence->legacy_lwis_fence = true;

	/* Open a new fd for the new fence */
	fd_or_err = anon_inode_getfd("lwis_fence_file", &fence_file_ops_legacy, new_fence,
				     O_RDWR | O_CLOEXEC);
	if (fd_or_err < 0) {
		dma_fence_put(&new_fence->dma_fence);
		dev_err(lwis_dev->dev, "Failed to create a new file instance for lwis_fence\n");
		return (struct lwis_fence_fds){
			.error = fd_or_err,
			.fd = -1,
			.signal_fd = -1,
		};
	}

	lwis_debug_dev_info(lwis_dev->dev, "legacy lwis_fence created new LWIS fence fd: %d",
			    fd_or_err);
	return (struct lwis_fence_fds){
		.error = 0,
		.fd = fd_or_err,
		.signal_fd = -1,
	};
}

static struct dma_fence *lwis_fence_get_legacy(int fd)
{
	struct file *fence_fp;
	struct lwis_fence *fence;

	fence_fp = fget(fd);
	if (fence_fp == NULL)
		return ERR_PTR(-EEXIST);

	if (fence_fp->f_op != &fence_file_ops_legacy) {
		fput(fence_fp);
		return ERR_PTR(-EINVAL);
	}

	fence = fence_fp->private_data;

	dma_fence_get(&fence->dma_fence);

	fput(fence_fp);

	return &fence->dma_fence;
}

struct dma_fence *lwis_dma_fence_get(int fd)
{
	struct dma_fence *dma_fence;

	dma_fence = sync_file_get_fence(fd);
	if (unlikely(dma_fence == NULL)) {
		/* If we don't have it, lets try older versions. */
		return lwis_fence_get_legacy(fd);
	}

	return dma_fence;
}

void lwis_fence_signal_transaction_cb(struct dma_fence *dma_fence, struct dma_fence_cb *cb)
{
	struct lwis_pending_transaction_id *pending_transaction =
		container_of(cb, struct lwis_pending_transaction_id, fence_cb);

	lwis_transaction_fence_trigger(pending_transaction->owner, dma_fence,
				       pending_transaction->id);
}

int lwis_prepare_transaction_fences_unlocked(struct lwis_client *client,
					     struct lwis_transaction *transaction,
					     struct lwis_prepared_triggers *prep)
{
	struct lwis_transaction_info *info;
	struct lwis_device *lwis_dev;
	int i, ret;

	if (!transaction || !client)
		return -EINVAL;

	info = &transaction->info;
	lwis_dev = client->lwis_dev;

	ret = lwis_add_completion_fences_to_transaction(client, transaction);
	if (ret)
		return ret;

	if (!lwis_triggered_by_condition(transaction))
		return 0;

	lwis_perf_inc(LWIS_PERF_CNT_FENCE_COND_MEMSET);
	memset(prep, 0, sizeof(*prep));

	if (info->trigger_condition.num_nodes > LWIS_TRIGGER_NODES_MAX_NUM) {
		dev_err(lwis_dev->dev,
			"Trigger condition contains %lu node, more than the limit of %d\n",
			info->trigger_condition.num_nodes, LWIS_TRIGGER_NODES_MAX_NUM);
		return -EINVAL;
	}

	for (i = 0; i < info->trigger_condition.num_nodes; i++) {
		if (info->trigger_condition.trigger_nodes[i].type == LWIS_TRIGGER_EVENT) {
			struct lwis_transaction_trigger_event *event =
				&info->trigger_condition.trigger_nodes[i].event;
			struct lwis_transaction *weak_tx;

			weak_tx = lwis_transaction_alloc(GFP_KERNEL);
			if (!weak_tx) {
				ret = -ENOMEM;
				goto err_cleanup;
			}
			lwis_perf_inc(LWIS_PERF_CNT_FENCE_WEAK_TX);
			prep->nodes[i].weak_tx = weak_tx;

			if (event->precondition_fence_fd >= 0) {
				struct dma_fence *fence =
					lwis_dma_fence_get(event->precondition_fence_fd);

				if (IS_ERR_OR_NULL(fence)) {
					dev_err(lwis_dev->dev, "Unable to get fence with fd=%d\n",
						event->precondition_fence_fd);
					ret = -EBADF;
					goto err_cleanup;
				}
				dma_fence_enable_signaling(fence);
				prep->nodes[i].fence = fence;
			}
		} else {
			int fence_fd = info->trigger_condition.trigger_nodes[i].fence_fd;
			struct lwis_pending_transaction_id *pend_id;
			struct dma_fence *fence;

			pend_id = kmalloc_obj(*pend_id, GFP_KERNEL);
			if (!pend_id) {
				ret = -ENOMEM;
				goto err_cleanup;
			}

			fence = lwis_dma_fence_get(fence_fd);
			if (IS_ERR_OR_NULL(fence)) {
				kfree(pend_id);
				dev_err(lwis_dev->dev, "Unable to get fence with error fd=%d\n",
					fence_fd);
				ret = -EBADF;
				goto err_cleanup;
			}

			pend_id->fence = fence;
			pend_id->owner = client;
			prep->nodes[i].pend_id = pend_id;
		}
	}

	return 0;

err_cleanup:
	lwis_cleanup_prepared_triggers(transaction, prep);
	return ret;
}

void lwis_cleanup_prepared_triggers(struct lwis_transaction *transaction,
				    struct lwis_prepared_triggers *prep)
{
	int i;

	if (!lwis_triggered_by_condition(transaction))
		return;

	for (i = 0; i < transaction->info.trigger_condition.num_nodes; i++) {
		if (transaction->info.trigger_condition.trigger_nodes[i].type ==
		    LWIS_TRIGGER_EVENT) {
			if (prep->nodes[i].fence) {
				dma_fence_put(prep->nodes[i].fence);
				prep->nodes[i].fence = NULL;
			}
			lwis_transaction_free_obj(prep->nodes[i].weak_tx);
			prep->nodes[i].weak_tx = NULL;
		} else if (prep->nodes[i].pend_id) {
			dma_fence_put(prep->nodes[i].pend_id->fence);
			kfree(prep->nodes[i].pend_id);
			prep->nodes[i].pend_id = NULL;
		}
	}
}

bool lwis_triggered_by_condition(struct lwis_transaction *transaction)
{
	return (transaction->info.trigger_condition.num_nodes > 0);
}

bool lwis_event_triggered_condition_ready(struct lwis_transaction *transaction,
					  struct lwis_transaction *weak_transaction,
					  int64_t event_id, int64_t event_counter)
{
	int32_t operator_type;
	size_t all_signaled;
	struct lwis_transaction_info *info = &transaction->info;
	int i;
	bool is_node_signaled = false;

	operator_type = info->trigger_condition.operator_type;
	all_signaled = info->trigger_condition.num_nodes;

	/*
	 * Three scenarios to consider a node signaled:
	 * 1) Event ID and event counter match,
	 * 2) Event ID match, event counter not specified but precondition fence signaled, or,
	 * 3) Event ID match, event counter and precondition fence not specified.
	 */
	for (i = 0; i < info->trigger_condition.num_nodes; i++) {
		is_node_signaled = false;
		if (info->trigger_condition.trigger_nodes[i].type != LWIS_TRIGGER_EVENT ||
		    info->trigger_condition.trigger_nodes[i].event.id != event_id) {
			continue;
		}

		if (info->trigger_condition.trigger_nodes[i].event.counter == event_counter ||
		    (info->trigger_condition.trigger_nodes[i].event.counter ==
			     LWIS_EVENT_COUNTER_ON_NEXT_OCCURRENCE &&
		     weak_transaction->precondition_fence == NULL)) {
			is_node_signaled = true;
		} else if (info->trigger_condition.trigger_nodes[i].event.counter ==
			   LWIS_EVENT_COUNTER_ON_NEXT_OCCURRENCE) {
			struct dma_fence *fence = weak_transaction->precondition_fence;

			is_node_signaled = (weak_transaction->precondition_fence != NULL &&
					    lwis_dma_fence_get_status_lockless(fence) ==
						    LWIS_FENCE_STATUS_SUCCESSFULLY_SIGNALED);
			lwis_debug_info(
				"TransactionId %lld: event 0x%llx (%lld), precondition fence %d %s signaled",
				info->id, event_id, event_counter,
				info->trigger_condition.trigger_nodes[i].event.precondition_fence_fd,
				is_node_signaled ? "" : "NOT");
		}

		if (is_node_signaled) {
			transaction->signaled_count++;
			list_del(&weak_transaction->event_list_node);
			if (weak_transaction->precondition_fence)
				dma_fence_put(weak_transaction->precondition_fence);
			lwis_transaction_free_obj(weak_transaction);
			/* The break here assumes that this event ID only appears once in the trigger
			 * expression. Might need to revisit this.
			 */
			break;
		}
	}

	if (i >= info->trigger_condition.num_nodes) {
		/* No event counter is matched */
		return false;
	}

	switch (operator_type) {
	case LWIS_TRIGGER_NODE_OPERATOR_AND:
		return transaction->signaled_count == all_signaled;
	case LWIS_TRIGGER_NODE_OPERATOR_OR:
	case LWIS_TRIGGER_NODE_OPERATOR_NONE:
		return true;
	}

	return false;
}

bool lwis_fence_triggered_condition_ready(struct lwis_transaction *transaction, int fence_status)
{
	int32_t operator_type;
	size_t all_signaled;

	operator_type = transaction->info.trigger_condition.operator_type;
	all_signaled = transaction->info.trigger_condition.num_nodes;

	transaction->signaled_count++;
	if ((operator_type == LWIS_TRIGGER_NODE_OPERATOR_AND ||
	     operator_type == LWIS_TRIGGER_NODE_OPERATOR_OR) &&
	    transaction->signaled_count == all_signaled) {
		return true;
	} else if (operator_type == LWIS_TRIGGER_NODE_OPERATOR_AND &&
		   fence_status != LWIS_FENCE_STATUS_SUCCESSFULLY_SIGNALED) {
		/*
		 * This condition is ready to cancel transaction as long as there is
		 * an error condition from fence with operator type "AND".
		 * No matter whether all condition nodes are signaled.
		 */
		return true;
	} else if (operator_type == LWIS_TRIGGER_NODE_OPERATOR_OR &&
		   fence_status == LWIS_FENCE_STATUS_SUCCESSFULLY_SIGNALED) {
		return true;
	} else if (operator_type == LWIS_TRIGGER_NODE_OPERATOR_NONE) {
		return true;
	}

	return false;
}

int lwis_initialize_transaction_fences(struct lwis_client *client,
				       struct lwis_transaction *transaction)
{
	struct lwis_transaction_info *info;
	struct lwis_device *lwis_dev;
	int i;

	if (!transaction || !client)
		return -EINVAL;

	info = &transaction->info;
	lwis_dev = client->lwis_dev;

	if (info->trigger_condition.num_nodes > LWIS_TRIGGER_NODES_MAX_NUM) {
		dev_err(lwis_dev->dev,
			"Trigger condition contains %lu node, more than the limit of %d\n",
			info->trigger_condition.num_nodes, LWIS_TRIGGER_NODES_MAX_NUM);
		return -EINVAL;
	}

	/* If triggered by trigger_condition */
	if (lwis_triggered_by_condition(transaction)) {
		/* Initialize all placeholder fences in the trigger_condition */
		for (i = 0; i < info->trigger_condition.num_nodes; i++) {
			struct lwis_fence_fds fence_fds;

			if (info->trigger_condition.trigger_nodes[i].type !=
			    LWIS_TRIGGER_FENCE_PLACEHOLDER) {
				continue;
			}

			fence_fds = transaction->legacy_lwis_fence ?
					    lwis_fence_legacy_create(lwis_dev) :
					    lwis_fence_create(lwis_dev);
			if (fence_fds.error != 0)
				return fence_fds.error;

			info->trigger_condition.trigger_nodes[i].fence_fd = fence_fds.fd;
			info->trigger_condition.trigger_nodes[i].fence_signal_fd =
				fence_fds.signal_fd;
		}
	}

	/* Initialize completion fence if one is requested */
	if (info->create_completion_fence_fd == LWIS_CREATE_COMPLETION_FENCE) {
		struct lwis_fence_fds fence_fds = transaction->legacy_lwis_fence ?
							  lwis_fence_legacy_create(lwis_dev) :
							  lwis_fence_create(lwis_dev);
		if (fence_fds.error != 0)
			return fence_fds.error;

		info->create_completion_fence_fd = fence_fds.fd;
		info->create_completion_fence_signal_fd = fence_fds.signal_fd;
	}

	return 0;
}

static struct lwis_fence_pending_signal *fence_pending_signal_create(struct dma_fence *fence)
{
	struct lwis_fence_pending_signal *pending_fence_signal =
		kmalloc_obj(*pending_fence_signal, GFP_KERNEL);
	if (!pending_fence_signal)
		return NULL;

	pending_fence_signal->fence = fence;
	pending_fence_signal->pending_status = LWIS_FENCE_STATUS_NOT_SIGNALED;
	return pending_fence_signal;
}

/*
 *  add_completion_fence: Adds a single completion fence to the transaction
 */
static int add_completion_fence(struct lwis_client *client, struct lwis_transaction *transaction,
				int fence_fd)
{
	struct dma_fence *fence;
	struct lwis_fence_pending_signal *fence_pending_signal;

	fence = lwis_dma_fence_get(fence_fd);
	if (IS_ERR_OR_NULL(fence)) {
		dev_err(client->lwis_dev->dev, "Unable to get fence with fd=%d\n", fence_fd);
		return -EBADF;
	}

	fence_pending_signal = fence_pending_signal_create(fence);
	if (fence_pending_signal == NULL) {
		dma_fence_put(fence);
		return -ENOMEM;
	}
	list_add(&fence_pending_signal->node, &transaction->completion_fence_list);
	lwis_debug_dev_info(client->lwis_dev->dev,
			    "lwis_fence transaction id %llu add completion fence=%p fd=%d ",
			    transaction->info.id, fence, fence_fd);
	return 0;
}

int lwis_add_completion_fences_to_transaction(struct lwis_client *client,
					      struct lwis_transaction *transaction)
{
	int ret = 0;
	int i;
	int fence_fd;
	struct lwis_device *lwis_dev = client->lwis_dev;
	struct lwis_transaction_info *info = &transaction->info;

	/* If a completion fence is requested but not initialized, we cannot continue. */
	if (info->create_completion_fence_fd == LWIS_CREATE_COMPLETION_FENCE) {
		dev_err(lwis_dev->dev,
			"Cannot add uninitialized completion fence to transaction\n");
		return -EPERM;
	}
	/* Otherwise, add the created completion fence to the transaction's list. */
	if (info->create_completion_fence_fd >= 0) {
		ret = add_completion_fence(client, transaction, info->create_completion_fence_fd);
		if (ret)
			return ret;
	}
	/* Add each external completion fence to the transaction's completion fence list. */
	for (i = 0; i < info->num_completion_fences; ++i) {
		fence_fd = info->completion_fence_fds[i];
		if (fence_fd < 0) {
			dev_err(lwis_dev->dev, "Invalid external completion fence fd %d\n",
				fence_fd);
			return -EINVAL;
		}
		ret = add_completion_fence(client, transaction, fence_fd);
		if (ret)
			return ret;
	}

	return 0;
}

static LIST_HEAD(deferred_fence_signal_list);
static DEFINE_SPINLOCK(deferred_fence_signal_lock);

static void deferred_fence_signal_work_fn(struct irq_work *work)
{
	struct lwis_fence_pending_signal *pending_fence, *tmp;
	LIST_HEAD(local);
	unsigned long flags;
	int ret;

	for (;;) {
		spin_lock_irqsave(&deferred_fence_signal_lock, flags);
		if (list_empty(&deferred_fence_signal_list)) {
			spin_unlock_irqrestore(&deferred_fence_signal_lock, flags);
			break;
		}
		list_splice_init(&deferred_fence_signal_list, &local);
		spin_unlock_irqrestore(&deferred_fence_signal_lock, flags);

		list_for_each_entry_safe(pending_fence, tmp, &local, node) {
			list_del(&pending_fence->node);
			ret = lwis_dma_fence_signal_with_status(pending_fence->fence,
								pending_fence->pending_status);
			if (ret)
				pr_err("Failed signaling deferred fence %p (%d)\n",
				       pending_fence->fence, ret);
			dma_fence_put(pending_fence->fence);
			kfree(pending_fence);
		}
	}
}

static DEFINE_IRQ_WORK(deferred_fence_signal_irq_work, deferred_fence_signal_work_fn);

/*
 * Defer signaling completion fences to irq_work when called from inside a
 * trigger fence's dma_fence_signal_locked() callback, where trigger->lock is
 * held and signaling another fence directly risks recursive lock deadlock.
 */
void lwis_fences_pending_signal_defer(struct list_head *pending_fences)
{
	unsigned long flags;

	if (list_empty(pending_fences))
		return;

	spin_lock_irqsave(&deferred_fence_signal_lock, flags);
	list_splice_tail_init(pending_fences, &deferred_fence_signal_list);
	spin_unlock_irqrestore(&deferred_fence_signal_lock, flags);
	irq_work_queue(&deferred_fence_signal_irq_work);
}

void lwis_fences_flush_deferred_signal(void)
{
	irq_work_sync(&deferred_fence_signal_irq_work);
}

void lwis_fences_pending_signal_emit(struct lwis_device *lwis_device,
				     struct list_head *pending_fences)
{
	int ret;
	struct lwis_fence_pending_signal *pending_fence;
	struct list_head *it_fence, *it_fence_tmp;

	list_for_each_safe(it_fence, it_fence_tmp, pending_fences) {
		pending_fence = list_entry(it_fence, struct lwis_fence_pending_signal, node);
		ret = lwis_dma_fence_signal_with_status(pending_fence->fence,
							pending_fence->pending_status);
		if (ret) {
			dev_err(lwis_device->dev, "Failed signaling fence %p\n",
				pending_fence->fence);
		}
		list_del(&pending_fence->node);
		dma_fence_put(pending_fence->fence);
		kfree(pending_fence);
	}
}

void lwis_pending_fences_move_all(struct lwis_device *lwis_device,
				  struct lwis_transaction *transaction,
				  struct list_head *pending_fences, int error_code)
{
	struct lwis_fence_pending_signal *pending_fence, *temp;

	/* For each fence in transaction's signal list, move to pending_fences for signaling */
	list_for_each_entry_safe(pending_fence, temp, &transaction->completion_fence_list, node) {
		pending_fence->pending_status = error_code;
		list_move_tail(&pending_fence->node, pending_fences);
	}
}
