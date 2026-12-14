// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google LWIS Transaction Processor
 *
 * Copyright (c) 2019 Google, LLC
 */

#include "lwis_transaction.h"

#include <linux/dma-fence.h>
#include <linux/err.h>
#include <linux/list.h>
#include <linux/sync_file.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/irq_work.h>
#include <linux/llist.h>
#include <linux/math64.h>
#include <linux/mm.h>
#include <linux/overflow.h>
#include <linux/preempt.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include "lwis_commands.h"
#include "lwis_device.h"
#include "lwis_event.h"
#include "lwis_fence.h"
#include "lwis_bus_manager.h"
#include "lwis_io_buffer.h"
#include "lwis_io_entry.h"
#include "lwis_ioctl.h"
#include "lwis_util.h"
#include "lwis_debug.h"

#define CREATE_TRACE_POINTS
#include "lwis_trace.h"

/* Triggered event to actual execution of transaction threshold */
#define TRIGGRED_EVENT_EXECUTION_THRESHOLD_MS 5

/* Allow 20us range in usleep */
#define USLEEP_RANGE_DELTA 20

/* Maximum recursion depth when cancelling nested transactions */
#define MAX_NESTED_CANCEL_DEPTH 8

bool lwis_transaction_debug;
module_param(lwis_transaction_debug, bool, 0644);

static struct lwis_transaction_event_list *event_list_find(struct lwis_client *client,
							   int64_t event_id)
{
	struct lwis_transaction_event_list *list;

	hash_for_each_possible(client->transaction_list, list, node, event_id) {
		if (list->event_id == event_id)
			return list;
	}
	return NULL;
}

static struct lwis_transaction_event_list *event_list_create(struct lwis_client *client,
							     int64_t event_id)
{
	struct lwis_transaction_event_list *event_list =
		kmalloc(sizeof(struct lwis_transaction_event_list), GFP_ATOMIC);
	if (!event_list)
		return NULL;

	event_list->event_id = event_id;
	INIT_LIST_HEAD(&event_list->list);
	hash_add(client->transaction_list, &event_list->node, event_id);
	return event_list;
}

static struct lwis_transaction_event_list *event_list_find_or_create(struct lwis_client *client,
								     int64_t event_id)
{
	struct lwis_transaction_event_list *list = event_list_find(client, event_id);

	return (list == NULL) ? event_list_create(client, event_id) : list;
}

static void add_pending_transaction(struct lwis_client *client,
				    struct lwis_transaction *transaction)
{
	hash_add(client->pending_transactions, &transaction->pending_map_node,
		 transaction->info.id);
	lwis_debug_dev_info(client->lwis_dev->dev,
			    "lwis_fence add transaction id %llu to lwis_client pending map",
			    transaction->info.id);
}

static struct lwis_transaction *pending_transaction_peek(struct lwis_client *client,
							 int64_t transaction_id)
{
	struct hlist_node *tmp;
	struct lwis_transaction *transaction;

	hash_for_each_possible_safe(client->pending_transactions, transaction, tmp,
				    pending_map_node, transaction_id) {
		if (transaction->info.id == transaction_id)
			return transaction;
	}
	return NULL;
}

static void save_transaction_to_history(struct lwis_client *client,
					struct lwis_transaction_info *trans_info,
					int64_t process_timestamp, int64_t process_duration_ns)
{
	struct lwis_transaction_history *hist =
		&client->debug_info.transaction_hist[client->debug_info.cur_transaction_hist_idx];

	lwis_perf_inc(LWIS_PERF_CNT_TX_HIST_COPY);
	hist->id = trans_info->id;
	hist->trigger_event_id = trans_info->trigger_event_id;
	hist->trigger_event_counter = trans_info->trigger_event_counter;
	hist->emit_success_event_id = trans_info->emit_success_event_id;
	hist->emit_error_event_id = trans_info->emit_error_event_id;
	hist->num_io_entries = trans_info->num_io_entries;
	hist->process_timestamp = process_timestamp;
	hist->process_duration_ns = process_duration_ns;
	client->debug_info.cur_transaction_hist_idx++;
	if (client->debug_info.cur_transaction_hist_idx >= TRANSACTION_DEBUG_HISTORY_SIZE)
		client->debug_info.cur_transaction_hist_idx = 0;
}

/*
 * dma_fence_remove_callback() takes fence->lock, while a fence callback
 * (fence_signal_transaction_cb()) takes the submitting client's
 * transaction_lock. lwis_transaction_free() runs with transaction_lock held,
 * so removing the trigger-fence callbacks from there inverts that lock order.
 * Queue the entries and let an irq_work do the removal off the lock.
 *
 * deferred_fence_release_lock is taken from hardirq context by that irq_work,
 * and also by lwis_transaction_free() when it is reached from the fence
 * callback (lwis_transaction_fence_trigger -> cancel_transaction), so every
 * acquisition of it must disable interrupts.
 */
static LIST_HEAD(deferred_fence_release);
static DEFINE_SPINLOCK(deferred_fence_release_lock);

static void deferred_fence_release_work(struct irq_work *work)
{
	struct lwis_pending_transaction_id *pend_id, *pend_id_tmp;
	LIST_HEAD(local);
	unsigned long flags;

	for (;;) {
		spin_lock_irqsave(&deferred_fence_release_lock, flags);
		if (list_empty(&deferred_fence_release)) {
			spin_unlock_irqrestore(&deferred_fence_release_lock, flags);
			break;
		}
		list_splice_init(&deferred_fence_release, &local);
		spin_unlock_irqrestore(&deferred_fence_release_lock, flags);

		list_for_each_entry_safe(pend_id, pend_id_tmp, &local, node) {
			list_del(&pend_id->node);
			dma_fence_remove_callback(pend_id->fence, &pend_id->fence_cb);
			dma_fence_put(pend_id->fence);
			kfree(pend_id);
		}
	}
}

static DEFINE_IRQ_WORK(deferred_fence_release_irq_work, deferred_fence_release_work);

static LLIST_HEAD(deferred_tx_free_list);

static void transaction_free_resources_unlocked(struct lwis_device *lwis_dev,
						struct lwis_transaction *transaction)
{
	int i;
	struct lwis_io_bundle *bundle = transaction->bundle;

	for (i = 0; i < transaction->info.num_io_entries; ++i) {
		if (transaction->info.io_entries[i].type == LWIS_IO_ENTRY_WRITE_BATCH ||
		    transaction->info.io_entries[i].type == LWIS_IO_ENTRY_WRITE_BATCH_V2) {
			kvfree(transaction->info.io_entries[i].rw_batch.buf);
			transaction->info.io_entries[i].rw_batch.buf = NULL;
		} else if (transaction->info.io_entries[i].type ==
			   LWIS_IO_ENTRY_WRITE_TO_BUFFER) {
			lwis_io_buffer_unmap(&transaction->info.io_entries[i]);
		}
	}
	kvfree(transaction->info.io_entries);
	lwis_io_bundle_free(bundle);

	transaction->bundle = NULL;
	transaction->info.io_entries = NULL;
	transaction->starting_read_buf = NULL;
	if (transaction->resp != &transaction->inline_resp)
		kfree(transaction->resp);
	lwis_transaction_free_obj(transaction);
}

static void deferred_tx_free_work_fn(struct work_struct *work)
{
	struct llist_node *nodes = llist_del_all(&deferred_tx_free_list);
	struct lwis_transaction *tx, *tmp;

	llist_for_each_entry_safe(tx, tmp, nodes, deferred_free_node)
		transaction_free_resources_unlocked(tx->deferred_free_dev, tx);
}

static DECLARE_WORK(deferred_tx_free_work, deferred_tx_free_work_fn);

static struct kmem_cache *lwis_tx_cache;
static struct kmem_cache *lwis_io_bundle_cache;

int lwis_transaction_caches_init(void)
{
	lwis_tx_cache = KMEM_CACHE(lwis_transaction, 0);
	if (!lwis_tx_cache)
		return -ENOMEM;

	lwis_io_bundle_cache = KMEM_CACHE(lwis_io_bundle, 0);
	if (!lwis_io_bundle_cache) {
		kmem_cache_destroy(lwis_tx_cache);
		lwis_tx_cache = NULL;
		return -ENOMEM;
	}

	return 0;
}

void lwis_transaction_caches_destroy(void)
{
	kmem_cache_destroy(lwis_io_bundle_cache);
	lwis_io_bundle_cache = NULL;
	kmem_cache_destroy(lwis_tx_cache);
	lwis_tx_cache = NULL;
}

struct lwis_transaction *lwis_transaction_alloc(gfp_t gfp)
{
	return kmem_cache_zalloc(lwis_tx_cache, gfp);
}

void lwis_transaction_free_obj(struct lwis_transaction *tx)
{
	if (tx)
		kmem_cache_free(lwis_tx_cache, tx);
}

struct lwis_io_bundle *lwis_io_bundle_alloc(gfp_t gfp)
{
	return kmem_cache_alloc(lwis_io_bundle_cache, gfp);
}

void lwis_io_bundle_free(struct lwis_io_bundle *bundle)
{
	if (bundle)
		kmem_cache_free(lwis_io_bundle_cache, bundle);
}

void lwis_transaction_flush_deferred_free(void)
{
	lwis_fences_flush_deferred_signal();
	irq_work_sync(&deferred_fence_release_irq_work);
	flush_work(&deferred_tx_free_work);
}

void lwis_transaction_free(struct lwis_device *lwis_dev, struct lwis_transaction **lwis_tx)
{
	unsigned long flags;
	struct lwis_fence_pending_signal *pending_fence;
	struct list_head *it_fence, *it_fence_tmp;
	struct lwis_pending_transaction_id *pend_id, *pend_id_tmp;
	struct lwis_transaction *transaction = *lwis_tx;
	struct lwis_io_bundle *bundle = transaction->bundle;
	bool free_resources = false;

	if (transaction->is_weak_transaction) {
		if (transaction->precondition_fence)
			dma_fence_put(transaction->precondition_fence);
		*lwis_tx = NULL;
		lwis_transaction_free_obj(transaction);
		return;
	}

	if (!list_empty(&transaction->completion_fence_list)) {
		list_for_each_safe(it_fence, it_fence_tmp, &transaction->completion_fence_list) {
			pending_fence =
				list_entry(it_fence, struct lwis_fence_pending_signal, node);
			list_del(&pending_fence->node);
			dma_fence_put(pending_fence->fence);
			kfree(pending_fence);
		}
	}

	if (!list_empty(&transaction->trigger_fences)) {
		spin_lock_irqsave(&deferred_fence_release_lock, flags);
		list_for_each_entry_safe(pend_id, pend_id_tmp,
						 &transaction->trigger_fences, node) {
			list_del(&pend_id->node);
			list_add_tail(&pend_id->node, &deferred_fence_release);
		}
		spin_unlock_irqrestore(&deferred_fence_release_lock, flags);
		irq_work_queue(&deferred_fence_release_irq_work);
	}

	if (bundle) {
		if (atomic_dec_and_test(&bundle->refcount))
			free_resources = true;
	} else {
		free_resources = true;
	}

	*lwis_tx = NULL;
	if (!free_resources) {
		transaction->bundle = NULL;
		transaction->info.io_entries = NULL;
		transaction->starting_read_buf = NULL;
		if (transaction->resp != &transaction->inline_resp)
			kfree(transaction->resp);
		lwis_transaction_free_obj(transaction);
		return;
	}

	if (in_interrupt() || in_atomic() || irqs_disabled()) {
		transaction->deferred_free_dev = lwis_dev;
		llist_add(&transaction->deferred_free_node, &deferred_tx_free_list);
		schedule_work(&deferred_tx_free_work);
		return;
	}

	transaction_free_resources_unlocked(lwis_dev, transaction);
}

static int process_transaction(struct lwis_client *client, struct lwis_transaction **lwis_tx,
			       struct list_head *pending_events, struct list_head *pending_fences,
			       bool skip_err, bool check_transaction_limit, bool run_in_irq_context)
{
	int i;
	int ret = 0;
	struct lwis_io_entry *entry = NULL;
	struct lwis_device *lwis_dev = client->lwis_dev;
	struct lwis_transaction *transaction = *lwis_tx;
	struct lwis_transaction_info *info = &transaction->info;
	struct lwis_transaction_response_header *resp = transaction->resp;
	size_t resp_size;
	uint8_t *read_buf;
	struct lwis_io_result *io_result;
	const int reg_value_bytewidth = lwis_dev->native_value_bitwidth / 8;
	int64_t process_duration_ns = -1;
	int64_t process_timestamp = -1;
	int64_t triggered_duration_ns = -1;
	int64_t delayed_execution_remaining_us;
	int64_t output_event = LWIS_EVENT_ID_NONE;
	unsigned long flags;
	bool has_read = false;

	const int total_entries = info->num_io_entries;
	int max_limit = lwis_dev->transaction_process_limit;
	int remaining_entries = transaction->remaining_entries_to_process;
	int current_run_entries;
	int start_idx;
	int end_idx;
	u64 perf_start = lwis_perf_now();

	/*
	 * Process all the transactions at once if:
	 * 1. the processing device has no limitation on the number of entries
	 * to process per transaction.
	 * 2. the transaction is running in event context.
	 * 3. the transaction is being called as a part of cleanup.
	 * Note: For #2 and #3, this transaction will not be queued for further
	 * processing by any worker thread later and therefore all entries need
	 * to be processed in the same run.
	 */
	if ((lwis_dev->transaction_process_limit <= 0) ||
	    (transaction->info.run_in_event_context || skip_err || !check_transaction_limit)) {
		max_limit = total_entries;
	}

	current_run_entries = (remaining_entries > max_limit) ? max_limit : remaining_entries;
	start_idx = total_entries - remaining_entries;
	end_idx = start_idx + current_run_entries;
	remaining_entries = remaining_entries - current_run_entries;

	/*
	 * If there is still time remaining before this transaction can be executed, sleep for the
	 * remaining duration.
	 */
	if (unlikely(transaction->delayed_execution_timestamp > 0)) {
		int64_t rem_ns =
			transaction->delayed_execution_timestamp - ktime_to_ns(lwis_get_time());

		if (rem_ns > 0) {
			delayed_execution_remaining_us = div_s64(rem_ns, NSEC_PER_USEC);
			if (delayed_execution_remaining_us > 0) {
				if (WARN_ON_ONCE(run_in_irq_context || in_interrupt() ||
						 !preemptible() || irqs_disabled())) {
					if (delayed_execution_remaining_us <= 1000)
						udelay(delayed_execution_remaining_us);
				} else {
					usleep_range(delayed_execution_remaining_us,
						     delayed_execution_remaining_us +
							     USLEEP_RANGE_DELTA);
				}
			}
		}
	}

	if (unlikely(lwis_transaction_debug) ||
	    (transaction->info.trigger_event_id != LWIS_EVENT_ID_NONE &&
	     transaction->triggered_event_timestamp != 0)) {
		int64_t now_ns = ktime_to_ns(lwis_get_time());

		if (unlikely(lwis_transaction_debug))
			process_timestamp = now_ns;

		if (transaction->info.trigger_event_id != LWIS_EVENT_ID_NONE &&
		    transaction->triggered_event_timestamp != 0) {
			triggered_duration_ns = now_ns - transaction->triggered_event_timestamp;
			if (unlikely(triggered_duration_ns >=
				     TRIGGRED_EVENT_EXECUTION_THRESHOLD_MS * NSEC_PER_MSEC))
				dev_warn(client->lwis_dev->dev,
					 "Triggered event id %lld transaction id %llu, %lldms",
					 transaction->info.trigger_event_id, transaction->info.id,
					 div_s64(triggered_duration_ns, NSEC_PER_MSEC));
		}
	}

	resp_size = sizeof(struct lwis_transaction_response_header) + resp->results_size_bytes;
	read_buf = (uint8_t *)resp + sizeof(struct lwis_transaction_response_header);

	resp->completion_index = -1;

	/*
	 * If the starting read buffer pointer is not null then
	 * use this cached location to correctly
	 * set the read buffer for the current transaction processing run.
	 */
	if (transaction->starting_read_buf)
		read_buf = transaction->starting_read_buf;

	/*
	 * Use write memory barrier at the beginning of I/O entries if the access protocol
	 * allows it.
	 */
	if (lwis_dev->vops.register_io_barrier != NULL) {
		lwis_dev->vops.register_io_barrier(lwis_dev,
						   /*use_read_barrier=*/false,
						   /*use_write_barrier=*/true);
	}

	/*
	 * Some devices like IOREG devices can process the transaction in IRQ context.
	 * In these cases, do not schedule the bus/thread manager for further optimization.
	 */
	if (!run_in_irq_context)
		lwis_bus_manager_lock_bus(lwis_dev);

	for (i = start_idx; i < end_idx; i++) {
		int err_code = READ_ONCE(transaction->resp->error_code);

		/* Early abort if the transaction was cancelled or client is flushing */
		if (READ_ONCE(client->flush_state) == FLUSHING || err_code) {
			resp->error_code = err_code ? err_code : -ECANCELED;
			ret = err_code ? err_code : -ECANCELED;
			break;
		}
		entry = &info->io_entries[i];
		if (entry->type == LWIS_IO_ENTRY_WRITE || entry->type == LWIS_IO_ENTRY_WRITE_V2 ||
		    entry->type == LWIS_IO_ENTRY_WRITE_BATCH ||
		    entry->type == LWIS_IO_ENTRY_WRITE_BATCH_V2 ||
		    entry->type == LWIS_IO_ENTRY_MODIFY) {
			if (entry->type == LWIS_IO_ENTRY_MODIFY)
				has_read = true;
			ret = lwis_dev->vops.register_io(lwis_dev, entry,
							 lwis_dev->native_value_bitwidth);
			if (ret) {
				resp->error_code = ret;
				if (skip_err) {
					dev_warn(
						lwis_dev->dev,
						"transaction type %d processing failed, skip this error and run the next command\n",
						entry->type);
					continue;
				}
				break;
			}
		} else if (entry->type == LWIS_IO_ENTRY_READ ||
			   entry->type == LWIS_IO_ENTRY_READ_V2) {
			/*
			 * Use a stack copy so concurrent EVERY_TIME iterations sharing
			 * transaction->bundle do not race on entry->rw.val.
			 */
			struct lwis_io_entry local_entry = *entry;

			has_read = true;
			io_result = (struct lwis_io_result *)read_buf;
			io_result->bid = local_entry.rw.bid;
			io_result->offset = local_entry.rw.offset;
			io_result->num_value_bytes = reg_value_bytewidth;
			ret = lwis_dev->vops.register_io(lwis_dev, &local_entry,
							 lwis_dev->native_value_bitwidth);
			if (ret) {
				resp->error_code = ret;
				if (skip_err) {
					dev_warn(
						lwis_dev->dev,
						"transaction type %d processing failed, skip this error and run the next command\n",
						entry->type);
					continue;
				}
				break;
			}
			memcpy(io_result->values, &local_entry.rw.val, reg_value_bytewidth);
			read_buf += sizeof(struct lwis_io_result) + io_result->num_value_bytes;
		} else if (entry->type == LWIS_IO_ENTRY_READ_BATCH ||
			   entry->type == LWIS_IO_ENTRY_READ_BATCH_V2) {
			/*
			 * Use a stack copy so concurrent EVERY_TIME iterations sharing
			 * transaction->bundle do not race on entry->rw_batch.buf.
			 */
			struct lwis_io_entry local_entry = *entry;

			has_read = true;
			io_result = (struct lwis_io_result *)read_buf;
			io_result->bid = local_entry.rw_batch.bid;
			io_result->offset = local_entry.rw_batch.offset;
			io_result->num_value_bytes = local_entry.rw_batch.size_in_bytes;
			local_entry.rw_batch.buf = io_result->values;
			ret = lwis_dev->vops.register_io(lwis_dev, &local_entry,
							 lwis_dev->native_value_bitwidth);
			if (ret) {
				resp->error_code = ret;
				if (skip_err) {
					dev_warn(
						lwis_dev->dev,
						"transaction type %d processing failed, skip this error and run the next command\n",
						entry->type);
					continue;
				}
				break;
			}
			read_buf += sizeof(struct lwis_io_result) + io_result->num_value_bytes;
		} else if (entry->type == LWIS_IO_ENTRY_POLL) {
			has_read = true;
			ret = lwis_io_entry_poll(lwis_dev, entry, /*is_short=*/false);
			if (ret) {
				resp->error_code = ret;
				if (skip_err) {
					dev_warn(
						lwis_dev->dev,
						"transaction type %d processing failed, skip this error and run the next command\n",
						entry->type);
					continue;
				}
				break;
			}
		} else if (entry->type == LWIS_IO_ENTRY_POLL_SHORT) {
			has_read = true;
			ret = lwis_io_entry_poll(lwis_dev, entry, /*is_short=*/true);
			if (ret) {
				resp->error_code = ret;
				if (skip_err) {
					dev_warn(
						lwis_dev->dev,
						"transaction type %d processing failed, skip this error and run the next command\n",
						entry->type);
					continue;
				}
				break;
			}
		} else if (entry->type == LWIS_IO_ENTRY_WAIT) {
			ret = lwis_io_entry_wait(lwis_dev, entry);
			if (ret) {
				resp->error_code = ret;
				if (skip_err) {
					dev_warn(
						lwis_dev->dev,
						"transaction type %d processing failed, skip this error and run the next command\n",
						entry->type);
					continue;
				}
				break;
			}
		} else if (entry->type == LWIS_IO_ENTRY_READ_ASSERT) {
			has_read = true;
			ret = lwis_io_entry_read_assert(lwis_dev, entry);
			if (ret) {
				resp->error_code = ret;
				if (skip_err) {
					dev_warn(
						lwis_dev->dev,
						"transaction type %d processing failed, skip this error and run the next command\n",
						entry->type);
					continue;
				}
				break;
			}
		} else if (entry->type == LWIS_IO_ENTRY_WRITE_TO_BUFFER) {
			ret = lwis_io_buffer_write(lwis_dev, entry);
			if (ret) {
				resp->error_code = ret;
				if (skip_err) {
					dev_warn(
						lwis_dev->dev,
						"transaction type %d processing failed, skip this error and run the next command\n",
						entry->type);
					continue;
				}
				break;
			}
		} else if (entry->type == LWIS_IO_ENTRY_IGNORE) {
			ret = 0;
		} else {
			dev_err(lwis_dev->dev, "Unrecognized io_entry command\n");
			resp->error_code = -EINVAL;
			if (skip_err) {
				dev_warn(
					lwis_dev->dev,
					"transaction type %d processing failed, skip this error and run the next command\n",
					entry->type);
				continue;
			}
			break;
		}
		resp->completion_index = i;
	}

	if (!run_in_irq_context)
		lwis_bus_manager_unlock_bus(lwis_dev);

	if (lwis_transaction_debug)
		process_duration_ns = ktime_to_ns(lwis_get_time() - process_timestamp);

	/*
	 * Use read memory barrier at the end of I/O entries if the access protocol
	 * allows it and at least one register read occurred.
	 */
	if (has_read && lwis_dev->vops.register_io_barrier != NULL) {
		lwis_dev->vops.register_io_barrier(lwis_dev, /*use_read_barrier=*/true,
						   /*use_write_barrier=*/false);
	}

	if (remaining_entries > 0 && ret == 0) {
		/*
		 * If there are remaining entries to be processed in this transaction,
		 * don't delete this transaction and update the current remaining
		 * count of entries in the transaction. Stop processing further
		 * until there are no more remaining entries to be processed
		 * in the transaction.
		 */
		spin_lock_irqsave(&client->transaction_lock, flags);
		transaction->starting_read_buf = read_buf;
		transaction->remaining_entries_to_process = remaining_entries;
		spin_unlock_irqrestore(&client->transaction_lock, flags);
		return ret;
	}

	if (pending_events) {
		output_event =
			resp->error_code ? info->emit_error_event_id : info->emit_success_event_id;
		/* Check to make sure an output event has been specified. */
		if (output_event != LWIS_EVENT_ID_NONE) {
			lwis_pending_event_push_gfp(pending_events, output_event, (void *)resp,
						    resp_size,
						    run_in_irq_context ? GFP_ATOMIC : GFP_KERNEL);
		}
	} else {
		/* No pending events indicates it's cleanup io_entries. */
		if (entry && resp->error_code) {
			dev_err(lwis_dev->dev,
				"Clean-up fails with error code %d, transaction %llu, io_entries[%d], entry_type %d",
				resp->error_code, transaction->info.id, i, entry->type);
		}
	}

	spin_lock_irqsave(&client->transaction_lock, flags);
	transaction->remaining_entries_to_process = remaining_entries;

	if (pending_fences) {
		lwis_pending_fences_move_all(lwis_dev, transaction, pending_fences,
					     resp->error_code);
	}
	save_transaction_to_history(client, info, process_timestamp, process_duration_ns);

	/*
	 * The transaction is freed below, so it must leave the queue first:
	 * a node freed while still linked is walked by
	 * cancel_all_transactions_in_queue_locked(). list_del_init() rather
	 * than list_del(), because the event context and EVERY_TIME paths
	 * arrive with the node never queued.
	 */
	list_del_init(&transaction->process_queue_node);
	lwis_transaction_free(lwis_dev, lwis_tx);
	spin_unlock_irqrestore(&client->transaction_lock, flags);

	lwis_perf_record_lat(LWIS_PERF_LAT_TX_PROC, lwis_perf_now() - perf_start);
	return ret;
}

static void cancel_transaction(struct lwis_client *client, struct lwis_transaction **lwis_tx,
			       int error_code, struct list_head *pending_events,
			       struct list_head *pending_fences, bool delete_pending_map_node)
{
	struct lwis_device *lwis_dev = client->lwis_dev;
	struct lwis_transaction *transaction = *lwis_tx;
	struct lwis_transaction_info *info = &transaction->info;
	struct lwis_transaction_response_header resp;

	resp.id = info->id;
	resp.error_code = error_code;
	resp.num_entries = 0;
	resp.results_size_bytes = 0;
	resp.completion_index = -1;

	if (transaction->is_weak_transaction) {
		lwis_transaction_free(lwis_dev, lwis_tx);
		return;
	}

	if (pending_events) {
		/* Check to make sure an error event has been specified. */
		if (info->emit_error_event_id != LWIS_EVENT_ID_NONE) {
			lwis_pending_event_push(pending_events, info->emit_error_event_id, &resp,
						sizeof(resp));
		}
	}
	if (pending_fences)
		lwis_pending_fences_move_all(lwis_dev, transaction, pending_fences, error_code);

	if (delete_pending_map_node)
		hash_del(&transaction->pending_map_node);

	lwis_transaction_free(lwis_dev, lwis_tx);
}

static bool process_broken_transaction(struct lwis_client *client, struct list_head *pending_events,
				       struct list_head *pending_fences,
				       struct lwis_transaction *transaction)
{
	unsigned long flush_flags;
	struct device *dev = client->lwis_dev->dev;

	/*
	 * Continue the loop if the transaction is complete and deleted or
	 * if the transaction exists but all the entries are processed
	 */
	if (transaction && transaction->remaining_entries_to_process > 0) {
		/*
		 * If the transaction exists and there are entries
		 * remaning to be processed, that would indicate the
		 * transaction processing limit has reached for this
		 * device and we stop processing its queue further.
		 */
		if (lwis_transaction_debug) {
			dev_info(
				dev,
				"Transaction processing limit reached, remaining entries to process %d\n",
				transaction->remaining_entries_to_process);
		}

		/*
		 * Queue the remaining transaction again on the transaction
		 * worker/bus manager worker to be processed again later if
		 * the client is not flushing.
		 * If the client is flushing, cancel the remaining transaction
		 * and delete from the process queue node.
		 */
		spin_lock_irqsave(&client->flush_lock, flush_flags);
		if (client->flush_state == NOT_FLUSHING) {
			if (lwis_transaction_debug)
				dev_info(dev, "Client: NOT_FLUSHING, schedule remaining work");

			lwis_queue_device_worker(client);
		} else {
			if (lwis_transaction_debug)
				dev_info(dev, "Client: FLUSHING, abort remaining transaction");

			list_del(&transaction->process_queue_node);
			cancel_transaction(client, &transaction,
					   transaction->resp->error_code ?
						   transaction->resp->error_code :
						   -ECANCELED,
					   pending_events, pending_fences, false);
		}
		spin_unlock_irqrestore(&client->flush_lock, flush_flags);
		return true;
	}
	return false;
}

void lwis_process_transactions_in_queue(struct lwis_client *client,
					bool process_high_priority_transaction)
{
	unsigned long flags;
	struct list_head *it_tran, *it_tran_tmp;
	struct list_head pending_events;
	struct list_head pending_fences;
	struct lwis_transaction *transaction;
	bool check_transaction_limit = true;

	INIT_LIST_HEAD(&pending_events);
	INIT_LIST_HEAD(&pending_fences);

	spin_lock_irqsave(&client->transaction_lock, flags);
	list_for_each_safe(it_tran, it_tran_tmp, &client->transaction_process_queue) {
		if (!client->is_enabled && client->lwis_dev->type != DEVICE_TYPE_TOP) {
			if (lwis_transaction_debug) {
				dev_info(
					client->lwis_dev->dev,
					"Client is disabled. Please enable client to process transactions.");
			}
			break;
		}

		transaction = list_entry(it_tran, struct lwis_transaction, process_queue_node);

		/*
		 * For all high priority transactions:
		 * 1. Do not process normal priority transactions if
		 * process_high_priority_transaction is set.
		 * Instead, continue looping through the client's queue and
		 * find only high priority transactions to process.
		 * 2. For high priority transactions, do not apply any
		 * transaction limit and process entire transaction in one go.
		 */
		if (process_high_priority_transaction) {
			if (!transaction->info.is_high_priority_transaction) {
				continue;
			} else {
				check_transaction_limit = false;
				if (lwis_transaction_debug) {
					dev_info(client->lwis_dev->dev,
						 "Start processing high priority transaction.");
				}
			}
		}

		if (transaction->resp->error_code) {
			list_del(&transaction->process_queue_node);
			cancel_transaction(client, &transaction, transaction->resp->error_code,
					   &pending_events, &pending_fences, false);
		} else {
			spin_unlock_irqrestore(&client->transaction_lock, flags);
			process_transaction(client, &transaction, &pending_events, &pending_fences,
					    /*skip_err=*/false, check_transaction_limit,
					    /*run_in_irq_context=*/false);

			/*
			 * process_transaction() already unlinked and freed it;
			 * the pointer is NULL here.
			 */
			if (!check_transaction_limit && lwis_transaction_debug) {
				dev_info(client->lwis_dev->dev,
					 "Finished processing high priority transaction.");
			}

			lwis_pending_events_emit(client->lwis_dev, &pending_events);
			if (!list_empty(&pending_fences))
				lwis_fences_pending_signal_emit(client->lwis_dev, &pending_fences);
			spin_lock_irqsave(&client->transaction_lock, flags);

			/*
			 * If LWIS is processing a broken transaction,
			 * then it needs to stop processing the client's transaction queue further
			 * until the broken transaction is completely processed.
			 */
			if (process_broken_transaction(client, &pending_events, &pending_fences,
						       transaction)) {
				break;
			}
		}
	}
	spin_unlock_irqrestore(&client->transaction_lock, flags);
	lwis_pending_events_emit(client->lwis_dev, &pending_events);
	lwis_fences_pending_signal_emit(client->lwis_dev, &pending_fences);
}

int lwis_transaction_init(struct lwis_client *client)
{
	spin_lock_init(&client->transaction_lock);
	INIT_LIST_HEAD(&client->transaction_process_queue);
	client->transaction_counter = 0;
	hash_init(client->transaction_list);
	hash_init(client->pending_transactions);
	return 0;
}

int lwis_transaction_clear(struct lwis_client *client)
{
	int ret;

	ret = lwis_transaction_client_flush(client);
	if (ret) {
		dev_err(client->lwis_dev->dev,
			"Failed to wait for all in-process transactions to complete (%d)\n", ret);
		return ret;
	}
	return 0;
}

static void cancel_all_transactions_in_queue_locked(struct lwis_client *client,
						    struct list_head *transaction_queue)
{
	struct lwis_transaction *transaction;
	struct list_head *it_tran, *it_tran_tmp;

	if (!list_empty(transaction_queue)) {
		dev_warn(client->lwis_dev->dev, "Still transaction entries in process queue\n");
		list_for_each_safe(it_tran, it_tran_tmp, transaction_queue) {
			transaction =
				list_entry(it_tran, struct lwis_transaction, process_queue_node);
			list_del(&transaction->process_queue_node);
			cancel_transaction(client, &transaction, -ECANCELED, NULL, NULL, false);
		}
	}
}

int lwis_transaction_client_flush(struct lwis_client *client)
{
	unsigned long flags;
	struct list_head *it_tran, *it_tran_tmp;
	struct lwis_transaction *transaction;
	int i;
	struct hlist_node *tmp;
	struct lwis_transaction_event_list *it_evt_list;

	if (!client) {
		pr_err("Client pointer cannot be NULL while flushing transactions.\n");
		return -ENODEV;
	}

	spin_lock_irqsave(&client->transaction_lock, flags);
	hash_for_each_safe(client->transaction_list, i, tmp, it_evt_list, node) {
		if ((it_evt_list->event_id & 0xFFFF0000FFFFFFFFll) ==
		    LWIS_EVENT_ID_CLIENT_CLEANUP) {
			continue;
		}
		list_for_each_safe(it_tran, it_tran_tmp, &it_evt_list->list) {
			transaction = list_entry(it_tran, struct lwis_transaction, event_list_node);
			list_del(&transaction->event_list_node);
			cancel_transaction(client, &transaction, -ECANCELED, NULL, NULL, false);
		}
		hash_del(&it_evt_list->node);
		kfree(it_evt_list);
	}
	hash_for_each_safe(client->pending_transactions, i, tmp, transaction, pending_map_node) {
		if (transaction->pending_submit_init) {
			transaction->resp->error_code = -ECANCELED;
			continue;
		}
		cancel_transaction(client, &transaction, -ECANCELED, NULL, NULL, true);
	}
	spin_unlock_irqrestore(&client->transaction_lock, flags);

	spin_lock_irqsave(&client->flush_lock, flags);
	client->flush_state = FLUSHING;
	spin_unlock_irqrestore(&client->flush_lock, flags);

	lwis_flush_device_worker(client);

	spin_lock_irqsave(&client->flush_lock, flags);
	client->flush_state = NOT_FLUSHING;
	spin_unlock_irqrestore(&client->flush_lock, flags);

	spin_lock_irqsave(&client->transaction_lock, flags);
	/*
	 * The transaction queue should be empty after canceling all transactions,
	 * but check anyway.
	 */
	cancel_all_transactions_in_queue_locked(client, &client->transaction_process_queue);
	spin_unlock_irqrestore(&client->transaction_lock, flags);

	lwis_transaction_flush_deferred_free();

	return 0;
}

int lwis_transaction_client_cleanup(struct lwis_client *client)
{
	unsigned long flags;
	struct list_head *it_tran, *it_tran_tmp;
	struct lwis_transaction *transaction;
	struct lwis_transaction_event_list *it_evt_list;

	spin_lock_irqsave(&client->transaction_lock, flags);
	it_evt_list = event_list_find(client, LWIS_EVENT_ID_CLIENT_CLEANUP |
						      (int64_t)client->lwis_dev->id
							      << LWIS_EVENT_ID_EVENT_CODE_LEN);
	if (it_evt_list == NULL) {
		spin_unlock_irqrestore(&client->transaction_lock, flags);
		return 0;
	}

	list_for_each_safe(it_tran, it_tran_tmp, &it_evt_list->list) {
		transaction = list_entry(it_tran, struct lwis_transaction, event_list_node);
		if (!list_empty(&transaction->completion_fence_list)) {
			dev_warn(
				client->lwis_dev->dev,
				"Cleanup transaction with id %llu has tailing fences; cleanup transactions should not have tailing fences",
				transaction->info.id);
		}
		list_del(&transaction->event_list_node);
		if (transaction->resp->error_code || client->lwis_dev->enabled == 0) {
			cancel_transaction(client, &transaction, -ECANCELED, NULL, NULL, false);
		} else {
			spin_unlock_irqrestore(&client->transaction_lock, flags);
			process_transaction(client, &transaction,
					    /*pending_events=*/NULL,
					    /*pending_fences=*/NULL,
					    /*skip_err=*/true,
					    /*check_transaction_limit=*/false,
					    /*run_in_irq_context=*/false);
			spin_lock_irqsave(&client->transaction_lock, flags);
		}
	}
	hash_del(&it_evt_list->node);
	kfree(it_evt_list);

	spin_unlock_irqrestore(&client->transaction_lock, flags);
	return 0;
}

static int check_transaction_param_locked(struct lwis_client *client,
					  struct lwis_transaction *transaction,
					  bool is_level_triggered)
{
	struct lwis_transaction_info *info;
	struct lwis_device *lwis_dev;

	if (!client) {
		pr_err("Client is NULL while checking transaction parameter.\n");
		return -ENODEV;
	}

	lwis_dev = client->lwis_dev;

	if (!transaction) {
		dev_err(lwis_dev->dev, "Transaction is NULL.\n");
		return -ENODEV;
	}

	info = &transaction->info;

	info->id = client->transaction_counter++;

	info->current_trigger_event_counter = -1LL;

	/* Look for the trigger event state, if specified. */
	if (info->trigger_event_id != LWIS_EVENT_ID_NONE) {
		if (lwis_device_event_state_get_counter(lwis_dev, info->trigger_event_id,
							&info->current_trigger_event_counter)) {
			/* Event has not been encountered, setting event counter to zero. */
			info->current_trigger_event_counter = 0;
		}
	} else if (!lwis_triggered_by_condition(transaction)) {
		/* Otherwise it's an immediate transaction. */
		transaction->queue_immediately = true;
	}

	/* Both trigger event ID and counter are defined. */
	if (info->trigger_event_id != LWIS_EVENT_ID_NONE &&
	    EXPLICIT_EVENT_COUNTER(info->trigger_event_counter)) {
		/* Check if event has happened already. */
		if (info->trigger_event_counter == info->current_trigger_event_counter) {
			if (is_level_triggered) {
				/* Convert this transaction into an immediate one. */
				transaction->queue_immediately = true;
			} else {
				return -ENOENT;
			}
		} else if (info->trigger_event_counter < info->current_trigger_event_counter) {
			return -ENOENT;
		}
	}

	/* Make sure either an output success/error event OR a completion fence is specified */
	if ((info->emit_success_event_id == LWIS_EVENT_ID_NONE ||
	     info->emit_error_event_id == LWIS_EVENT_ID_NONE) &&
	    info->create_completion_fence_fd == LWIS_NO_COMPLETION_FENCE &&
	    info->num_completion_fences == 0) {
		dev_err(lwis_dev->dev,
			"No transaction events or completion fence specified for transaction");
		return -EINVAL;
	}

	return 0;
}

static int prepare_emit_events(struct lwis_client *client, struct lwis_transaction *transaction)
{
	struct lwis_transaction_info *info = &transaction->info;
	struct lwis_device *lwis_dev = client->lwis_dev;

	if (info->emit_success_event_id != LWIS_EVENT_ID_NONE) {
		if (IS_ERR_OR_NULL(lwis_device_event_state_find_or_create(
			    lwis_dev, info->emit_success_event_id)) ||
		    IS_ERR_OR_NULL(lwis_client_event_state_find_or_create(
			    client, info->emit_success_event_id))) {
			dev_err(lwis_dev->dev, "Cannot create success event for transaction");
			return -EINVAL;
		}
	}
	if (info->emit_error_event_id != LWIS_EVENT_ID_NONE) {
		if (IS_ERR_OR_NULL(lwis_device_event_state_find_or_create(
			    lwis_dev, info->emit_error_event_id)) ||
		    IS_ERR_OR_NULL(lwis_client_event_state_find_or_create(
			    client, info->emit_error_event_id))) {
			dev_err(lwis_dev->dev, "Cannot create error event for transaction");
			return -EINVAL;
		}
	}

	return 0;
}

static int attach_prepared_event_trigger_locked(struct lwis_client *client,
						struct lwis_transaction *transaction,
						struct lwis_transaction_trigger_event *event,
						struct lwis_prepared_trigger_node *node)
{
	struct lwis_device *lwis_dev = client->lwis_dev;
	struct lwis_transaction_info *info = &transaction->info;
	int64_t event_counter;
	int pre_status = LWIS_FENCE_STATUS_NOT_SIGNALED;

	if (!lwis_device_event_state_get_counter(lwis_dev, event->id, &event_counter) &&
	    info->is_level_triggered &&
	    EXPLICIT_EVENT_COUNTER(event->counter) &&
	    event->counter == event_counter) {
		if (node->fence)
			pre_status = lwis_dma_fence_get_status_lockless(node->fence);
		if (!node->fence || pre_status == LWIS_FENCE_STATUS_SUCCESSFULLY_SIGNALED) {
			transaction->signaled_count++;
			transaction->queue_immediately =
				info->trigger_condition.operator_type !=
					LWIS_TRIGGER_NODE_OPERATOR_AND ||
				transaction->signaled_count == info->trigger_condition.num_nodes;
			return 0;
		}
	}

	if (lwis_triggered_by_condition(transaction)) {
		struct lwis_transaction_event_list *event_list =
			event_list_find_or_create(client, event->id);

		if (!event_list) {
			dev_err(lwis_dev->dev, "Cannot create transaction event list\n");
			return -EINVAL;
		}
		node->weak_tx->is_weak_transaction = true;
		node->weak_tx->id = info->id;
		node->weak_tx->precondition_fence = node->fence;
		list_add_tail(&node->weak_tx->event_list_node, &event_list->list);
		node->weak_tx = NULL;
		node->fence = NULL;
	}
	return 0;
}

static int prepare_response(struct lwis_client *client, struct lwis_transaction *transaction)
{
	struct lwis_transaction_info *info = &transaction->info;
	size_t i;
	size_t resp_size;
	size_t results_size;
	size_t io_results_size;
	size_t read_buf_size = 0;
	size_t read_entries = 0;
	const size_t reg_value_bytewidth = client->lwis_dev->native_value_bitwidth / 8;

	for (i = 0; i < info->num_io_entries; ++i) {
		struct lwis_io_entry *entry = &info->io_entries[i];

		if (entry->type == LWIS_IO_ENTRY_READ || entry->type == LWIS_IO_ENTRY_READ_V2) {
			if (check_add_overflow(read_buf_size, reg_value_bytewidth,
					       &read_buf_size))
				return -EOVERFLOW;
			read_entries++;
		} else if (entry->type == LWIS_IO_ENTRY_READ_BATCH ||
			   entry->type == LWIS_IO_ENTRY_READ_BATCH_V2) {
			if (check_add_overflow(read_buf_size, entry->rw_batch.size_in_bytes,
					       &read_buf_size))
				return -EOVERFLOW;
			read_entries++;
		}
	}

	if (check_mul_overflow(read_entries, sizeof(struct lwis_io_result), &io_results_size) ||
	    check_add_overflow(io_results_size, read_buf_size, &results_size) ||
	    check_add_overflow(sizeof(struct lwis_transaction_response_header), results_size,
			       &resp_size))
		return -EOVERFLOW;

	if (results_size == 0) {
		lwis_perf_inc(LWIS_PERF_CNT_TX_WRITE_ONLY);
		transaction->resp = &transaction->inline_resp;
	} else {
		transaction->resp = kmalloc(resp_size, GFP_KERNEL);
		if (!transaction->resp)
			return -ENOMEM;
	}

	transaction->resp->id = info->id;
	transaction->resp->error_code = 0;
	transaction->resp->completion_index = 0;
	transaction->resp->num_entries = read_entries;
	transaction->resp->results_size_bytes = results_size;
	return 0;
}

static int add_transaction_to_queue_locked(struct lwis_client *client,
					   struct lwis_transaction *transaction)
{
	int ret;
	struct lwis_transaction_info *info = &transaction->info;

	if (info->is_high_priority_transaction) {
		list_add(&transaction->process_queue_node, &client->transaction_process_queue);
		ret = lwis_bus_manager_add_high_priority_client(client);
		if (ret) {
			list_del(&transaction->process_queue_node);
			INIT_LIST_HEAD(&transaction->process_queue_node);
			dev_err(client->lwis_dev->dev, "Failed to add high priority transaction");
			return ret;
		}
	} else {
		list_add_tail(&transaction->process_queue_node, &client->transaction_process_queue);
	}
	return 0;
}

/* Calling this function requires holding the client's transaction_lock. */
static int queue_transaction_locked(struct lwis_client *client,
				    struct lwis_transaction *transaction)
{
	struct lwis_transaction_event_list *event_list;
	struct lwis_transaction_info *info = &transaction->info;

	int ret;

	if (transaction->queue_immediately) {
		ret = add_transaction_to_queue_locked(client, transaction);
		if (ret)
			return ret;
		lwis_queue_device_worker(client);
	} else if (lwis_triggered_by_condition(transaction)) {
		add_pending_transaction(client, transaction);
	} else {
		event_list = event_list_find_or_create(client, info->trigger_event_id);
		if (!event_list) {
			dev_err(client->lwis_dev->dev, "Cannot create transaction event list\n");
			return -EINVAL;
		}
		list_add_tail(&transaction->event_list_node, &event_list->list);
	}
	info->submission_timestamp_ns = ktime_to_ns(lwis_get_time());

	/* Set the trigger delay if one has been specified */
	if (info->minimum_trigger_delay_ns > 0) {
		transaction->delayed_execution_timestamp =
			info->submission_timestamp_ns + info->minimum_trigger_delay_ns;
	}
	return 0;
}

int lwis_transaction_submit(struct lwis_client *client, struct lwis_transaction *transaction,
			    void *cmd, struct cmd_transaction_submit_ops *ops)
{
	struct lwis_prepared_triggers prep;
	struct lwis_transaction_info *info = &transaction->info;
	LIST_HEAD(pending_events);
	LIST_HEAD(pending_fences);
	bool should_queue_worker = false;
	int submit_err = 0;
	unsigned long flags;
	int ret;
	int i;

	ret = prepare_emit_events(client, transaction);
	if (ret)
		return ret;

	ret = prepare_response(client, transaction);
	if (ret)
		return ret;

	ret = lwis_prepare_transaction_fences_unlocked(client, transaction, &prep);
	if (ret)
		return ret;

	spin_lock_irqsave(&client->transaction_lock, flags);
	ret = check_transaction_param_locked(client, transaction,
					     /*is_level_triggered=*/info->is_level_triggered);
	if (ret)
		goto err_unlock;
	transaction->resp->id = info->id;

	if (!lwis_triggered_by_condition(transaction)) {
		ret = queue_transaction_locked(client, transaction);
		ops->populate_cmd_info_from_transaction(cmd, transaction, ret);
		spin_unlock_irqrestore(&client->transaction_lock, flags);
		lwis_cleanup_prepared_triggers(transaction, &prep);
		return ret;
	}

	transaction->pending_submit_init = true;
	add_pending_transaction(client, transaction);
	info->submission_timestamp_ns = ktime_to_ns(lwis_get_time());
	if (info->minimum_trigger_delay_ns > 0) {
		transaction->delayed_execution_timestamp =
			info->submission_timestamp_ns + info->minimum_trigger_delay_ns;
	}

	for (i = 0; i < info->trigger_condition.num_nodes; i++) {
		if (info->trigger_condition.trigger_nodes[i].type == LWIS_TRIGGER_EVENT) {
			ret = attach_prepared_event_trigger_locked(
				client, transaction,
				&info->trigger_condition.trigger_nodes[i].event, &prep.nodes[i]);
			if (ret) {
				hash_del(&transaction->pending_map_node);
				transaction->pending_submit_init = false;
				goto err_unlock;
			}
		} else {
			prep.nodes[i].pend_id->id = info->id;
		}
	}
	spin_unlock_irqrestore(&client->transaction_lock, flags);

	for (i = 0; i < info->trigger_condition.num_nodes; i++) {
		struct lwis_pending_transaction_id *pend_id;
		int cb_ret;

		if (info->trigger_condition.trigger_nodes[i].type == LWIS_TRIGGER_EVENT)
			continue;

		pend_id = prep.nodes[i].pend_id;
		cb_ret = dma_fence_add_callback(pend_id->fence, &pend_id->fence_cb,
						lwis_fence_signal_transaction_cb);
		if (cb_ret == -ENOENT) {
			prep.nodes[i].fence_status = dma_fence_get_status(pend_id->fence);
			prep.nodes[i].already_signaled = true;
			dma_fence_put(pend_id->fence);
			kfree(pend_id);
			prep.nodes[i].pend_id = NULL;
		} else if (cb_ret) {
			dma_fence_put(pend_id->fence);
			kfree(pend_id);
			prep.nodes[i].pend_id = NULL;
			if (!submit_err)
				submit_err = cb_ret;
		}
	}

	spin_lock_irqsave(&client->transaction_lock, flags);
	transaction->pending_submit_init = false;

	for (i = 0; i < info->trigger_condition.num_nodes; i++) {
		if (info->trigger_condition.trigger_nodes[i].type == LWIS_TRIGGER_EVENT)
			continue;

		if (prep.nodes[i].pend_id) {
			list_add(&prep.nodes[i].pend_id->node, &transaction->trigger_fences);
			prep.nodes[i].pend_id = NULL;
		} else if (prep.nodes[i].already_signaled) {
			int status = prep.nodes[i].fence_status;

			if (!info->is_level_triggered) {
				if (!submit_err)
					submit_err = -EINVAL;
			} else if (!transaction->queue_immediately &&
				   lwis_fence_triggered_condition_ready(transaction, status)) {
				if (status != LWIS_FENCE_STATUS_SUCCESSFULLY_SIGNALED)
					transaction->resp->error_code = -ECANCELED;
				transaction->queue_immediately = true;
			}
		}
	}

	if (submit_err) {
		hash_del(&transaction->pending_map_node);
		ret = submit_err;
		ops->populate_cmd_info_from_transaction(cmd, transaction, ret);
	} else if (transaction->resp->error_code) {
		hash_del(&transaction->pending_map_node);
		ops->populate_cmd_info_from_transaction(cmd, transaction, 0);
		cancel_transaction(client, &transaction, transaction->resp->error_code,
				   &pending_events, &pending_fences, false);
	} else if (transaction->queue_immediately) {
		hash_del(&transaction->pending_map_node);
		ret = add_transaction_to_queue_locked(client, transaction);
		if (!ret)
			should_queue_worker = true;
		ops->populate_cmd_info_from_transaction(cmd, transaction, ret);
	} else {
		ops->populate_cmd_info_from_transaction(cmd, transaction, 0);
	}

	spin_unlock_irqrestore(&client->transaction_lock, flags);
	lwis_cleanup_prepared_triggers(transaction, &prep);
	if (should_queue_worker)
		lwis_queue_device_worker(client);
	lwis_pending_events_emit(client->lwis_dev, &pending_events);
	lwis_fences_pending_signal_emit(client->lwis_dev, &pending_fences);
	return ret;

err_unlock:
	ops->populate_cmd_info_from_transaction(cmd, transaction, ret);
	spin_unlock_irqrestore(&client->transaction_lock, flags);
	lwis_cleanup_prepared_triggers(transaction, &prep);
	return ret;
}

static struct lwis_transaction *
new_repeating_transaction_iteration(struct lwis_client *client,
				    struct lwis_transaction *transaction)
{
	struct lwis_transaction *new_instance;
	uint8_t *resp_buf;

	new_instance = lwis_transaction_alloc(GFP_ATOMIC);
	if (!new_instance)
		return NULL;

	memcpy(&new_instance->info, &transaction->info, sizeof(transaction->info));
	new_instance->bundle = transaction->bundle;
	if (new_instance->bundle)
		atomic_inc(&new_instance->bundle->refcount);

	if (transaction->resp->results_size_bytes == 0) {
		new_instance->inline_resp = *transaction->resp;
		new_instance->resp = &new_instance->inline_resp;
	} else {
		resp_buf = kzalloc(sizeof(struct lwis_transaction_response_header) +
					   transaction->resp->results_size_bytes,
				   GFP_ATOMIC);
		if (!resp_buf) {
			if (new_instance->bundle)
				atomic_dec(&new_instance->bundle->refcount);
			lwis_transaction_free_obj(new_instance);
			return NULL;
		}
		memcpy(resp_buf, transaction->resp,
		       sizeof(struct lwis_transaction_response_header));
		new_instance->resp = (struct lwis_transaction_response_header *)resp_buf;
	}

	new_instance->is_weak_transaction = transaction->is_weak_transaction;
	new_instance->remaining_entries_to_process = transaction->info.num_io_entries;
	new_instance->starting_read_buf = NULL;

	INIT_LIST_HEAD(&new_instance->event_list_node);
	INIT_LIST_HEAD(&new_instance->process_queue_node);
	INIT_LIST_HEAD(&new_instance->trigger_fences);
	INIT_LIST_HEAD(&new_instance->completion_fence_list);

	return new_instance;
}

static bool should_process_in_event_context(struct lwis_client *client,
					    struct lwis_transaction *transaction)
{
	int i;
	struct lwis_transaction_info *info = &transaction->info;

	if (!transaction->info.run_in_event_context)
		return false;

	/*
	 * Callers invoke event triggers under rcu_read_lock() (and often from
	 * hardirq), so sleeping transports, delays, or blocking I/O entries
	 * must always defer to the transaction worker.
	 */
	if (client->lwis_dev->type == DEVICE_TYPE_I2C ||
	    client->lwis_dev->type == DEVICE_TYPE_SPI)
		return false;

	if (info->minimum_trigger_delay_ns > 0)
		return false;

	for (i = 0; i < info->num_io_entries; ++i) {
		if (info->io_entries[i].type == LWIS_IO_ENTRY_POLL ||
		    info->io_entries[i].type == LWIS_IO_ENTRY_POLL_SHORT ||
		    info->io_entries[i].type == LWIS_IO_ENTRY_WAIT ||
		    info->io_entries[i].type == LWIS_IO_ENTRY_WRITE_TO_BUFFER)
			return false;
	}

	return true;
}

int lwis_transaction_event_trigger(struct lwis_client *client, int64_t event_id,
				   int64_t event_counter, int64_t event_timestamp,
				   struct list_head *pending_events)
{
	unsigned long flags;
	struct lwis_transaction_event_list *event_list;
	struct list_head *it_tran, *it_tran_tmp;
	struct lwis_transaction *transaction = NULL;
	struct lwis_transaction *weak_transaction = NULL;
	struct lwis_transaction *new_instance;
	int64_t trigger_counter = 0;
	struct list_head pending_fences;
	struct list_head local_process_list;
	bool queued = false;
	int ret;

	INIT_LIST_HEAD(&pending_fences);
	INIT_LIST_HEAD(&local_process_list);

	/* Find event list that matches the trigger event ID. */
	spin_lock_irqsave(&client->transaction_lock, flags);
	if (event_id & LWIS_OVERFLOW_IRQ_EVENT_FLAG)
		event_id = event_id ^ LWIS_OVERFLOW_IRQ_EVENT_FLAG;

	event_list = event_list_find(client, event_id);
	if (event_list == NULL || list_empty(&event_list->list)) {
		spin_unlock_irqrestore(&client->transaction_lock, flags);
		return 0;
	}

	list_for_each_safe(it_tran, it_tran_tmp, &event_list->list) {
		transaction = list_entry(it_tran, struct lwis_transaction, event_list_node);
		/* The trigger event of the transaction happens */
		transaction->triggered_event_timestamp = event_timestamp;
		if (transaction->is_weak_transaction) {
			weak_transaction = transaction;
			transaction = pending_transaction_peek(client, weak_transaction->id);
			if (transaction == NULL) {
				/* It means the transaction is already executed or is canceled. */
				list_del(&weak_transaction->event_list_node);
				if (weak_transaction->precondition_fence)
					dma_fence_put(weak_transaction->precondition_fence);
				lwis_transaction_free_obj(weak_transaction);
				continue;
			}

			if (transaction->resp->error_code) {
				if (transaction->pending_submit_init)
					continue;
				list_del(&weak_transaction->event_list_node);
				if (weak_transaction->precondition_fence)
					dma_fence_put(weak_transaction->precondition_fence);
				lwis_transaction_free_obj(weak_transaction);
				hash_del(&transaction->pending_map_node);
				ret = add_transaction_to_queue_locked(client, transaction);
				if (ret)
					cancel_transaction(client, &transaction,
							   transaction->resp->error_code,
							   pending_events, &pending_fences, false);
				else
					queued = true;
				continue;
			}

			if (lwis_event_triggered_condition_ready(transaction, weak_transaction,
								 event_id, event_counter)) {
				lwis_debug_dev_info(
					client->lwis_dev->dev,
					"lwis_fence event id-%lld counter-%lld triggered transaction id %llu",
					event_id, event_counter, transaction->info.id);
				if (transaction->pending_submit_init) {
					transaction->queue_immediately = true;
					continue;
				}
				hash_del(&transaction->pending_map_node);

				if (should_process_in_event_context(client, transaction)) {
					list_del_init(&transaction->event_list_node);
					list_add_tail(&transaction->event_list_node,
						      &local_process_list);
				} else {
					list_del_init(&transaction->event_list_node);
					ret = add_transaction_to_queue_locked(client, transaction);
					if (ret)
						cancel_transaction(client, &transaction, ret,
								   pending_events, &pending_fences,
								   false);
					else
						queued = true;
				}
			}
			continue;
		}

		if (transaction->resp->error_code) {
			list_del_init(&transaction->event_list_node);
			ret = add_transaction_to_queue_locked(client, transaction);
			if (ret)
				cancel_transaction(client, &transaction,
						   transaction->resp->error_code,
						   pending_events, &pending_fences, false);
			else
				queued = true;
			continue;
		}

		/*
		 * Compare current event with trigger event counter to make
		 * sure this transaction needs to be executed now.
		 */
		trigger_counter = transaction->info.trigger_event_counter;
		if (trigger_counter == LWIS_EVENT_COUNTER_ON_NEXT_OCCURRENCE ||
		    trigger_counter == event_counter) {
			if (should_process_in_event_context(client, transaction)) {
				list_del_init(&transaction->event_list_node);
				list_add_tail(&transaction->event_list_node, &local_process_list);
			} else {
				list_del_init(&transaction->event_list_node);
				ret = add_transaction_to_queue_locked(client, transaction);
				if (ret)
					cancel_transaction(client, &transaction, ret,
							   pending_events, &pending_fences, false);
				else
					queued = true;
			}
		} else if (trigger_counter == LWIS_EVENT_COUNTER_EVERY_TIME) {
			new_instance = new_repeating_transaction_iteration(client, transaction);
			if (!new_instance) {
				transaction->resp->error_code = -ENOMEM;
				list_del_init(&transaction->event_list_node);
				ret = add_transaction_to_queue_locked(client, transaction);
				if (ret)
					cancel_transaction(client, &transaction,
							   transaction->resp->error_code,
							   pending_events, &pending_fences, false);
				else
					queued = true;
				continue;
			}
			if (should_process_in_event_context(client, new_instance)) {
				list_add_tail(&new_instance->event_list_node, &local_process_list);
			} else {
				ret = add_transaction_to_queue_locked(client, new_instance);
				if (ret)
					cancel_transaction(client, &new_instance, ret,
							   pending_events, &pending_fences, false);
				else
					queued = true;
			}
		}
	}

	spin_unlock_irqrestore(&client->transaction_lock, flags);

	/* Process transactions in event context without holding the lock */
	list_for_each_safe(it_tran, it_tran_tmp, &local_process_list) {
		transaction = list_entry(it_tran, struct lwis_transaction, event_list_node);
		list_del_init(&transaction->event_list_node);

		process_transaction(client, &transaction, pending_events, &pending_fences,
				    /*skip_err=*/false, /*check_transaction_limit=*/false,
				    /*run_in_irq_context=*/true);
	}

	if (queued)
		lwis_queue_device_worker(client);

	lwis_fences_pending_signal_emit(client->lwis_dev, &pending_fences);

	return 0;
}

void lwis_transaction_fence_trigger(struct lwis_client *client, struct dma_fence *fence,
				    int64_t transaction_id)
{
	unsigned long flags = 0;
	struct lwis_transaction *transaction;
	bool queued = false;
	int ret;
	LIST_HEAD(pending_events);
	LIST_HEAD(pending_fences);

	spin_lock_irqsave(&client->transaction_lock, flags);
	transaction = pending_transaction_peek(client, transaction_id);
	if (transaction == NULL) {
		/* It means the transaction is already executed or is canceled. */
		lwis_debug_dev_info(
			client->lwis_dev->dev,
			"dma_fence %p did NOT triggered transaction id %llu, seems already triggered",
			fence, transaction_id);
	} else {
		int fence_status = dma_fence_get_status_locked(fence);

		if (lwis_fence_triggered_condition_ready(transaction, fence_status)) {
			if (transaction->pending_submit_init) {
				if (fence_status != LWIS_FENCE_STATUS_SUCCESSFULLY_SIGNALED)
					transaction->resp->error_code = -ECANCELED;
				transaction->queue_immediately = true;
			} else {
				hash_del(&transaction->pending_map_node);
				if (fence_status == LWIS_FENCE_STATUS_SUCCESSFULLY_SIGNALED) {
					ret = add_transaction_to_queue_locked(client, transaction);
					if (ret) {
						cancel_transaction(client, &transaction, ret,
								   &pending_events, &pending_fences,
								   false);
					} else {
						queued = true;
						lwis_debug_dev_info(
							client->lwis_dev->dev,
							"dma_fence %p triggered transaction id %llu",
							fence, transaction->info.id);
					}
				} else {
					cancel_transaction(client, &transaction, -ECANCELED,
							   &pending_events, &pending_fences, false);
				}
			}
		}
	}
	spin_unlock_irqrestore(&client->transaction_lock, flags);

	if (queued)
		lwis_queue_device_worker(client);

	lwis_pending_events_emit(client->lwis_dev, &pending_events);
	lwis_fences_pending_signal_defer(&pending_fences);
}

/*
 * Calling this function requires holding the client's transaction_lock.
 */
static int cancel_waiting_transaction_locked(struct lwis_client *client, int64_t id, int depth)
{
	int i;
	struct hlist_node *tmp;
	struct list_head *it_tran, *it_tran_tmp;
	struct lwis_transaction_event_list *it_evt_list;
	struct lwis_transaction *transaction;

	if (depth >= MAX_NESTED_CANCEL_DEPTH)
		return -ELOOP;

	/* Search O(1) pending_transactions table first. */
	hash_for_each_possible_safe(client->pending_transactions, transaction, tmp,
				    pending_map_node, id) {
		if (transaction->info.id == id) {
			if (transaction->resp->error_code == -ECANCELED)
				return 0;
			transaction->resp->error_code = -ECANCELED;
			for (i = 0; i < transaction->info.num_nested_transactions &&
				    i < LWIS_NESTED_TRANSACTION_MAX;
			     ++i) {
				if (cancel_waiting_transaction_locked(
					    client, transaction->info.nested_transaction_ids[i],
					    depth + 1)) {
					dev_err(client->lwis_dev->dev,
						"Nested transaction with id %llu not found",
						transaction->info.nested_transaction_ids[i]);
				}
			}
			return 0;
		}
	}

	/* Fall back to scanning transactions triggered by events. */
	hash_for_each_safe(client->transaction_list, i, tmp, it_evt_list, node) {
		list_for_each_safe(it_tran, it_tran_tmp, &it_evt_list->list) {
			transaction = list_entry(it_tran, struct lwis_transaction, event_list_node);
			if (transaction->is_weak_transaction)
				continue;
			if (transaction->info.id == id) {
				transaction->resp->error_code = -ECANCELED;
				return 0;
			}
		}
	}

	return -ENOENT;
}

int lwis_transaction_cancel(struct lwis_client *client, int64_t id)
{
	int ret;
	unsigned long flags;

	spin_lock_irqsave(&client->transaction_lock, flags);
	ret = cancel_waiting_transaction_locked(client, id, 0);
	spin_unlock_irqrestore(&client->transaction_lock, flags);

	return ret;
}
