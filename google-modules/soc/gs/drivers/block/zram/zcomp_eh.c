// SPDX-License-Identifier: GPL-2.0

#include <linux/module.h>
#include <linux/blkdev.h>
#include <linux/sched/mm.h>

#include "zram_drv.h"
#include "zcomp_eh.h"

static struct kmem_cache *zcomp_cookie_cachep;

struct zcomp_eh_plug_cb {
	struct blk_plug_cb cb;
	struct list_head req_list;
	unsigned int count;
};

static int zcomp_flush_list(struct zcomp_eh *zcomp_eh,
			    struct list_head *req_list, unsigned int *count)
{
	unsigned int nr = *count;
	int err;

	if (!nr || list_empty(req_list)) {
		*count = 0;
		return 0;
	}

	zram_perf_inc(list_first_entry(req_list, struct zcomp_cookie, list)->zram,
		      ZRAM_PERF_PLUG_FLUSHES);

	err = eh_compress_batch(zcomp_eh->eh_dev, req_list, nr);
	if (unlikely(err)) {
		/*
		 * Admission closed (suspend/remove): park the refused batch on
		 * the shared fallback list so eh_resume() -> zcomp_eh_drain()
		 * or zcomp_eh_destroy() -> zcomp_abandon_requests() retires it.
		 */
		spin_lock(&zcomp_eh->request_lock);
		list_splice_tail_init(req_list, &zcomp_eh->request_list);
		zcomp_eh->pend_request += nr;
		spin_unlock(&zcomp_eh->request_lock);
	}

	*count = 0;
	return err;
}

static int zcomp_flush(struct zcomp_eh *zcomp_eh)
{
	LIST_HEAD(req_list);
	unsigned int count;

	spin_lock(&zcomp_eh->request_lock);
	list_splice_init(&zcomp_eh->request_list, &req_list);
	count = zcomp_eh->pend_request;
	zcomp_eh->pend_request = 0;
	spin_unlock(&zcomp_eh->request_lock);

	return zcomp_flush_list(zcomp_eh, &req_list, &count);
}

static void zcomp_unplug(struct blk_plug_cb *cb, bool from_schedule)
{
	struct zcomp_eh_plug_cb *plug_cb =
		container_of(cb, struct zcomp_eh_plug_cb, cb);
	struct zcomp_eh *zcomp_eh = cb->data;

	if (plug_cb->count)
		zcomp_flush_list(zcomp_eh, &plug_cb->req_list, &plug_cb->count);
	kfree(plug_cb);
}

/*
 * Hand any cookies parked on the suspend fallback list back to the device.
 */
static void zcomp_eh_drain(void *priv)
{
	struct zcomp_eh *zcomp_eh = priv;
	unsigned int noio_flag;

	/*
	 * This runs on behalf of the suspending/resuming task, not the
	 * submitter, so it does not carry the submitter's PF_MEMALLOC.
	 */
	noio_flag = memalloc_noreclaim_save();
	zcomp_flush(zcomp_eh);
	memalloc_noreclaim_restore(noio_flag);
}

/*
 * Retire batched cookies the device refused. zcomp_flush_list() parks refused
 * cookies on request_list for a later flush that cannot come once this object
 * is gone, so fail their BIOs and free them here.
 */
static void zcomp_abandon_requests(struct zcomp_eh *zcomp_eh)
{
	LIST_HEAD(req_list);
	struct zcomp_cookie *cookie;

	spin_lock(&zcomp_eh->request_lock);
	list_splice_init(&zcomp_eh->request_list, &req_list);
	zcomp_eh->pend_request = 0;
	spin_unlock(&zcomp_eh->request_lock);

	while ((cookie = list_first_entry_or_null(&req_list,
						  struct zcomp_cookie, list))) {
		list_del(&cookie->list);
		bio_io_error(cookie->bio);
		kmem_cache_free(zcomp_cookie_cachep, cookie);
	}
}

static struct zcomp_eh_done_batch *zcomp_eh_get_batch(struct zcomp_eh *zcomp_eh)
{
	struct llist_node *node;

	/* eh_comp_thread is the sole consumer of done_free */
	node = llist_del_first(&zcomp_eh->done_free);
	if (!node)
		return NULL;

	return llist_entry(node, struct zcomp_eh_done_batch, free_node);
}

static void zcomp_eh_done_run(struct zcomp_eh *zcomp_eh,
			      struct zcomp_eh_done_batch *batch,
			      bool inline_run)
{
	void *cookies[ZCOMP_EH_DONE_BATCH_SIZE];
	unsigned int i, nr = batch->nr;

	for (i = 0; i < nr; i++) {
		struct zcomp_eh_done_item *it = &batch->items[i];

		zcomp_publish_buffer(it->zram, it->index, it->handle,
				     it->len, zcomp_eh->prio);
		bio_endio(it->bio);
#ifdef CONFIG_ZRAM_GS_PERF_STAT
		zram_perf_record_hist(it->zram, ZRAM_HIST_WRITE_E2E,
				      ktime_get_ns() - it->cookie->submit_ns);
		zram_perf_inc(it->zram, inline_run ?
			      ZRAM_PERF_DONE_INLINE_PAGES :
			      ZRAM_PERF_DONE_WQ_PAGES);
#endif
		cookies[i] = it->cookie;
	}

	kmem_cache_free_bulk(zcomp_cookie_cachep, nr, cookies);
	batch->nr = 0;

	/*
	 * Release nr_inflight only after every BIO in the batch has ended so
	 * eh_suspend() / eh_destroy() never observe zero with live BIOs.
	 */
	eh_request_done_batch(zcomp_eh->eh_dev, nr);
}

static void zcomp_eh_done_work(struct work_struct *work)
{
	struct zcomp_eh_done_batch *batch =
		container_of(work, struct zcomp_eh_done_batch, work);
	struct zcomp_eh *zcomp_eh = batch->zcomp_eh;
	unsigned int noreclaim;

	/*
	 * This work used to run on the compression thread, which holds
	 * PF_MEMALLOC. Nothing in it allocates, but it is on the swap-out
	 * completion path, where that guarantee is the difference between a
	 * slow write and a failed one. Keep it.
	 */
	noreclaim = memalloc_noreclaim_save();
	zcomp_eh_done_run(zcomp_eh, batch, false);
	memalloc_noreclaim_restore(noreclaim);

	/*
	 * Return after eh_request_done_batch(); llist_add() publishes the
	 * finished batch back to eh_comp_thread locklessly.
	 */
	llist_add(&batch->free_node, &zcomp_eh->done_free);
}

static void zcomp_eh_dispatch_batch(struct zcomp_eh *zcomp_eh,
				    struct zcomp_eh_done_batch *batch)
{
	zram_perf_inc(batch->items[0].zram, ZRAM_PERF_DONE_WQ_ENQUEUES);
	queue_work(zcomp_eh->done_wq, &batch->work);
}

static void zcomp_eh_flush_done(void *priv, bool ring_idle)
{
	struct zcomp_eh *zcomp_eh = priv;
	struct zcomp_eh_done_batch *batch = zcomp_eh->cur_batch;

	if (!batch || !batch->nr)
		return;

	/*
	 * While hardware is actively retiring more descriptors, let small
	 * partial batches coalesce to at least half a batch before waking an
	 * unbound worker. When the ring goes idle or before an IRQ sleep
	 * (@ring_idle == true), always flush immediately.
	 */
	if (!ring_idle && batch->nr < ZCOMP_EH_DONE_BATCH_SIZE / 2)
		return;

	zcomp_eh->cur_batch = NULL;
	if (ring_idle && batch->nr <= ZCOMP_EH_INLINE_MAX) {
		zcomp_eh_done_run(zcomp_eh, batch, true);
		llist_add(&batch->free_node, &zcomp_eh->done_free);
		return;
	}

	zcomp_eh_dispatch_batch(zcomp_eh, batch);
}

static bool zcomp_eh_compress_done(int error, void *buffer,
				   unsigned int size, void *priv)
{
	struct zcomp_cookie *cookie = priv;
	struct zram *zram = cookie->zram;
	struct zcomp_eh *zcomp_eh = cookie->zcomp_eh;
	u32 index = cookie->index;
	struct bio *bio = cookie->bio;
	struct page *page = cookie->page;
	unsigned long handle = 0;
	unsigned int len = 0;
	struct zcomp_eh_done_batch *batch;
	struct zcomp_eh_done_item *it;

	/*
	 * The store has to happen here. @buffer belongs to the descriptor
	 * ring slot this request just vacated and may be overwritten as soon
	 * as the completion returns, so nothing that reads it may be
	 * deferred.
	 */
	if (!error)
		error = zcomp_store_buffer(buffer, size, zram, page, &handle,
					   &len);

	if (unlikely(error)) {
		if (bio_op(bio) == REQ_OP_WRITE)
			atomic64_inc(&zram->stats.failed_writes);
		else
			atomic64_inc(&zram->stats.failed_reads);
		bio_io_error(bio);
		kmem_cache_free(zcomp_cookie_cachep, cookie);
		return false;
	}

	batch = zcomp_eh->cur_batch;
	if (!batch) {
		batch = zcomp_eh_get_batch(zcomp_eh);
		if (unlikely(!batch)) {
			/*
			 * Pool exhausted. Finish inline rather than fail the
			 * write -- reclaim only retries the same page.
			 */
			zcomp_publish_buffer(zram, index, handle, len,
					     zcomp_eh->prio);
			bio_endio(bio);
#ifdef CONFIG_ZRAM_GS_PERF_STAT
			zram_perf_record_hist(zram, ZRAM_HIST_WRITE_E2E,
					      ktime_get_ns() -
					      cookie->submit_ns);
			zram_perf_inc(zram, ZRAM_PERF_DONE_INLINE_PAGES);
#endif
			kmem_cache_free(zcomp_cookie_cachep, cookie);
			return false;
		}
		batch->nr = 0;
		zcomp_eh->cur_batch = batch;
	}

	it = &batch->items[batch->nr++];
	it->zram = zram;
	it->cookie = cookie;
	it->bio = bio;
	it->handle = handle;
	it->len = len;
	it->index = index;

	if (batch->nr == ZCOMP_EH_DONE_BATCH_SIZE) {
		zcomp_eh->cur_batch = NULL;
		zcomp_eh_dispatch_batch(zcomp_eh, batch);
	}

	return true;
}

static int zcomp_eh_compress(struct zcomp *comp, u32 index, struct page *page,
				struct bio *bio)
{
	struct zcomp_eh *zcomp_eh = comp->private;
	struct blk_plug_cb *cb;
	struct zcomp_cookie *cookie;
	int err;

	WARN_ON(in_interrupt());

	cookie = kmem_cache_alloc(zcomp_cookie_cachep, GFP_KERNEL);
	if (!cookie)
		return -ENOMEM;

	cookie->zram = comp->zram;
	cookie->zcomp_eh = zcomp_eh;
	cookie->index = index;
	cookie->page = page;
	cookie->bio = bio;
#ifdef CONFIG_ZRAM_GS_PERF_STAT
	cookie->submit_ns = ktime_get_ns();
#endif

	bio_inc_remaining(bio);

	cb = blk_check_plugged(zcomp_unplug, zcomp_eh,
			       sizeof(struct zcomp_eh_plug_cb));
	if (cb) {
		struct zcomp_eh_plug_cb *plug_cb =
			container_of(cb, struct zcomp_eh_plug_cb, cb);

		if (!plug_cb->req_list.next)
			INIT_LIST_HEAD(&plug_cb->req_list);

		list_add_tail(&cookie->list, &plug_cb->req_list);
		plug_cb->count++;
		zram_perf_inc(comp->zram, ZRAM_PERF_PLUG_APPENDED);

		if (plug_cb->count >= ZCOMP_BLK_MAX_REQUEST_COUNT)
			zcomp_flush_list(zcomp_eh, &plug_cb->req_list,
					 &plug_cb->count);
		return 0;
	}

	err = eh_compress_page(zcomp_eh->eh_dev, page, cookie);
	if (err) {
		/*
		 * No descriptor was allocated, so zcomp_eh_compress_done()
		 * -- the only other place the BIO and the cookie are
		 * released -- can never run for it. bio_io_error() drops the
		 * extra reference taken above and marks the write failed, so
		 * the caller's bio_endio still balances; without it the
		 * submitter waits on the BIO forever, holding the swap page.
		 */
		bio_io_error(bio);
		kmem_cache_free(zcomp_cookie_cachep, cookie);
	}

	return err;
}

static int zcomp_eh_decompress(struct zcomp *comp, void *src,
			unsigned int src_len, struct page *page)
{
	struct zcomp_eh *zcomp_eh = comp->private;

	return eh_decompress_page(zcomp_eh->eh_dev, src, src_len, page);
}

static void zcomp_eh_destroy(struct zcomp *comp)
{
	struct zcomp_eh *zcomp_eh = comp->private;

	/*
	 * Flush anything still batched on the block plug. zcomp_eh_compress()
	 * appends cookies to request_list and takes a bio reference for each
	 * without counting them in nr_inflight, so nothing else retires them,
	 * and a later zcomp_unplug() would run against the freed zcomp_eh.
	 * A refusal is reachable here -- eh_of_remove() leaves a claimed
	 * device alive for the upper layer to destroy, and eh_compress_page()
	 * refuses everything once removed is set -- and zcomp_flush() returns
	 * a refused cookie to that list for a flush that cannot come.
	 */
	if (zcomp_flush(zcomp_eh))
		zcomp_abandon_requests(zcomp_eh);

	/*
	 * Quiesce the device before destroying the workqueue it feeds.
	 * eh_destroy() waits for nr_inflight to reach zero, so the queue is
	 * empty when destroy_workqueue() runs. The order is load-bearing:
	 * destroy_workqueue() waits only for work already queued, and the
	 * compression thread outlives it, so it would keep queueing
	 * completions that __queue_work() drops -- those bios would never
	 * be ended and nr_inflight would never return to zero.
	 */
	eh_destroy(zcomp_eh->eh_dev);
	free_percpu(zcomp_eh->scratch);
	destroy_workqueue(zcomp_eh->done_wq);
	kvfree(zcomp_eh->done_batches);
	kfree(zcomp_eh);
	module_put(THIS_MODULE);
}

static int zcomp_eh_init_done(struct zcomp_eh *zcomp_eh)
{
	unsigned int i;

	zcomp_eh->done_batches = kvcalloc(ZCOMP_EH_DONE_BATCH_POOL,
					  sizeof(*zcomp_eh->done_batches),
					  GFP_KERNEL);
	if (!zcomp_eh->done_batches)
		return -ENOMEM;

	init_llist_head(&zcomp_eh->done_free);
	zcomp_eh->cur_batch = NULL;
	for (i = 0; i < ZCOMP_EH_DONE_BATCH_POOL; i++) {
		struct zcomp_eh_done_batch *b = &zcomp_eh->done_batches[i];

		INIT_WORK(&b->work, zcomp_eh_done_work);
		b->zcomp_eh = zcomp_eh;
		llist_add(&b->free_node, &zcomp_eh->done_free);
	}

	/*
	 * Unbound and high-priority so batched swap-out completions fan out
	 * off eh_comp_thread without being starved behind low-priority user
	 * threads during heavy writeback bursts.
	 *
	 * Not WQ_FREEZABLE: the suspend path waits on the in-flight count
	 * that these workers release, so freezing them there would deadlock.
	 */
	zcomp_eh->done_wq = alloc_workqueue("zcomp_eh_done",
					    WQ_UNBOUND | WQ_MEM_RECLAIM |
					    WQ_HIGHPRI, 0);
	if (!zcomp_eh->done_wq) {
		kvfree(zcomp_eh->done_batches);
		zcomp_eh->done_batches = NULL;
		return -ENOMEM;
	}

	return 0;
}

static int zcomp_eh_create(struct zcomp *comp, const char *name)
{
	struct zcomp_eh *zcomp_eh;
	int cpu;

	zcomp_eh = kmalloc(sizeof(*zcomp_eh), GFP_KERNEL);
	if (!zcomp_eh)
		return -ENOMEM;

	INIT_LIST_HEAD(&zcomp_eh->request_list);
	spin_lock_init(&zcomp_eh->request_lock);
	zcomp_eh->pend_request = 0;
	zcomp_eh->prio = comp->prio;
	zcomp_eh->done_batches = NULL;
	zcomp_eh->cur_batch = NULL;
	zcomp_eh->scratch = NULL;

	if (zcomp_eh_init_done(zcomp_eh)) {
		kfree(zcomp_eh);
		return -ENOMEM;
	}

	zcomp_eh->eh_dev = eh_create(zcomp_eh_compress_done, zcomp_eh_drain,
				     zcomp_eh);
	if (IS_ERR(zcomp_eh->eh_dev)) {
		destroy_workqueue(zcomp_eh->done_wq);
		kvfree(zcomp_eh->done_batches);
		kfree(zcomp_eh);
		return -ENODEV;
	}
	eh_set_flush_done(zcomp_eh->eh_dev, zcomp_eh_flush_done);

	zcomp_eh->scratch = alloc_percpu(unsigned long);
	if (!zcomp_eh->scratch) {
		eh_destroy(zcomp_eh->eh_dev);
		destroy_workqueue(zcomp_eh->done_wq);
		kvfree(zcomp_eh->done_batches);
		kfree(zcomp_eh);
		return -ENOMEM;
	}

	for_each_possible_cpu(cpu)
		*per_cpu_ptr(zcomp_eh->scratch, cpu) =
			(unsigned long)eh_dcmd_scratch(zcomp_eh->eh_dev, cpu);

	comp->scratch = zcomp_eh->scratch;
	comp->private = zcomp_eh;
	__module_get(THIS_MODULE);

	return 0;
}

const struct zcomp_operation zcomp_eh_op = {
	.create = zcomp_eh_create,
	.destroy = zcomp_eh_destroy,
	.compress_async = zcomp_eh_compress,
	.decompress = zcomp_eh_decompress,
};

static int __init zcomp_eh_init(void)
{
	int ret;

	zcomp_cookie_cachep = kmem_cache_create("zcomp_cookie",
						sizeof(struct zcomp_cookie),
						0, 0, NULL);
	if (!zcomp_cookie_cachep)
		return -ENOMEM;

	ret = zcomp_register("lz77eh", &zcomp_eh_op);
	if (ret)
		kmem_cache_destroy(zcomp_cookie_cachep);

	return ret;
}

static void __exit zcomp_eh_exit(void)
{
	zcomp_unregister("lz77eh");
	kmem_cache_destroy(zcomp_cookie_cachep);
}

module_init(zcomp_eh_init);
module_exit(zcomp_eh_exit);
MODULE_LICENSE("GPL");
