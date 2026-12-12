/* SPDX-License-Identifier: GPL-2.0-or-later */

#ifndef _ZCOMP_EH_H_
#define _ZCOMP_EH_H_

#include <linux/eh.h>
#include <linux/bio.h>
#include <linux/llist.h>

#define BATCH_ZCOMP_REQUEST (128)

/* The 32 is align with SWAP_CLUSTER_MAX and BLK_MAX_REQUEST_COUNT */
#define ZCOMP_BLK_MAX_REQUEST_COUNT 32

/*
 * Sizing for batched completion handoff off eh_comp_thread:
 * 64 batches x 64 items = 4096 buffered completions (matches EH FIFO depth),
 * eliminating per-page workqueue churn and pool exhaustion under burst writes.
 */
#define ZCOMP_EH_DONE_BATCH_SIZE	64U
#define ZCOMP_EH_DONE_BATCH_POOL	64U
#define ZCOMP_EH_INLINE_MAX		8U

/*
 * For compression request, zcomp generates a cookie and pass it to
 * the zcomp instance. The zcomp instance need to call zcomp_copy_buffer
 * with this cookie when it completes the compression.
 */
struct zcomp_cookie {
	struct zram *zram; /* zram instance generated the cookie */
	struct zcomp_eh *zcomp_eh;
	u32 index; /* requested page-sized block index in zram block */
	struct page *page; /* requested page for compression */
	struct bio *bio;
#ifdef CONFIG_ZRAM_GS_PERF_STAT
	u64 submit_ns;
#endif
	union {
		struct list_head list; /* cookie_pool / plug request_list */
		struct llist_node eh_node; /* lockless eh sw_fifo node */
	};
};

struct zcomp_cookie_pool {
	struct list_head head;
	int count;
	spinlock_t lock;
};

/*
 * One completed compression ready to publish into its zram slot and end its
 * BIO. Holds no reference to EH descriptor ring buffers because the payload
 * was already copied into zsmalloc inline on eh_comp_thread.
 */
struct zcomp_eh_done_item {
	struct zram *zram;
	struct zcomp_cookie *cookie;
	struct bio *bio;
	unsigned long handle;
	unsigned int len;
	u32 index;
};

struct zcomp_eh_done_batch {
	struct work_struct work;
	struct llist_node free_node;
	struct zcomp_eh *zcomp_eh;
	unsigned int nr;
	struct zcomp_eh_done_item items[ZCOMP_EH_DONE_BATCH_SIZE];
};

struct zcomp_eh {
	struct eh_device *eh_dev;
	unsigned long __percpu *scratch;
	struct zcomp_cookie_pool cookie_pool;
	unsigned long pend_request;
	struct list_head request_list;
	u32 prio;
	spinlock_t request_lock;

	struct workqueue_struct *done_wq;
	struct zcomp_eh_done_batch *done_batches;
	struct llist_head done_free; /* MPSC return, eh_comp_thread sole pop */
	struct zcomp_eh_done_batch *cur_batch; /* eh_comp_thread private */
};

#endif /* _ZCOMP_EH_H_ */
