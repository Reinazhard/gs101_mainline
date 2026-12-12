// SPDX-License-Identifier: GPL-2.0 only
/*
 *  Emerald Hill compression engine driver internal header
 *
 *  Copyright (C) 2020 Google LLC
 *  Author: Petri Gynther <pgynther@google.com>
 */
#ifndef _EH_INTERNAL_H
#define _EH_INTERNAL_H

#include <linux/eh.h>
#include "eh_regs.h"
#include <linux/bitops.h>
#include <linux/ktime.h>
#include <linux/llist.h>
#include <linux/pm_qos.h>
#include <linux/spinlock_types.h>
#include <linux/wait.h>

enum eh_perf_counter {
	EH_PERF_DCMD_POLL_ITERS,
	EH_PERF_DCMD_DMA_MAPS,
	EH_PERF_DCMD_BOUNCE_COPIES,
	EH_PERF_COMP_PAGES_SUBMITTED,
	EH_PERF_COMP_DIRECT_SUBMITS,
	EH_PERF_COMP_SW_FIFO_FALLBACKS,
	EH_PERF_COMP_DOORBELLS,
	EH_PERF_COMP_REFILL_BATCHES,
	EH_PERF_COMP_IRQ_WAITS,
	EH_PERF_COMP_IRQS,
	EH_PERF_CDESC_COMPRESSED,
	EH_PERF_CDESC_COPIED,
	EH_PERF_CDESC_ABORT,
	EH_PERF_CDESC_ZERO,
	EH_PERF_CDESC_ERR,
	EH_PERF_NR_COUNTERS,
};

#ifdef CONFIG_GOOGLE_EH_PERF_STAT
#define EH_PERF_HIST_BUCKETS 16

struct eh_lat_hist {
	u64 count;
	u64 total_ns;
	u64 max_ns;
	u64 buckets[EH_PERF_HIST_BUCKETS];
};

struct eh_perf_stat {
	struct eh_lat_hist dcmd_total;
	struct eh_lat_hist dcmd_poll;
	u64 cnt[EH_PERF_NR_COUNTERS];
};
#endif

/*
 * Compact per-slot completion metadata (16 bytes -> 4 slots per 64B cacheline).
 * Batch reaping and batch refilling walk consecutive slots sequentially on
 * eh_comp_thread, so packing 4 entries per cacheline cuts L1D misses 4x and
 * saves 192 KB compared to cacheline padding.
 */
struct eh_completion {
	void *priv;
	dma_addr_t src_dma;
};

#define EH_MAX_DCMD 8

#define EH_QUIRK_IGNORE_GCTRL_RESET BIT(0)

/*
 * Unbounded MPSC software overflow queue:
 * - Producers push locklessly onto @submit_list via llist_add().
 * - eh_comp_thread is the sole consumer; it detaches @submit_list in O(1) via
 *   llist_del_all(), reverses to FIFO order, and appends to its private
 *   [@head .. @tail] singly-linked queue without holding any lock.
 */
struct eh_sw_fifo {
	struct llist_head submit_list;
	struct llist_node *head;
	struct llist_node *tail;
	bool draining;
};

/*
 * Per-CPU pre-mapped decompression input staging page.
 */
struct eh_bounce_buf {
	struct page *page;
	void *vaddr;
	dma_addr_t dma;
};

/*
 * Dedicated cacheline per decompression command set so concurrent CPUs
 * waiting via ARM64 WFE on coherent status writes do not false-share.
 */
struct eh_dcmd_status_slot {
	unsigned long status;
} ____cacheline_aligned_in_smp;

struct eh_device {
	struct list_head eh_dev_list;

	/* hardware characteristics */

	/* how many decompression command sets are implemented */
	unsigned int decompr_cmd_count;

	/* relating to the fifo and masks used to do related calculations */
	u32 fifo_size;
	u32 fifo_index_mask;
	u32 fifo_color_mask;

	/* cached copy of HW write index */
	unsigned int write_index;

	/* cached copy of HW complete index */
	unsigned int complete_index;

	__iomem unsigned char *regs;

	/* page-aligned compression command descriptor ring */
	struct page *fifo_page;
	dma_addr_t fifo_dma;
	unsigned int fifo_order;
	void *fifo;

	spinlock_t fifo_prod_lock;

	/* Array of completions to keep track of each ongoing compression */
	struct eh_completion *completions;

	/* Pre-allocated destination pages and DMA mappings for compression */
	struct page **compr_pages;
	dma_addr_t *compr_dma;

	struct eh_dcmd_status_slot decompr_status[EH_MAX_DCMD] ____cacheline_aligned;
	dma_addr_t decompr_status_dma;
	bool dcmd_status_in_mem;
	/* Per-CPU pre-mapped bounce/scratch pages for decompression input */
	struct eh_bounce_buf __percpu *bounce;

	unsigned long rd_dma_attrs;
	unsigned long wr_dma_attrs;
	unsigned long coh_dma_attrs;
	struct swait_queue_head cirq_wq;
	bool sync_comp_irq;
	int comp_irq;

	/*
	 * Set once eh_of_remove() has torn the hardware down. eh_create() and
	 * eh_destroy() must not hand out or re-publish a device whose buffers
	 * have been released.
	 */
	bool removed;

	/*
	 * Set while suspended or during eh_destroy() drain so new submissions
	 * are refused cleanly while in-flight work drains to zero.
	 */
	bool suspended;
	bool destroying;

	/* parent device */
	struct device *dev;

	/* EH clock */
	struct clk *clk;

	int error_irq;

	/*
	 * no interrupts, need to use a polling
	 * We use the polling for the HW validation testing .
	 */
#define EH_POLL_DELAY_MS 500

	unsigned short quirks;

	struct task_struct *comp_thread;
	wait_queue_head_t comp_wq;
	atomic_t nr_request;

	eh_cb_fn comp_callback;

	/*
	 * Every request the device has accepted and not yet fully completed:
	 * hardware ring + software FIFO + the in-callback window.
	 *
	 * nr_request covers only the ring, so it cannot answer "is the device
	 * idle" on its own. A request parked in the software FIFO in
	 * particular was invisible to eh_suspend() entirely, which is what let
	 * the clock be gated with work still outstanding and stranded the
	 * submitter's BIO reference forever.
	 *
	 * Incremented before the request becomes visible to the drain
	 * decision, and decremented only after the completion callback has
	 * released the BIO, so a non-zero value always means there is work
	 * that must not be abandoned.
	 *
	 * Also covers every synchronous decompression, from the admission test
	 * in eh_decompress_page() until its last status read. A decompression
	 * has no deferred completion and no drain callback, so the count is
	 * the only thing that keeps it out of eh_suspend()'s clock gate.
	 */
	atomic_t nr_inflight;
	wait_queue_head_t idle_wq;

	/*
	 * Called by eh_suspend() to flush requests the upper layer is still
	 * holding. Required because cookies batched on a block plug are
	 * released only when the owning task unplugs, and a task the freezer
	 * has already stopped will never unplug.
	 */
	eh_drain_fn drain_cb;
	eh_flush_done_fn flush_done_cb;
	void *drain_priv;

	/* keep pending request */
	struct eh_sw_fifo sw_fifo;
#ifdef CONFIG_SOC_ZUMA
	int ip_index;
#endif
#ifdef CONFIG_GOOGLE_EH_PERF_STAT
	unsigned long hwid;
	unsigned long hwfeatures2;
	struct eh_perf_stat __percpu *perf;
#endif

	struct pm_qos_request pm_qos_req;
};

#ifdef CONFIG_GOOGLE_EH_PERF_STAT
static inline void eh_perf_hist_record(struct eh_lat_hist *hist, u64 ns)
{
	unsigned int bucket = 0;
	u64 shifted = ns >> 8;

	if (shifted) {
		bucket = fls64(shifted);
		if (bucket >= EH_PERF_HIST_BUCKETS)
			bucket = EH_PERF_HIST_BUCKETS - 1;
	}

	hist->count++;
	hist->total_ns += ns;
	if (ns > hist->max_ns)
		hist->max_ns = ns;
	hist->buckets[bucket]++;
}

static inline void eh_perf_inc(struct eh_device *eh_dev,
			       enum eh_perf_counter c)
{
	this_cpu_inc(eh_dev->perf->cnt[c]);
}

static inline void eh_perf_add(struct eh_device *eh_dev,
			       enum eh_perf_counter c, u64 val)
{
	this_cpu_add(eh_dev->perf->cnt[c], val);
}
#else
static inline void eh_perf_inc(struct eh_device *eh_dev,
			       enum eh_perf_counter c)
{
}

static inline void eh_perf_add(struct eh_device *eh_dev,
			       enum eh_perf_counter c, u64 val)
{
}
#endif
#endif
