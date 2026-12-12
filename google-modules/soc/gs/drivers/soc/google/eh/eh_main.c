// SPDX-License-Identifier: GPL-2.0 only
/*
 *  Emerald Hill compression engine driver
 *
 *  Copyright (C) 2020 Google LLC
 *  Author: Petri Gynther <pgynther@google.com>
 *
 *  Derived from:
 *  Hardware Compressed RAM offload driver
 *  Copyright (C) 2015 The Chromium OS Authors
 *  Sonny Rao <sonnyrao@chromium.org>
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program; if not, write to the Free Software
 *  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#ifdef CONFIG_GOOGLE_EH_DEBUG
#define DEBUG
#endif

#include "eh_internal.h"
#include "zcomp.h"
#include "zcomp_eh.h"
#include <asm/atomic.h>
#include <asm/cacheflush.h>
#include <asm/irqflags.h>
#include <asm/page.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/highmem.h>
#include <linux/idr.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/kmsan-checks.h>
#include <linux/llist.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sched.h>
#include <linux/kthread.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include <linux/timer.h>
#include <linux/wait.h>
#include <linux/freezer.h>
#include <linux/of_platform.h>
#include <uapi/linux/sched/types.h>
#ifdef CONFIG_SOC_ZUMA
#include <soc/google/exynos-cpupm.h>
#endif
#include <soc/google/pkvm-s2mpu.h>

/* These are the possible values for the status field from the specification */
enum eh_cdesc_status {
	/* descriptor not in use */
	EH_CDESC_IDLE = 0x0,

	/* descriptor completed with compressed bytes written to target */
	EH_CDESC_COMPRESSED = 0x1,

	/*
	 * descriptor completed, incompressible page, uncompressed bytes written
	 * to target
	 */
	EH_CDESC_COPIED = 0x2,

	/* descriptor completed, incompressible page, nothing written to target
	 */
	EH_CDESC_ABORT = 0x3,

	/* descriptor completed, page was all zero, nothing written to target */
	EH_CDESC_ZERO = 0x4,

	/*
	 * descriptor count not be completed dut to an error.
	 * queue operation continued to next descriptor
	 */
	EH_CDESC_ERROR_CONTINUE = 0x5,

	/*
	 * descriptor count not be completed dut to an error.
	 * queue operation halted
	 */
	EH_CDESC_ERROR_HALTED = 0x6,

	/* descriptor in queue or being processed by hardware */
	EH_CDESC_PENDING = 0x7,
};


#define EH_ERR_IRQ	"eh_error"
#define EH_COMP_IRQ	"eh_comp"

/* wait up to a millisecond for reset */
#define EH_RESET_DELAY_US	10
#define EH_RESET_MAX_TRIAL	100

/*
 * Drain and hardware stall thresholds:
 * - EH_HW_TIMEOUT_MS bounds how long eh_comp_thread sleeps waiting for a
 *   single descriptor to complete before resetting a wedged ring.
 * - eh_wait_for_drain() checks forward progress of nr_inflight every
 *   EH_DRAIN_SLICE_MS, allowing arbitrarily deep sw_fifo queues to finish
 *   at teardown while bounding system suspend well below DPM_WATCHDOG (8s).
 */
#define EH_HW_TIMEOUT_MS		2000
#define EH_DRAIN_SLICE_MS		100
#define EH_SUSPEND_STALL_MS		1000
#define EH_SUSPEND_MAX_DRAIN_MS		4000
#define EH_TEARDOWN_STALL_MS		3000

static inline bool eh_admission_closed(const struct eh_device *eh_dev)
{
	return READ_ONCE(eh_dev->suspended) ||
	       READ_ONCE(eh_dev->destroying) ||
	       READ_ONCE(eh_dev->removed);
}

/* list of all unclaimed EH devices */
static LIST_HEAD(eh_dev_list);
static DEFINE_SPINLOCK(eh_dev_list_lock);

static unsigned int eh_default_fifo_size = 4096;

/* Maximum completed descriptors reaped before batch-refilling the HW ring */
#define EH_REAP_BATCH		64U

static inline bool eh_sw_fifo_empty(const struct eh_device *eh_dev)
{
	const struct eh_sw_fifo *fifo = &eh_dev->sw_fifo;

	return !READ_ONCE(fifo->head) &&
	       !READ_ONCE(fifo->draining) &&
	       llist_empty(&fifo->submit_list);
}

/*
 * Release one request's slot in the in-flight count.
 *
 * Called only after the completion callback -- or the abort standing in for
 * it -- has released the BIO. nr_inflight deliberately spans the callback
 * window, because the upper layer's handler allocates and ends a BIO; letting
 * the count reach zero before it returns would let suspend gate the clock
 * with a request still in use.
 */
void eh_request_done(struct eh_device *eh_dev)
{
	if (atomic_dec_and_test(&eh_dev->nr_inflight))
		wake_up(&eh_dev->idle_wq);
}
EXPORT_SYMBOL(eh_request_done);

void eh_request_done_batch(struct eh_device *eh_dev, int count)
{
	if (atomic_sub_and_test(count, &eh_dev->nr_inflight))
		wake_up(&eh_dev->idle_wq);
}
EXPORT_SYMBOL(eh_request_done_batch);

/*
 * - Primitive functions for Emerald Hill HW
 */
static inline void eh_write_register(struct eh_device *eh_dev,
				     unsigned int offset, unsigned long val)
{
	writeq(val, eh_dev->regs + offset);
}

static inline unsigned long eh_read_register(struct eh_device *eh_dev,
					     unsigned int offset)
{
	return readq(eh_dev->regs + offset);
}

static void eh_dump_regs(struct eh_device *eh_dev)
{
	unsigned int i, offset = 0;

	pr_err("dump_regs: global\n");
	for (offset = EH_REG_HWID; offset <= EH_REG_ERR_MSK; offset += 8)
		pr_err("0x%03X: 0x%016lX\n", offset,
			eh_read_register(eh_dev, offset));

	pr_err("dump_regs: compression\n");
	for (offset = EH_REG_CDESC_LOC; offset <= EH_REG_CINTERP_CTRL;
	     offset += 8)
		pr_err("0x%03X: 0x%016lX\n", offset,
			eh_read_register(eh_dev, offset));

	for (i = 0; i < eh_dev->decompr_cmd_count; i++) {
		pr_err("dump_regs: decompression %u\n", i);
		for (offset = EH_REG_DCMD_CSIZE(i);
		     offset <= EH_REG_DCMD_BUF3(i); offset += 8)
			pr_err("0x%03X: 0x%016lX\n", offset,
				eh_read_register(eh_dev, offset));
	}

	pr_err("dump_regs: vendor\n");
	for (offset = EH_REG_BUSCFG; offset <= 0x118; offset += 8)
		pr_err("0x%03X: 0x%016lX\n", offset,
			eh_read_register(eh_dev, offset));

	pr_err("driver\n");
	pr_err("write_index %u complete_index %u\n",
	       eh_dev->write_index, eh_dev->complete_index);
	pr_err("pending_compression %d\n", atomic_read(&eh_dev->nr_request));
}

static inline unsigned int fifo_write_index(struct eh_device *eh_dev)
{
	return eh_dev->write_index & eh_dev->fifo_index_mask;
}

static inline void update_fifo_write_index(struct eh_device *eh_dev)
{
	unsigned int next_write_idx = (eh_dev->write_index + 1) &
				       eh_dev->fifo_color_mask;

	eh_dev->write_index = next_write_idx;
	eh_write_register(eh_dev, EH_REG_CDESC_WRIDX, next_write_idx);
	eh_perf_inc(eh_dev, EH_PERF_COMP_DOORBELLS);
}

static inline void update_fifo_complete_index(struct eh_device *eh_dev)
{
	eh_dev->complete_index = (eh_dev->complete_index + 1) &
				  eh_dev->fifo_color_mask;
}

static bool fifo_full(struct eh_device *eh_dev)
{
	return atomic_read(&eh_dev->nr_request) == eh_dev->fifo_size;
}

/* index of the next descriptor to be completed by hardware */
static unsigned int fifo_next_complete_index(struct eh_device *eh_dev)
{
	return eh_read_register(eh_dev, EH_REG_CDESC_CTRL) &
				EH_CDESC_CTRL_COMPLETE_IDX_MASK;
}

static struct eh_compress_desc *eh_descriptor(struct eh_device *eh_dev,
						   unsigned int index)
{
	return eh_dev->fifo + index * EH_COMPRESS_DESC_SIZE;
}

static inline unsigned long eh_read_dcmd_status(struct eh_device *eh_dev,
						int index)
{
	unsigned long status;

	if (likely(eh_dev->dcmd_status_in_mem)) {
		size_t slot_sz = sizeof(eh_dev->decompr_status[0]);

		if (unlikely(!(eh_dev->coh_dma_attrs & DMA_ATTR_SKIP_CPU_SYNC)))
			dma_sync_single_range_for_cpu(eh_dev->dev,
						      eh_dev->decompr_status_dma,
						      index * slot_sz, slot_sz,
						      DMA_BIDIRECTIONAL);
		kmsan_unpoison_memory(&eh_dev->decompr_status[index].status,
				      sizeof(eh_dev->decompr_status[index].status));
		/* Order destination buffer reads after hardware status write */
		status = smp_load_acquire(&eh_dev->decompr_status[index].status);
	} else {
		status = eh_read_register(eh_dev, EH_REG_DCMD_DEST(index));
	}
	return EH_DCMD_DEST_STATUS(status);
}

static int eh_reset(struct eh_device *eh_dev)
{
	int trial;

	if (eh_dev->quirks & EH_QUIRK_IGNORE_GCTRL_RESET)
		return 0;

	eh_write_register(eh_dev, EH_REG_GCTRL, -1);
	for (trial = 0; trial < EH_RESET_MAX_TRIAL; trial++) {
		if (!eh_read_register(eh_dev, EH_REG_GCTRL))
			return 0;
		udelay(EH_RESET_DELAY_US);
	}

	return 1;
}

static void eh_setup_src_addr(struct eh_compress_desc *desc, dma_addr_t src_dma)
{
	/* Update the source address field in the descriptor */
	desc->src_addr &= ~EH_COMP_SRC_ADDR_MASK;
	desc->src_addr |= ((unsigned long)src_dma & EH_COMP_SRC_ADDR_MASK);
}

static void eh_setup_descriptor(struct eh_device *eh_dev, dma_addr_t src_dma,
				unsigned int index)
{
	struct eh_compress_desc *desc = eh_descriptor(eh_dev, index);

	eh_setup_src_addr(desc, src_dma);
	/* mark it as pend for hardware */
	desc->status = EH_CDESC_PENDING;
	/* Generate an interrupt upon completing a compression */
	desc->intr_request = 1;

	if (unlikely(!(eh_dev->coh_dma_attrs & DMA_ATTR_SKIP_CPU_SYNC)))
		dma_sync_single_range_for_device(eh_dev->dev, eh_dev->fifo_dma,
						 (unsigned long)index *
						 EH_COMPRESS_DESC_SIZE,
						 EH_COMPRESS_DESC_SIZE,
						 DMA_BIDIRECTIONAL);
}

static void eh_clear_cintr_status(struct eh_device *eh_dev)
{
	/*
	 * Loop until the interrupt status is fully cleared in hardware. The
	 * writeq() can be relaxed since there is a control dependency on the
	 * same address, plus readq() still executes a read barrier afterwards
	 * which prevents any later loads from being hoisted before the readq().
	 */
	do {
		writeq_relaxed(1, eh_dev->regs + EH_REG_INTRP_STS_CMP);
	} while (readq(eh_dev->regs + EH_REG_INTRP_STS_CMP));
}

static void eh_compr_fifo_init(struct eh_device *eh_dev)
{
	unsigned long data;

	/* FIFO reset: reset hardware write/read/complete index registers */
	data = 1UL << EH_CDESC_CTRL_FIFO_RESET;
	eh_write_register(eh_dev, EH_REG_CDESC_CTRL, data);
	do {
		udelay(1);
		data = eh_read_register(eh_dev, EH_REG_CDESC_CTRL);
	} while (data & (1UL << EH_CDESC_CTRL_FIFO_RESET));

	/* reset software copies of index registers */
	eh_dev->write_index = 0;
	eh_dev->complete_index = 0;
	eh_dev->sync_comp_irq = false;

	/* Keep completion and decompression IRQs masked until explicitly waited on */
	eh_write_register(eh_dev, EH_REG_INTRP_MASK_CMP, ~0UL);
	eh_write_register(eh_dev, EH_REG_INTRP_MASK_DCMP, ~0UL);
	eh_clear_cintr_status(eh_dev);

	/* program FIFO memory location and size */
	data = (unsigned long)eh_dev->fifo_dma | __ffs(eh_dev->fifo_size);
	eh_write_register(eh_dev, EH_REG_CDESC_LOC, data);

	data = 0;

	/* Program max incompressible size limt to 3K */
	data |= (0x30 << EH_CDESC_CTRL_COMPRESS_SIZE_LIMIT);

	/* enable compression */
	data |= 1UL << EH_CDESC_CTRL_COMPRESS_ENABLE_SHIFT;
	eh_write_register(eh_dev, EH_REG_CDESC_CTRL, data);
}

/* Set up constant parts of descriptors */
static void init_compression_descriptor(struct eh_device *eh_dev)
{
	u32 i;
	struct eh_compress_desc *desc;

	for (i = 0; i < eh_dev->fifo_size; i++) {
		dma_addr_t dst_dma = eh_dev->compr_dma[i];
		int j;

		desc = eh_descriptor(eh_dev, i);
		desc->intr_request = 1;
#ifdef CONFIG_GOOGLE_EH_CFIFO_DST_BUFFER_3KB
		desc->max_buf = 2;
		/* buffer 1: top 2KB of compression buffer (page) */
		desc->dst_addr[0] = EH_PHYS_ADDR_TO_ENCODED(dst_dma, PAGE_SIZE / 2);

		/* buffer 2: next 1KB right after buffer 1 */
		desc->dst_addr[1] = EH_PHYS_ADDR_TO_ENCODED(dst_dma + PAGE_SIZE / 2,
				PAGE_SIZE / 4);
#else
		desc->max_buf = 1;
		desc->dst_addr[0] = EH_PHYS_ADDR_TO_ENCODED(dst_dma, PAGE_SIZE);
		desc->dst_addr[1] = 0;
#endif
		for (j = 2; j < EH_NUM_OF_FREE_BLOCKS; j++)
			desc->dst_addr[j] = 0;
	}
}

/*
 * - Primitive functions for Emerald Hill SW
 */
static void request_to_sw_fifo(struct eh_device *eh_dev,
			       struct zcomp_cookie *cookie)
{
	struct eh_sw_fifo *fifo = &eh_dev->sw_fifo;

	eh_perf_inc(eh_dev, EH_PERF_COMP_SW_FIFO_FALLBACKS);

	/*
	 * llist_add() executes try_cmpxchg() (full smp_mb()) and returns true
	 * only on the empty -> non-empty transition, eliding redundant wakeups
	 * across back-to-back async zRAM submissions.
	 */
	if (llist_add(&cookie->eh_node, &fifo->submit_list) &&
	    waitqueue_active(&eh_dev->comp_wq))
		wake_up(&eh_dev->comp_wq);
}

static int try_request_to_hw_fifo(struct eh_device *eh_dev,
				  struct zcomp_cookie *cookie)
{
	unsigned int write_idx;
	struct eh_completion *compl;
	dma_addr_t src_dma;

	/* Elide lock when sw_fifo is active or the HW ring is full */
	if (!eh_sw_fifo_empty(eh_dev) || fifo_full(eh_dev))
		return -EBUSY;

	/*
	 * Never spin on fifo_prod_lock from producer CPUs: under multi-CPU
	 * async zRAM bursts or while eh_comp_thread is batch-refilling,
	 * fall straight into the lockless MPSC sw_fifo instead of serializing
	 * CPUs on spinlocks and uncached MMIO doorbell writes.
	 */
	if (!spin_trylock(&eh_dev->fifo_prod_lock))
		return -EBUSY;

	if (!eh_sw_fifo_empty(eh_dev) || fifo_full(eh_dev)) {
		spin_unlock(&eh_dev->fifo_prod_lock);
		return -EBUSY;
	}

	/*
	 * dma_map_page_attrs() invokes kmsan_handle_dma(..., DMA_TO_DEVICE)
	 * internally, checking that the entire source page is initialized.
	 */
	src_dma = dma_map_page_attrs(eh_dev->dev, cookie->page, 0, PAGE_SIZE,
				     DMA_TO_DEVICE, eh_dev->rd_dma_attrs);
	if (unlikely(dma_mapping_error(eh_dev->dev, src_dma))) {
		bool deferred;

		spin_unlock(&eh_dev->fifo_prod_lock);
		deferred = (*eh_dev->comp_callback)(1, NULL, 0, cookie);
		if (!deferred)
			eh_request_done(eh_dev);
		return 0;
	}

#ifdef CONFIG_SOC_ZUMA
	exynos_update_ip_idle_status(eh_dev->ip_index, 0);
#endif
	write_idx = fifo_write_index(eh_dev);

	eh_setup_descriptor(eh_dev, src_dma, write_idx);

	compl = &eh_dev->completions[write_idx];
	compl->priv = cookie;
	compl->src_dma = src_dma;

	/*
	 * Ensure nr_request is incremented before kicking off compression, so
	 * that the correct order is observed by the compression thread.
	 */
	atomic_inc(&eh_dev->nr_request);
	smp_mb__after_atomic();

	update_fifo_write_index(eh_dev);
	eh_perf_inc(eh_dev, EH_PERF_COMP_PAGES_SUBMITTED);
	eh_perf_inc(eh_dev, EH_PERF_COMP_DIRECT_SUBMITS);
	spin_unlock(&eh_dev->fifo_prod_lock);

	/* spin_unlock() provides a barrier before waitqueue_active() */
	if (waitqueue_active(&eh_dev->comp_wq))
		wake_up(&eh_dev->comp_wq);

	return 0;
}

static void eh_sw_fifo_pull(struct eh_sw_fifo *fifo)
{
	struct llist_node *raw, *first = NULL, *last = NULL;

	if (llist_empty(&fifo->submit_list))
		return;

	/*
	 * Keep eh_sw_fifo_empty() false across the detach-and-reverse window
	 * when fifo->head is currently NULL.
	 */
	WRITE_ONCE(fifo->draining, true);
	smp_wmb();

	raw = llist_del_all(&fifo->submit_list);
	if (!raw) {
		WRITE_ONCE(fifo->draining, false);
		return;
	}

	/* Reverse newest-first llist into oldest-first [first .. last] */
	last = raw;
	while (raw) {
		struct llist_node *next = raw->next;

		raw->next = first;
		first = raw;
		raw = next;
	}

	if (fifo->head) {
		fifo->tail->next = first;
		fifo->tail = last;
	} else {
		fifo->tail = last;
		WRITE_ONCE(fifo->head, first);
	}
	smp_wmb();
	WRITE_ONCE(fifo->draining, false);
}

static void refill_hw_fifo(struct eh_device *eh_dev)
{
	struct eh_sw_fifo *fifo = &eh_dev->sw_fifo;
	struct llist_node *failed = NULL;
	u32 submitted = 0;

	if (fifo_full(eh_dev))
		return;

	if (!fifo->head ||
	    (!llist_empty(&fifo->submit_list) && !fifo->head->next))
		eh_sw_fifo_pull(fifo);

	if (!fifo->head)
		return;

	spin_lock(&eh_dev->fifo_prod_lock);
	while (fifo->head &&
	       atomic_read(&eh_dev->nr_request) + submitted < eh_dev->fifo_size) {
		struct llist_node *node = fifo->head;
		struct zcomp_cookie *c = llist_entry(node, struct zcomp_cookie,
						     eh_node);
		unsigned int write_idx;
		struct eh_completion *compl;
		dma_addr_t src_dma;

		WRITE_ONCE(fifo->head, node->next);
		if (!fifo->head) {
			fifo->tail = NULL;
			eh_sw_fifo_pull(fifo);
		}

		src_dma = dma_map_page_attrs(eh_dev->dev, c->page, 0, PAGE_SIZE,
					     DMA_TO_DEVICE, eh_dev->rd_dma_attrs);
		if (unlikely(dma_mapping_error(eh_dev->dev, src_dma))) {
			node->next = failed;
			failed = node;
			continue;
		}

		write_idx = fifo_write_index(eh_dev);
		eh_setup_descriptor(eh_dev, src_dma, write_idx);

		compl = &eh_dev->completions[write_idx];
		compl->priv = c;
		compl->src_dma = src_dma;

		eh_dev->write_index = (eh_dev->write_index + 1) &
				      eh_dev->fifo_color_mask;
		submitted++;
	}

	if (likely(submitted)) {
#ifdef CONFIG_SOC_ZUMA
		exynos_update_ip_idle_status(eh_dev->ip_index, 0);
#endif
		atomic_add(submitted, &eh_dev->nr_request);
		/* writeq() supplies __iowmb() before ringing WRIDX once */
		eh_write_register(eh_dev, EH_REG_CDESC_WRIDX,
				  eh_dev->write_index);
		eh_perf_add(eh_dev, EH_PERF_COMP_PAGES_SUBMITTED, submitted);
		eh_perf_inc(eh_dev, EH_PERF_COMP_DOORBELLS);
		eh_perf_inc(eh_dev, EH_PERF_COMP_REFILL_BATCHES);
	}
	spin_unlock(&eh_dev->fifo_prod_lock);

	while (failed) {
		struct llist_node *next = failed->next;
		struct zcomp_cookie *c = llist_entry(failed,
						     struct zcomp_cookie,
						     eh_node);
		bool deferred = (*eh_dev->comp_callback)(1, NULL, 0, c);

		if (!deferred)
			eh_request_done(eh_dev);
		failed = next;
	}
}

static irqreturn_t eh_error_irq(int irq, void *data)
{
	struct eh_device *eh_dev = data;
	unsigned long compr, decompr, error;

	compr = eh_read_register(eh_dev, EH_REG_INTRP_STS_CMP);
	decompr = eh_read_register(eh_dev, EH_REG_INTRP_STS_DCMP);
	error = eh_read_register(eh_dev, EH_REG_INTRP_STS_ERROR);

	pr_err("irq %d error 0x%lx compr 0x%lx decompr 0x%lx\n",
	       irq, error, compr, decompr);

	if (error) {
		pr_err("error interrupt was active\n");
		eh_dump_regs(eh_dev);
		eh_write_register(eh_dev, EH_REG_INTRP_STS_ERROR, error);
	}

	return IRQ_HANDLED;
}

static irqreturn_t eh_compress_irq(int irq, void *data)
{
	struct eh_device *eh_dev = data;

	eh_perf_inc(eh_dev, EH_PERF_COMP_IRQS);

	/*
	 * Mask unconditionally before clearing status so an unexpected
	 * unmasked register state can fire at most once instead of storming.
	 */
	writeq_relaxed(~0UL, eh_dev->regs + EH_REG_INTRP_MASK_CMP);
	eh_clear_cintr_status(eh_dev);

	if (swait_active(&eh_dev->cirq_wq))
		swake_up_one(&eh_dev->cirq_wq);
	return IRQ_HANDLED;
}

/*
 * Non-zero return vaulue means HW is broken so it couldn't operate any
 * longer.
 */
static int eh_process_completed_descriptor(struct eh_device *eh_dev,
					   u32 fifo_index, u32 *reaped)
{
	struct eh_compress_desc *desc;
	unsigned int compr_status;
	unsigned int compr_size;
	unsigned int compr_bufsel;
	unsigned int offset;
	void *compr_data = NULL;
	int ret = 0;
	int compr_result = 0;
	bool real_completion = false;
	bool deferred = false;
	struct eh_completion *compl = &eh_dev->completions[fifo_index];

	desc = eh_descriptor(eh_dev, fifo_index);
	if (unlikely(!(eh_dev->coh_dma_attrs & DMA_ATTR_SKIP_CPU_SYNC)))
		dma_sync_single_range_for_cpu(eh_dev->dev, eh_dev->fifo_dma,
					      (unsigned long)fifo_index *
					      EH_COMPRESS_DESC_SIZE,
					      EH_COMPRESS_DESC_SIZE,
					      DMA_BIDIRECTIONAL);
	kmsan_unpoison_memory(desc, sizeof(*desc));

	if (likely(compl->priv)) {
		dma_unmap_page_attrs(eh_dev->dev, compl->src_dma, PAGE_SIZE,
				     DMA_TO_DEVICE, eh_dev->rd_dma_attrs);
		compl->src_dma = 0;
	}

	compr_status = desc->status;
	compr_size = desc->compr_len;
	compr_bufsel = desc->buf_sel;
	offset = (compr_bufsel == 2) ? PAGE_SIZE / 2 : 0;

	switch (compr_status) {
	/* normal case, page copied */
	case EH_CDESC_COPIED:
		eh_perf_inc(eh_dev, EH_PERF_CDESC_COPIED);
		compr_size = PAGE_SIZE;
		if (unlikely(offset + compr_size > PAGE_SIZE)) {
			pr_err_ratelimited("descriptor 0x%x invalid copied offset %u\n",
					   fifo_index, offset);
			compr_result = 1;
			break;
		}
		if (unlikely(!(eh_dev->wr_dma_attrs & DMA_ATTR_SKIP_CPU_SYNC)))
			dma_sync_single_range_for_cpu(eh_dev->dev,
						      eh_dev->compr_dma[fifo_index],
						      offset, compr_size,
						      DMA_FROM_DEVICE);
		compr_data = page_address(eh_dev->compr_pages[fifo_index]) + offset;
		kmsan_unpoison_memory(compr_data, compr_size);
		break;

	/* normal case, compression completed successfully */
	case EH_CDESC_COMPRESSED:
		eh_perf_inc(eh_dev, EH_PERF_CDESC_COMPRESSED);
		if (unlikely(!compr_size || offset + compr_size > PAGE_SIZE)) {
			pr_err_ratelimited("descriptor 0x%x invalid compr_len %u (offset %u)\n",
					   fifo_index, compr_size, offset);
			compr_result = 1;
			break;
		}
		if (unlikely(!(eh_dev->wr_dma_attrs & DMA_ATTR_SKIP_CPU_SYNC)))
			dma_sync_single_range_for_cpu(eh_dev->dev,
						      eh_dev->compr_dma[fifo_index],
						      offset, compr_size,
						      DMA_FROM_DEVICE);
		compr_data = page_address(eh_dev->compr_pages[fifo_index]) + offset;
		kmsan_unpoison_memory(compr_data, compr_size);
		break;

	/* normal case, hardware detected page of all zeros */
	case EH_CDESC_ZERO:
		eh_perf_inc(eh_dev, EH_PERF_CDESC_ZERO);
		break;

	/* normal case, incompressible page, did not fit into 3K buffer */
	case EH_CDESC_ABORT:
		eh_perf_inc(eh_dev, EH_PERF_CDESC_ABORT);
		compr_size = PAGE_SIZE;
		break;

	/* an error occurred, but hardware is still progressing */
	case EH_CDESC_ERROR_CONTINUE:
		eh_perf_inc(eh_dev, EH_PERF_CDESC_ERR);
		pr_err("got error on descriptor 0x%x\n", fifo_index);
		compr_result = 1;
		break;

	/* a fairly bad error occurred, need to reset the fifo */
	case EH_CDESC_ERROR_HALTED:
		eh_perf_inc(eh_dev, EH_PERF_CDESC_ERR);
		pr_err("got fifo error on descriptor 0x%x\n", fifo_index);
		ret = -EINVAL;
		compr_result = 1;
		break;

	/*
	 * this shouldn't normally happen -- hardware indicated completed but
	 * descriptor is still in PEND or IDLE.
	 */
	case EH_CDESC_IDLE:
	case EH_CDESC_PENDING:
		eh_perf_inc(eh_dev, EH_PERF_CDESC_ERR);
		eh_dump_regs(eh_dev);
		pr_err("descriptor 0x%x pend or idle 0x%x: ",
		       fifo_index, compr_status);
		{
			int i;
			unsigned int *p = (unsigned int *)(eh_dev->fifo +
							   (fifo_index *
							    EH_COMPRESS_DESC_SIZE));
			for (i = 0;
			     i < (EH_COMPRESS_DESC_SIZE / sizeof(unsigned int));
			     i++) {
				pr_cont("%08X ", p[i]);
			}
			pr_cont("\n");
		}
		WARN_ON(1);
		compr_result = 1;
		break;
	};

	/*
	 * Guard against use-after-free on spurious FIFO re-visits.
	 *
	 * On a FIFO index wrap-around the driver may arrive at a slot whose
	 * hardware status is still IDLE or PENDING from the previous ring
	 * generation.  compl->priv then holds a pointer that was already freed
	 * by the legitimate first-pass callback, and calling comp_callback with
	 * it causes a kernel panic (use-after-free in bio_endio).
	 *
	 * We prevent this by zeroing compl->priv immediately after every
	 * callback (so a future spurious re-visit sees NULL) and by skipping
	 * the callback entirely when priv is NULL (emitting a rate-limited
	 * error instead).
	 *
	 * If priv is non-NULL we are on either a normal completion or a
	 * genuine (first-time) IDLE/PENDING hardware error; in both cases
	 * invoke the callback so the upper layer can release its resources.
	 */
	if (likely(compl->priv)) {
		deferred = (*eh_dev->comp_callback)(compr_result, compr_data,
						    compr_size, compl->priv);
		compl->priv = NULL;
		real_completion = true;
	} else {
		pr_err_ratelimited("descriptor 0x%x: priv already NULL, "
				   "skipping callback (spurious re-visit)\n",
				   fifo_index);
	}

	if (compr_data && unlikely(!(eh_dev->wr_dma_attrs & DMA_ATTR_SKIP_CPU_SYNC)))
		dma_sync_single_range_for_device(eh_dev->dev,
						 eh_dev->compr_dma[fifo_index],
						 offset, compr_size,
						 DMA_FROM_DEVICE);

	/* set the descriptor back to IDLE */
	desc->status = EH_CDESC_IDLE;

	/*
	 * Account only for completions that actually released a request. A
	 * spurious re-visit was already accounted by the legitimate first
	 * pass; decrementing again drives nr_request negative, which
	 * permanently breaks fifo_full() and lets live descriptors be
	 * overwritten.
	 */
	if (likely(real_completion)) {
		(*reaped)++;

		/*
		 * Released last, after the callback has returned and the BIO
		 * is gone. Reaching zero here is what tells eh_suspend() the
		 * pipeline is genuinely empty -- not merely that the ring
		 * happens to be drained.
		 *
		 * Skipped when the callback took the request over, in which
		 * case it calls this once the deferred work has completed the
		 * BIO. The descriptor slot accounting above is unaffected:
		 * the slot is free either way, since the payload has already
		 * been consumed by then.
		 */
		if (!deferred)
			eh_request_done(eh_dev);
	}

	update_fifo_complete_index(eh_dev);
	return ret;
}

static unsigned int eh_wait_next_index(struct eh_device *eh_dev,
				       unsigned int i, bool *timed_out)
{
	unsigned long deadline;
	unsigned int end;

	*timed_out = false;

	/* Check if there are compressions finished before attempting to wait */
	end = fifo_next_complete_index(eh_dev);
	if (end != i)
		return end;

	/*
	 * Flush any partial completion batch held by the upper layer before
	 * arming the completion IRQ and sleeping; re-check the ring afterward
	 * in case hardware finished while flushing.
	 */
	if (eh_dev->flush_done_cb) {
		eh_dev->flush_done_cb(eh_dev->drain_priv, true);
		end = fifo_next_complete_index(eh_dev);
		if (end != i)
			return end;
	}

	/*
	 * Ensure no previous IRQ handler is still running before unmasking
	 * EH_REG_INTRP_MASK_CMP, preventing a late IRQ mask store from racing
	 * after our unmask below.
	 */
	if (eh_dev->sync_comp_irq) {
		eh_dev->sync_comp_irq = false;
		synchronize_irq(eh_dev->comp_irq);
	}

	deadline = jiffies + msecs_to_jiffies(EH_HW_TIMEOUT_MS);

	for (;;) {
		DECLARE_SWAITQUEUE(wait);
		long rem;

		prepare_to_swait_exclusive(&eh_dev->cirq_wq, &wait, TASK_IDLE);

		/* Clear the interrupt status and then unmask the interrupt */
		eh_clear_cintr_status(eh_dev);
		writeq(0, eh_dev->regs + EH_REG_INTRP_MASK_CMP);
		__iomb();

		end = fifo_next_complete_index(eh_dev);
		if (end != i || kthread_should_stop()) {
			writeq_relaxed(~0UL,
				       eh_dev->regs + EH_REG_INTRP_MASK_CMP);
			eh_dev->sync_comp_irq = true;
			finish_swait(&eh_dev->cirq_wq, &wait);
			return end;
		}

		rem = deadline - jiffies;
		if (rem <= 0) {
			writeq_relaxed(~0UL,
				       eh_dev->regs + EH_REG_INTRP_MASK_CMP);
			eh_dev->sync_comp_irq = true;
			finish_swait(&eh_dev->cirq_wq, &wait);
			end = fifo_next_complete_index(eh_dev);
			if (end == i)
				*timed_out = true;
			return end;
		}

		eh_perf_inc(eh_dev, EH_PERF_COMP_IRQ_WAITS);
		rem = schedule_timeout(rem);
		writeq_relaxed(~0UL, eh_dev->regs + EH_REG_INTRP_MASK_CMP);
		eh_dev->sync_comp_irq = true;
		finish_swait(&eh_dev->cirq_wq, &wait);

		end = fifo_next_complete_index(eh_dev);
		if (end != i || kthread_should_stop())
			return end;

		if (rem == 0 || time_after_eq(jiffies, deadline)) {
			*timed_out = true;
			return end;
		}

		eh_dev->sync_comp_irq = false;
		synchronize_irq(eh_dev->comp_irq);
	}
}

static int eh_process_compress(struct eh_device *eh_dev)
{
	unsigned int i = eh_dev->complete_index, end;
	int ret;

	while (atomic_read(&eh_dev->nr_request) || !eh_sw_fifo_empty(eh_dev)) {
		bool timed_out = false;

		if (!eh_sw_fifo_empty(eh_dev) && !fifo_full(eh_dev))
			refill_hw_fifo(eh_dev);

		if (!atomic_read(&eh_dev->nr_request))
			break;

		/* Wait for the next completed index */
		end = eh_wait_next_index(eh_dev, i, &timed_out);
		if (unlikely(end == i))
			return timed_out ? -ETIMEDOUT : 0;

		/* Reap completed descriptors in batches, then batch-refill */
		while (i != end) {
			u32 batch = 0, reaped = 0;

			do {
				u32 index = i & eh_dev->fifo_index_mask;

				ret = eh_process_completed_descriptor(eh_dev,
								      index,
								      &reaped);
				i = (i + 1) & eh_dev->fifo_color_mask;
				if (unlikely(ret)) {
					if (reaped) {
						smp_mb__before_atomic();
						atomic_sub(reaped,
							   &eh_dev->nr_request);
					}
					if (eh_dev->flush_done_cb)
						eh_dev->flush_done_cb(eh_dev->drain_priv,
								      true);
					return ret;
				}
			} while (i != end && ++batch < EH_REAP_BATCH);

			if (likely(reaped)) {
				smp_mb__before_atomic();
				atomic_sub(reaped, &eh_dev->nr_request);
			}

			refill_hw_fifo(eh_dev);
			if (eh_dev->flush_done_cb) {
				bool idle = (i == end) &&
					    !atomic_read(&eh_dev->nr_request) &&
					    eh_sw_fifo_empty(eh_dev);

				eh_dev->flush_done_cb(eh_dev->drain_priv, idle);
			}
			cond_resched();
		}
	}

	return 0;
}

/*
 * Quiesce a halted or timed-out hardware compression ring, unmap and fail all
 * in-flight ring slots (plus any queued sw_fifo entries if tearing down), and
 * re-initialize the ring so normal operation can continue without BUG().
 */
static void eh_recover_fifo(struct eh_device *eh_dev)
{
	struct eh_sw_fifo *fifo = &eh_dev->sw_fifo;
	struct llist_node *aborted = NULL;
	unsigned long data, error;
	u32 slot;

	error = eh_read_register(eh_dev, EH_REG_ERR_COND);
	pr_err("recovering halted/stalled FIFO (err_cond=0x%lx, nr_req=%d)\n",
	       error, atomic_read(&eh_dev->nr_request));
	eh_dump_regs(eh_dev);

	spin_lock(&eh_dev->fifo_prod_lock);

	/* Stop the compression engine before unmapping live source pages */
	data = eh_read_register(eh_dev, EH_REG_CDESC_CTRL);
	data &= ~(1UL << EH_CDESC_CTRL_COMPRESS_ENABLE_SHIFT);
	eh_write_register(eh_dev, EH_REG_CDESC_CTRL, data);

	if (error) {
		eh_write_register(eh_dev, EH_REG_ERR_COND, error);
		eh_write_register(eh_dev, EH_REG_INTRP_STS_ERROR,
				  eh_read_register(eh_dev,
						   EH_REG_INTRP_STS_ERROR));
	}

	/*
	 * Walk all fifo_size slots rather than [complete_index .. write_index):
	 * when the ring is 100% full both masked indices are equal, which made
	 * the old range loop skip all 4096 active slots.
	 */
	for (slot = 0; slot < eh_dev->fifo_size; slot++) {
		struct eh_completion *compl = &eh_dev->completions[slot];
		struct eh_compress_desc *desc = eh_descriptor(eh_dev, slot);
		struct zcomp_cookie *c = compl->priv;

		desc->status = EH_CDESC_IDLE;
		if (!c)
			continue;

		dma_unmap_page_attrs(eh_dev->dev, compl->src_dma, PAGE_SIZE,
				     DMA_TO_DEVICE, eh_dev->rd_dma_attrs);
		compl->src_dma = 0;
		compl->priv = NULL;

		c->eh_node.next = aborted;
		aborted = &c->eh_node;
	}

	atomic_set(&eh_dev->nr_request, 0);

	/*
	 * If the device is being destroyed or removed, also drain and fail
	 * sw_fifo here rather than feeding a dead engine again.
	 */
	if (READ_ONCE(eh_dev->destroying) || READ_ONCE(eh_dev->removed)) {
		eh_sw_fifo_pull(fifo);
		while (fifo->head) {
			struct llist_node *node = fifo->head;

			WRITE_ONCE(fifo->head, node->next);
			node->next = aborted;
			aborted = node;
		}
		fifo->tail = NULL;
	}

	eh_reset(eh_dev);
	eh_compr_fifo_init(eh_dev);
	eh_write_register(eh_dev, EH_REG_INTRP_MASK_ERROR, 0);

	spin_unlock(&eh_dev->fifo_prod_lock);

	while (aborted) {
		struct llist_node *next = aborted->next;
		struct zcomp_cookie *c = llist_entry(aborted,
						     struct zcomp_cookie,
						     eh_node);
		bool deferred = false;

		if (eh_dev->comp_callback)
			deferred = (*eh_dev->comp_callback)(1, NULL, 0, c);
		if (!deferred)
			eh_request_done(eh_dev);
		aborted = next;
	}
}

static int eh_comp_thread(void *data)
{
	struct eh_device *eh_dev = data;

	/*
	 * Top SCHED_NORMAL weight (nice -20) under EEVDF gives immediate
	 * wakeup priority without hitting the 950ms/1000ms SCHED_FIFO RT
	 * throttler during multi-hundred-MB unbounded sw_fifo drains.
	 */
	set_user_nice(current, MIN_NICE);
	current->flags |= PF_MEMALLOC;
	/*
	 * This thread must stay runnable across suspend. Only it can retire
	 * requests sitting in the hardware ring and only it can drain the
	 * software FIFO into the ring, and the freezer runs before
	 * dpm_suspend -- so a freezable thread here would already be parked
	 * by the time eh_suspend() needs it, and the drain it waits on could
	 * never make progress.
	 *
	 * That is safe because eh_suspend() refuses to suspend rather than
	 * gate the clock on a drain that isn't finishing.
	 */
	current->flags |= PF_NOFREEZE;

	while (!kthread_should_stop()) {
		int ret;

#ifdef CONFIG_SOC_ZUMA
		exynos_update_ip_idle_status(eh_dev->ip_index, 1);
#endif
		cpu_latency_qos_update_request(&eh_dev->pm_qos_req,
					       PM_QOS_DEFAULT_VALUE);
		wait_event(eh_dev->comp_wq,
			   atomic_read(&eh_dev->nr_request) ||
			   !eh_sw_fifo_empty(eh_dev) ||
			   kthread_should_stop());
		if (kthread_should_stop())
			break;
		cpu_latency_qos_update_request(&eh_dev->pm_qos_req, 100);
#ifdef CONFIG_SOC_ZUMA
		exynos_update_ip_idle_status(eh_dev->ip_index, 0);
#endif
		ret = eh_process_compress(eh_dev);
		if (unlikely(ret < 0))
			eh_recover_fifo(eh_dev);
	}

#ifdef CONFIG_SOC_ZUMA
	exynos_update_ip_idle_status(eh_dev->ip_index, 1);
#endif
	return 0;
}

/* Initialize SW related stuff */
static int eh_sw_init(struct eh_device *eh_dev, int error_irq, int comp_irq)
{
	int ret;

	init_llist_head(&eh_dev->sw_fifo.submit_list);
	eh_dev->sw_fifo.head = NULL;
	eh_dev->sw_fifo.tail = NULL;
	eh_dev->sw_fifo.draining = false;
	init_swait_queue_head(&eh_dev->cirq_wq);

	/* Request the compression IRQ */
	ret = request_irq(comp_irq, eh_compress_irq, IRQF_NO_THREAD,
			  "eh_compress", eh_dev);
	if (ret) {
		pr_err("comp irq %u request failed, ret %d\n", comp_irq, ret);
		return ret;
	}
	eh_dev->comp_irq = comp_irq;

	/* the error interrupt */
	ret = request_threaded_irq(error_irq, NULL, eh_error_irq, IRQF_ONESHOT,
				   EH_ERR_IRQ, eh_dev);
	if (ret) {
		pr_err("unable to request irq %u ret %d\n", error_irq, ret);
		goto free_comp_irq;
	}
	eh_dev->error_irq = error_irq;

	atomic_set(&eh_dev->nr_request, 0);
	atomic_set(&eh_dev->nr_inflight, 0);
	init_waitqueue_head(&eh_dev->comp_wq);
	init_waitqueue_head(&eh_dev->idle_wq);

	cpu_latency_qos_add_request(&eh_dev->pm_qos_req, PM_QOS_DEFAULT_VALUE);

	eh_dev->comp_thread = kthread_run(eh_comp_thread, eh_dev, "eh_comp_thread");
	if (IS_ERR(eh_dev->comp_thread)) {
		ret = PTR_ERR(eh_dev->comp_thread);
		goto free_error_irq;
	}

	spin_lock(&eh_dev_list_lock);
	list_add(&eh_dev->eh_dev_list, &eh_dev_list);
	spin_unlock(&eh_dev_list_lock);

	return 0;

free_error_irq:
	cpu_latency_qos_remove_request(&eh_dev->pm_qos_req);
	free_irq(eh_dev->error_irq, eh_dev);
free_comp_irq:
	free_irq(eh_dev->comp_irq, eh_dev);
	return ret;
}

/* cleanup compression related stuff */
static void eh_deinit_compression(struct eh_device *eh_dev)
{
	size_t fifo_bytes = (size_t)eh_dev->fifo_size * EH_COMPRESS_DESC_SIZE;
	u32 i;

	if (eh_dev->compr_pages) {
		for (i = 0; i < eh_dev->fifo_size; i++) {
			if (eh_dev->compr_dma &&
			    !dma_mapping_error(eh_dev->dev,
					       eh_dev->compr_dma[i])) {
				dma_unmap_page_attrs(eh_dev->dev,
						     eh_dev->compr_dma[i],
						     PAGE_SIZE,
						     DMA_FROM_DEVICE,
						     eh_dev->wr_dma_attrs |
						     DMA_ATTR_SKIP_CPU_SYNC);
			}
			if (eh_dev->compr_pages[i]) {
				__free_page(eh_dev->compr_pages[i]);
				eh_dev->compr_pages[i] = NULL;
			}
		}
		kfree(eh_dev->compr_pages);
		eh_dev->compr_pages = NULL;
	}

	kfree(eh_dev->compr_dma);
	eh_dev->compr_dma = NULL;

	kfree(eh_dev->completions);
	eh_dev->completions = NULL;

	if (eh_dev->fifo_page) {
		if (!dma_mapping_error(eh_dev->dev, eh_dev->fifo_dma)) {
			dma_unmap_page_attrs(eh_dev->dev, eh_dev->fifo_dma,
					     fifo_bytes, DMA_BIDIRECTIONAL,
					     eh_dev->coh_dma_attrs);
			eh_dev->fifo_dma = DMA_MAPPING_ERROR;
		}
		__free_pages(eh_dev->fifo_page, eh_dev->fifo_order);
		eh_dev->fifo_page = NULL;
		eh_dev->fifo = NULL;
	}
}

/* initialize compression fifo and related stuff */
static int eh_init_compression(struct eh_device *eh_dev, u32 fifo_size)
{
	size_t fifo_bytes = (size_t)fifo_size * EH_COMPRESS_DESC_SIZE;
	u32 i;
	int ret = 0;

	spin_lock_init(&eh_dev->fifo_prod_lock);

	eh_dev->fifo_size = fifo_size;
	eh_dev->fifo_index_mask = fifo_size - 1;
	eh_dev->fifo_color_mask = (fifo_size << 1) - 1;
	eh_dev->write_index = 0;
	eh_dev->complete_index = 0;
	eh_dev->fifo_dma = DMA_MAPPING_ERROR;

	eh_dev->completions = kcalloc(fifo_size, sizeof(struct eh_completion),
				      GFP_KERNEL);
	if (!eh_dev->completions)
		return -ENOMEM;

	/*
	 * Allocate exact power-of-two pages for the 64B descriptor ring
	 * (page alignment >= 64B, saving 256 KB over the old order-7 slab
	 * allocation) while preserving normal cacheable WB attributes.
	 */
	eh_dev->fifo_order = get_order(fifo_bytes);
	eh_dev->fifo_page = alloc_pages(GFP_KERNEL | __GFP_ZERO,
					eh_dev->fifo_order);
	if (!eh_dev->fifo_page) {
		ret = -ENOMEM;
		goto out_cleanup;
	}

	eh_dev->fifo_dma = dma_map_page_attrs(eh_dev->dev, eh_dev->fifo_page,
					      0, fifo_bytes, DMA_BIDIRECTIONAL,
					      eh_dev->coh_dma_attrs);
	if (dma_mapping_error(eh_dev->dev, eh_dev->fifo_dma)) {
		ret = -EIO;
		goto out_cleanup;
	}
	eh_dev->fifo = page_address(eh_dev->fifo_page);

	eh_dev->compr_pages = kcalloc(fifo_size, sizeof(*eh_dev->compr_pages),
				      GFP_KERNEL);
	eh_dev->compr_dma = kcalloc(fifo_size, sizeof(*eh_dev->compr_dma),
				    GFP_KERNEL);
	if (!eh_dev->compr_pages || !eh_dev->compr_dma) {
		ret = -ENOMEM;
		goto out_cleanup;
	}

	for (i = 0; i < fifo_size; i++)
		eh_dev->compr_dma[i] = DMA_MAPPING_ERROR;

	for (i = 0; i < fifo_size; i++) {
		struct page *page = alloc_page(GFP_KERNEL);

		if (!page) {
			ret = -ENOMEM;
			goto out_cleanup;
		}
		eh_dev->compr_pages[i] = page;
		eh_dev->compr_dma[i] = dma_map_page_attrs(eh_dev->dev, page, 0,
							  PAGE_SIZE,
							  DMA_FROM_DEVICE,
							  eh_dev->wr_dma_attrs |
							  DMA_ATTR_SKIP_CPU_SYNC);
		if (dma_mapping_error(eh_dev->dev, eh_dev->compr_dma[i])) {
			ret = -EIO;
			goto out_cleanup;
		}
	}

	init_compression_descriptor(eh_dev);
	return 0;

out_cleanup:
	eh_deinit_compression(eh_dev);
	pr_err("failed to init fifo %d\n", ret);
	return ret;
}

static void eh_deinit_decompression(struct eh_device *eh_dev)
{
	int cpu;

	if (!dma_mapping_error(eh_dev->dev, eh_dev->decompr_status_dma)) {
		dma_unmap_single_attrs(eh_dev->dev, eh_dev->decompr_status_dma,
				       sizeof(eh_dev->decompr_status),
				       DMA_BIDIRECTIONAL,
				       eh_dev->coh_dma_attrs);
		eh_dev->decompr_status_dma = DMA_MAPPING_ERROR;
	}
	if (!eh_dev->bounce)
		return;

	for_each_possible_cpu(cpu) {
		struct eh_bounce_buf *buf = per_cpu_ptr(eh_dev->bounce, cpu);

		if (!dma_mapping_error(eh_dev->dev, buf->dma)) {
			dma_unmap_page_attrs(eh_dev->dev, buf->dma, PAGE_SIZE,
					     DMA_TO_DEVICE,
					     eh_dev->rd_dma_attrs);
			buf->dma = DMA_MAPPING_ERROR;
		}
		if (buf->page) {
			__free_page(buf->page);
			buf->page = NULL;
			buf->vaddr = NULL;
		}
	}
	free_percpu(eh_dev->bounce);
	eh_dev->bounce = NULL;
}

static int eh_init_decompression(struct eh_device *eh_dev)
{
	int cpu, ret = 0;

	eh_dev->decompr_status_dma = DMA_MAPPING_ERROR;
	eh_dev->bounce = alloc_percpu(struct eh_bounce_buf);
	if (!eh_dev->bounce)
		return -ENOMEM;

	for_each_possible_cpu(cpu) {
		struct eh_bounce_buf *buf = per_cpu_ptr(eh_dev->bounce, cpu);

		buf->page = NULL;
		buf->vaddr = NULL;
		buf->dma = DMA_MAPPING_ERROR;
	}

	for_each_possible_cpu(cpu) {
		struct eh_bounce_buf *buf = per_cpu_ptr(eh_dev->bounce, cpu);
		struct page *page = alloc_page(GFP_KERNEL | __GFP_ZERO);

		if (!page) {
			ret = -ENOMEM;
			goto out_cleanup;
		}
		buf->page = page;
		buf->vaddr = page_address(page);
		buf->dma = dma_map_page_attrs(eh_dev->dev, page, 0, PAGE_SIZE,
					      DMA_TO_DEVICE,
					      eh_dev->rd_dma_attrs);
		if (dma_mapping_error(eh_dev->dev, buf->dma)) {
			ret = -EIO;
			goto out_cleanup;
		}
	}

	if (eh_dev->dcmd_status_in_mem) {
		eh_dev->decompr_status_dma =
			dma_map_single_attrs(eh_dev->dev,
					     eh_dev->decompr_status,
					     sizeof(eh_dev->decompr_status),
					     DMA_BIDIRECTIONAL,
					     eh_dev->coh_dma_attrs);
		if (dma_mapping_error(eh_dev->dev,
				      eh_dev->decompr_status_dma)) {
			ret = -EIO;
			goto out_cleanup;
		}
	}

	return 0;

out_cleanup:
	eh_deinit_decompression(eh_dev);

	return ret;
}

static void eh_hw_deinit(struct eh_device *eh_dev)
{
	eh_deinit_decompression(eh_dev);
	eh_deinit_compression(eh_dev);
#ifdef CONFIG_GOOGLE_EH_PERF_STAT
	free_percpu(eh_dev->perf);
	eh_dev->perf = NULL;
#endif
	iounmap(eh_dev->regs);
	eh_dev->regs = NULL;
}

/* Initialize HW related stuff */
static int eh_hw_init(struct eh_device *eh_dev, u32 fifo_size,
		      phys_addr_t regs, unsigned short quirks)
{
	int ret;
	unsigned long feature;
	bool rd_coherent, wr_coherent;

	eh_dev->quirks = quirks;

	eh_dev->regs = ioremap(regs, EH_REGS_SIZE);
	if (!eh_dev->regs)
		return -ENOMEM;

	feature = eh_read_register(eh_dev, EH_REG_HWFEATURES2);
#ifdef CONFIG_GOOGLE_EH_PERF_STAT
	eh_dev->hwid = eh_read_register(eh_dev, EH_REG_HWID);
	eh_dev->hwfeatures2 = feature;
	eh_dev->perf = alloc_percpu(struct eh_perf_stat);
	if (!eh_dev->perf) {
		ret = -ENOMEM;
		goto iounmap;
	}
#endif
	eh_dev->decompr_cmd_count = EH_FEATURES2_DECOMPR_CMDS(feature);
	rd_coherent = EH_FEATURES2_RD_COHERENT(feature);
	wr_coherent = EH_FEATURES2_WR_COHERENT(feature);
	eh_dev->rd_dma_attrs = rd_coherent ? DMA_ATTR_SKIP_CPU_SYNC : 0;
	eh_dev->wr_dma_attrs = wr_coherent ? DMA_ATTR_SKIP_CPU_SYNC : 0;
	eh_dev->coh_dma_attrs = (rd_coherent && wr_coherent) ?
				DMA_ATTR_SKIP_CPU_SYNC : 0;
	eh_dev->dcmd_status_in_mem =
		EH_FEATURES2_RESULT_WR(feature) &&
		((rd_coherent && wr_coherent) ||
		 IS_ENABLED(CONFIG_GOOGLE_EH_DCMD_STATUS_IN_MEMORY));

	/*
	 * Since EH uses per-cpu mapping for decompression bounce buffer, it
	 * couldn't support if the number of CPUs is greater than the number
	 * of decompression command register.
	 */
	if (eh_dev->decompr_cmd_count < num_possible_cpus()) {
		pr_err("Too many cpus to support EH decompresion: cpus %d decopmrcmd %d\n",
		       num_possible_cpus(), eh_dev->decompr_cmd_count);
		ret = -EINVAL;
		goto iounmap;
	}

	if (eh_init_compression(eh_dev, fifo_size)) {
		ret = -EINVAL;
		goto iounmap;
	}

	if (eh_init_decompression(eh_dev)) {
		ret = -EINVAL;
		goto deinit_compr;
	}

	/* reset the block */
	if (eh_reset(eh_dev)) {
		ret = -ETIMEDOUT;
		goto deinit_decompr;
	}

	/* set up the fifo and enable */
	eh_compr_fifo_init(eh_dev);

	/* enable all the interrupts */
	eh_write_register(eh_dev, EH_REG_INTRP_MASK_ERROR, 0);

	return 0;

deinit_decompr:
	eh_deinit_decompression(eh_dev);
deinit_compr:
	eh_deinit_compression(eh_dev);
iounmap:
#ifdef CONFIG_GOOGLE_EH_PERF_STAT
	free_percpu(eh_dev->perf);
	eh_dev->perf = NULL;
#endif
	iounmap(eh_dev->regs);
	eh_dev->regs = NULL;

	pr_err("failed to eh_hw_init %d\n", ret);
	return ret;
}

/* EmeraldHill initialization entry */
static int eh_init(struct eh_device *eh_dev, u32 fifo_size, phys_addr_t regs,
		   int error_irq, int comp_irq, unsigned short quirks)
{
	int ret;

	/* verify fifo_size is a power of two and less than 32k */
	if (!fifo_size || __ffs(fifo_size) != __fls(fifo_size) ||
	    (fifo_size > EH_MAX_FIFO_SIZE)) {
		pr_err("invalid fifo size %u\n", fifo_size);
		return -EINVAL;
	}

	ret = eh_hw_init(eh_dev, fifo_size, regs, quirks);
	if (ret)
		return ret;

	ret = eh_sw_init(eh_dev, error_irq, comp_irq);
	if (ret) {
		eh_hw_deinit(eh_dev);
		return ret;
	}

	return 0;
}

static int eh_setup_dcmd(struct eh_device *eh_dev, unsigned int index,
			 void *src, unsigned int slen, struct page *dst_page,
			 dma_addr_t *src_dma_out, dma_addr_t *dst_dma_out,
			 bool *src_premapped_out)
{
	struct eh_bounce_buf *bounce = per_cpu_ptr(eh_dev->bounce, index);
	dma_addr_t src_dma, dst_dma;
	unsigned long alignment;
	unsigned long csize_data;
	unsigned long src_data;
	unsigned long dst_data;
	bool src_premapped;

	/*
	 * EH can accept only aligned source buffers for decompression
	 *
	 * Compressed data buffer must be one of:
	 *   64B aligned, max 64B of data
	 *  128B aligned, max 128B of data
	 *  256B aligned, max 256B of data
	 *  512B aligned, max 512B of data
	 * 1024B aligned, max 1024B of data
	 * 2048B aligned, max 2048B of data
	 * 4096B aligned, max 4096B of data
	 */
	if (likely(src == bounce->vaddr)) {
		src_dma = bounce->dma;
		if (unlikely(!(eh_dev->rd_dma_attrs & DMA_ATTR_SKIP_CPU_SYNC)))
			dma_sync_single_for_device(eh_dev->dev, src_dma, slen,
						   DMA_TO_DEVICE);
		alignment = PAGE_SIZE;
		src_premapped = true;
	} else {
		alignment = (unsigned long)src ?
			    (1UL << __ffs((unsigned long)src)) : 0;
		if (!virt_addr_valid(src) || alignment < 64 ||
		    slen > alignment) {
			memcpy(bounce->vaddr, src, slen);
			src_dma = bounce->dma;
			if (unlikely(!(eh_dev->rd_dma_attrs &
				       DMA_ATTR_SKIP_CPU_SYNC)))
				dma_sync_single_for_device(eh_dev->dev, src_dma,
							   slen, DMA_TO_DEVICE);
			alignment = PAGE_SIZE;
			src_premapped = true;
			eh_perf_inc(eh_dev, EH_PERF_DCMD_BOUNCE_COPIES);
		} else {
			struct page *src_page = virt_to_page(src);
			size_t src_off = offset_in_page(src);

			if (alignment > PAGE_SIZE)
				alignment = PAGE_SIZE;
			src_dma = dma_map_page_attrs(eh_dev->dev, src_page,
						     src_off, slen,
						     DMA_TO_DEVICE,
						     eh_dev->rd_dma_attrs);
			if (unlikely(dma_mapping_error(eh_dev->dev, src_dma)))
				return -EIO;
			src_premapped = false;
			eh_perf_inc(eh_dev, EH_PERF_DCMD_DMA_MAPS);
		}
	}

	dst_dma = dma_map_page_attrs(eh_dev->dev, dst_page, 0, PAGE_SIZE,
				     DMA_FROM_DEVICE, eh_dev->wr_dma_attrs);
	if (unlikely(dma_mapping_error(eh_dev->dev, dst_dma))) {
		if (unlikely(!src_premapped))
			dma_unmap_page_attrs(eh_dev->dev, src_dma, slen,
					     DMA_TO_DEVICE,
					     eh_dev->rd_dma_attrs);
		return -EIO;
	}
	eh_perf_inc(eh_dev, EH_PERF_DCMD_DMA_MAPS);

	csize_data = slen << EH_DCMD_CSIZE_SIZE_SHIFT;
	writeq_relaxed(csize_data, eh_dev->regs + EH_REG_DCMD_CSIZE(index));

	if (likely(eh_dev->dcmd_status_in_mem)) {
		size_t slot_sz = sizeof(eh_dev->decompr_status[0]);

		WRITE_ONCE(eh_dev->decompr_status[index].status,
			   (unsigned long)EH_DCMD_PENDING <<
			   EH_DCMD_DEST_STATUS_SHIFT);
		if (unlikely(!(eh_dev->coh_dma_attrs & DMA_ATTR_SKIP_CPU_SYNC)))
			dma_sync_single_range_for_device(eh_dev->dev,
							 eh_dev->decompr_status_dma,
							 index * slot_sz,
							 slot_sz,
							 DMA_BIDIRECTIONAL);
		writeq_relaxed((1UL << EH_DCMD_RES_ENABLE_SHIFT) |
			       (eh_dev->decompr_status_dma + index * slot_sz),
			       eh_dev->regs + EH_REG_DCMD_RES(index));
	}

	src_data = ((u64)(__ffs(alignment) - 5)) << EH_DCMD_BUF_SIZE_SHIFT;
	src_data |= src_dma;
	writeq_relaxed(src_data, eh_dev->regs + EH_REG_DCMD_BUF0(index));
	writeq_relaxed(0, eh_dev->regs + EH_REG_DCMD_BUF1(index));
	writeq_relaxed(0, eh_dev->regs + EH_REG_DCMD_BUF2(index));
	writeq_relaxed(0, eh_dev->regs + EH_REG_DCMD_BUF3(index));

	dst_data = dst_dma & EH_DCMD_DEST_BUF_MASK;
	dst_data |= ((unsigned long)EH_DCMD_PENDING)
		    << EH_DCMD_DEST_STATUS_SHIFT;
	/* writeq() supplies __iowmb() ordering DRAM + relaxed MMIO writes */
	eh_write_register(eh_dev, EH_REG_DCMD_DEST(index), dst_data);

	*src_dma_out = src_dma;
	*dst_dma_out = dst_dma;
	*src_premapped_out = src_premapped;
	return 0;
}

void *eh_dcmd_scratch(struct eh_device *eh_dev, unsigned int cpu)
{
	return per_cpu_ptr(eh_dev->bounce, cpu)->vaddr;
}
EXPORT_SYMBOL(eh_dcmd_scratch);

int eh_compress_page(struct eh_device *eh_dev, struct page *page, void *priv)
{
	/*
	 * Refuse admission while suspended or removed. A request admitted in
	 * the window between eh_suspend()'s in-flight check and the clock gate
	 * would be silently discarded when eh_resume() -> eh_compr_fifo_init()
	 * resets the descriptor index registers, stranding its submitter.
	 * Callers retry on -EBUSY.
	 */
	if (unlikely(eh_admission_closed(eh_dev)))
		return -EBUSY;

	/*
	 * Counted here, at the single point where a request enters the
	 * driver, and released only once its completion callback has
	 * returned. Everything between those two points -- hardware ring,
	 * software FIFO, the callback itself -- is therefore covered by one
	 * atomic, which is what lets eh_suspend() ask a question it can
	 * actually rely on.
	 *
	 * Must be taken before the request can be observed anywhere, or the
	 * drain in eh_suspend() could miss it and gate the clock with work
	 * still outstanding.
	 */
	atomic_inc(&eh_dev->nr_inflight);

	/*
	 * atomic_inc() is unordered, so the re-check below could be hoisted
	 * above it and both halves of the Dekker pair with eh_suspend()
	 * would miss. request_to_hw_fifo() needs the same barrier.
	 */
	smp_mb__after_atomic();

	/* Re-check after publishing the count, to close the race with suspend */
	if (unlikely(eh_admission_closed(eh_dev))) {
		eh_request_done(eh_dev);
		return -EBUSY;
	}

	if (!try_request_to_hw_fifo(eh_dev, priv))
		return 0;

	request_to_sw_fifo(eh_dev, priv);
	return 0;
}
EXPORT_SYMBOL(eh_compress_page);

/*
 * Submit a batch of @count cookies on @list (oldest-first via cookie->list)
 * with a single nr_inflight accounting step, a single fifo_prod_lock trylock +
 * MMIO WRIDX doorbell for whatever fits in the HW ring, and a single
 * llist_add_batch() push into sw_fifo for any overflow.
 *
 * Returns 0 once all @count cookies have been accepted (leaving @list empty),
 * or -EBUSY with @list untouched when admission is closed.
 */
int eh_compress_batch(struct eh_device *eh_dev, struct list_head *list,
		      unsigned int count)
{
	struct llist_node *failed = NULL;

	if (unlikely(!count || list_empty(list)))
		return 0;

	if (unlikely(eh_admission_closed(eh_dev)))
		return -EBUSY;

	atomic_add(count, &eh_dev->nr_inflight);

	/*
	 * Pair with smp_store_mb() in eh_suspend()/eh_of_remove()/eh_destroy()
	 * so neither side misses the Dekker check.
	 */
	smp_mb__after_atomic();

	if (unlikely(eh_admission_closed(eh_dev))) {
		eh_request_done_batch(eh_dev, count);
		return -EBUSY;
	}

	if (eh_sw_fifo_empty(eh_dev) && !fifo_full(eh_dev) &&
	    spin_trylock(&eh_dev->fifo_prod_lock)) {
		u32 submitted = 0;

		if (eh_sw_fifo_empty(eh_dev) && !fifo_full(eh_dev)) {
			while (!list_empty(list) &&
			       atomic_read(&eh_dev->nr_request) + submitted <
			       eh_dev->fifo_size) {
				struct zcomp_cookie *c;
				unsigned int write_idx;
				struct eh_completion *compl;
				dma_addr_t src_dma;

				c = list_first_entry(list, struct zcomp_cookie,
						     list);
				list_del(&c->list);

				src_dma = dma_map_page_attrs(eh_dev->dev,
							     c->page, 0,
							     PAGE_SIZE,
							     DMA_TO_DEVICE,
							     eh_dev->rd_dma_attrs);
				if (unlikely(dma_mapping_error(eh_dev->dev,
							       src_dma))) {
					c->eh_node.next = failed;
					failed = &c->eh_node;
					continue;
				}

				write_idx = fifo_write_index(eh_dev);
				eh_setup_descriptor(eh_dev, src_dma, write_idx);

				compl = &eh_dev->completions[write_idx];
				compl->priv = c;
				compl->src_dma = src_dma;

				eh_dev->write_index =
					(eh_dev->write_index + 1) &
					eh_dev->fifo_color_mask;
				submitted++;
			}

			if (likely(submitted)) {
#ifdef CONFIG_SOC_ZUMA
				exynos_update_ip_idle_status(eh_dev->ip_index,
							     0);
#endif
				atomic_add(submitted, &eh_dev->nr_request);
				/*
				 * Order nr_request visibility before the
				 * hardware doorbell and comp_wq wakeup check.
				 */
				smp_mb__after_atomic();
				eh_write_register(eh_dev, EH_REG_CDESC_WRIDX,
						  eh_dev->write_index);
				eh_perf_add(eh_dev,
					    EH_PERF_COMP_PAGES_SUBMITTED,
					    submitted);
				eh_perf_add(eh_dev,
					    EH_PERF_COMP_DIRECT_SUBMITS,
					    submitted);
				eh_perf_inc(eh_dev, EH_PERF_COMP_DOORBELLS);
			}
		}

		spin_unlock(&eh_dev->fifo_prod_lock);

		/* spin_unlock() orders nr_request before waitqueue_active() */
		if (submitted && waitqueue_active(&eh_dev->comp_wq))
			wake_up(&eh_dev->comp_wq);
	}

	while (failed) {
		struct llist_node *next = failed->next;
		struct zcomp_cookie *c = llist_entry(failed,
						     struct zcomp_cookie,
						     eh_node);
		bool deferred = (*eh_dev->comp_callback)(1, NULL, 0, c);

		if (!deferred)
			eh_request_done(eh_dev);
		failed = next;
	}

	if (!list_empty(list)) {
		struct llist_node *head = NULL, *tail = NULL;
		struct zcomp_cookie *c, *tmp;
		u32 rem = 0;

		/*
		 * Build newest-first [head .. tail] so eh_sw_fifo_pull()'s
		 * reversal restores the original oldest-first FIFO order.
		 */
		list_for_each_entry_safe(c, tmp, list, list) {
			list_del(&c->list);
			c->eh_node.next = head;
			head = &c->eh_node;
			if (!tail)
				tail = &c->eh_node;
			rem++;
		}

		eh_perf_add(eh_dev, EH_PERF_COMP_SW_FIFO_FALLBACKS, rem);
		if (llist_add_batch(head, tail,
				    &eh_dev->sw_fifo.submit_list)) {
			/*
			 * llist_add_batch() executes try_cmpxchg() (full
			 * smp_mb()) before waitqueue_active() checks comp_wq.
			 */
			if (waitqueue_active(&eh_dev->comp_wq))
				wake_up(&eh_dev->comp_wq);
		}
	}

	return 0;
}
EXPORT_SYMBOL(eh_compress_batch);

/*
 * eh_decompress_page
 *
 * Decompress a page synchronously. Uses polling for completion.
 *
 * No lock is taken here. The caller holds the zram slot lock across the whole
 * call, and get_cpu()/put_cpu() pin this task to the CPU whose decompression
 * command register and bounce buffer the request uses. Neither excludes
 * another CPU, and neither excludes a system-sleep transition, so exclusion
 * against eh_suspend()/eh_of_remove() is provided by the admission test and
 * the in-flight count below.
 */
int eh_decompress_page(struct eh_device *eh_dev, void *src,
		       unsigned int slen, struct page *page)
{
	int ret = 0;
	int index;
	unsigned long timeout;
	unsigned long status;
	dma_addr_t src_dma = 0, dst_dma = 0;
	bool src_premapped = false;
#ifdef CONFIG_GOOGLE_EH_PERF_STAT
	u64 t_start, t_poll, poll_iters = 0;
#endif

	/*
	 * Since it uses per-cpu bounce buffer, it doesn't allow to be called
	 * interrupt context.
	 */
	WARN_ON(in_interrupt());

	if (unlikely(!src || !slen || slen > PAGE_SIZE))
		return -EINVAL;

	/*
	 * Check the caller's compressed input before any bounce-buffer memcpy,
	 * so KMSAN reports uninitialized source bytes with their real origin.
	 */
	kmsan_check_memory(src, slen);

	/*
	 * Refuse admission while suspended or removed, as eh_compress_page()
	 * does: a command programmed after the clock gate is never retired.
	 * There is nothing to hand back and nothing to retry with -- this
	 * runs on the swap-in fault path with the zram slot lock held.
	 */
	if (unlikely(eh_admission_closed(eh_dev)))
		return -EBUSY;

	/*
	 * Counted before the command register is written and released only
	 * after the last status read, so a non-zero count always means the
	 * engine is being touched. No drain callback is needed the way a
	 * compression needs one: this is synchronous in the faulting task.
	 */
	atomic_inc(&eh_dev->nr_inflight);

	/*
	 * atomic_inc() is unordered, so without this barrier both halves of
	 * the Dekker pair with eh_suspend() can miss: this CPU reads
	 * suspended as false while suspend reads the count as still zero.
	 * Same pairing, and same reason, as eh_compress_page().
	 */
	smp_mb__after_atomic();

	/* Re-check after publishing the count, to close the race with suspend */
	if (unlikely(eh_admission_closed(eh_dev))) {
		eh_request_done(eh_dev);
		return -EBUSY;
	}

	index = get_cpu();
	pr_devel("[%s]: submit: cpu %u slen %u\n", current->comm, index, slen);

#ifdef CONFIG_GOOGLE_EH_PERF_STAT
	t_start = ktime_get_ns();
#endif
	/* program decompress register (no IRQ) */
	ret = eh_setup_dcmd(eh_dev, index, src, slen, page, &src_dma, &dst_dma,
			    &src_premapped);
	if (unlikely(ret)) {
		put_cpu();
		eh_request_done(eh_dev);
		return ret;
	}

#ifdef CONFIG_GOOGLE_EH_PERF_STAT
	t_poll = ktime_get_ns();
#endif
	timeout = jiffies + msecs_to_jiffies(EH_POLL_DELAY_MS);
	if (likely(eh_dev->dcmd_status_in_mem &&
		   (eh_dev->coh_dma_attrs & DMA_ATTR_SKIP_CPU_SYNC))) {
		/*
		 * Spin directly in L1D on this CPU's dedicated coherent status
		 * cacheline instead of entering WFE (which incurs ~600 ns core
		 * wake latency on GS101 for a ~1.5-2 us DMA operation) or
		 * polling uncached MMIO.
		 */
		for (;;) {
#ifdef CONFIG_GOOGLE_EH_PERF_STAT
			poll_iters++;
#endif
			status = EH_DCMD_DEST_STATUS(
				READ_ONCE(eh_dev->decompr_status[index].status));
			if (status != EH_DCMD_PENDING)
				break;
			if (unlikely(time_after(jiffies, timeout))) {
				pr_err("poll timeout on decompression\n");
				eh_dump_regs(eh_dev);
				ret = -ETIME;
				goto out_unmap;
			}
			cpu_relax();
		}
		/* Order destination page reads after hardware completion write */
		smp_rmb();
		kmsan_unpoison_memory(&eh_dev->decompr_status[index].status,
				      sizeof(eh_dev->decompr_status[index].status));
	} else {
		for (;;) {
#ifdef CONFIG_GOOGLE_EH_PERF_STAT
			poll_iters++;
#endif
			status = eh_read_dcmd_status(eh_dev, index);
			if (status != EH_DCMD_PENDING)
				break;
			if (unlikely(time_after(jiffies, timeout))) {
				pr_err("poll timeout on decompression\n");
				eh_dump_regs(eh_dev);
				ret = -ETIME;
				goto out_unmap;
			}
			cpu_relax();
		}
	}

#ifdef CONFIG_GOOGLE_EH_PERF_STAT
	{
		struct eh_perf_stat *p = this_cpu_ptr(eh_dev->perf);

		p->cnt[EH_PERF_DCMD_POLL_ITERS] += poll_iters;
		eh_perf_hist_record(&p->dcmd_poll, ktime_get_ns() - t_poll);
	}
#endif
	pr_devel("dcmd [%u] status = %lu\n", index, status);

	if (status != EH_DCMD_DECOMPRESSED) {
		pr_err("dcmd [%u] bad status %lu\n", index, status);
		eh_dump_regs(eh_dev);
		ret = -EIO;
	}

out_unmap:
	dma_unmap_page_attrs(eh_dev->dev, dst_dma, PAGE_SIZE, DMA_FROM_DEVICE,
			     eh_dev->wr_dma_attrs);
	if (unlikely(!src_premapped))
		dma_unmap_page_attrs(eh_dev->dev, src_dma, slen, DMA_TO_DEVICE,
				     eh_dev->rd_dma_attrs);
#ifdef CONFIG_GOOGLE_EH_PERF_STAT
	eh_perf_hist_record(&this_cpu_ptr(eh_dev->perf)->dcmd_total,
			    ktime_get_ns() - t_start);
#endif
	put_cpu();

	/*
	 * dma_map_page_attrs(..., DMA_FROM_DEVICE) unpoisons @page at map
	 * time; if hardware failed or timed out, re-poison it so callers
	 * cannot silently read uninitialized destination bytes under KMSAN.
	 */
	if (unlikely(ret) && !PageHighMem(page))
		kmsan_poison_memory(page_address(page), PAGE_SIZE, GFP_ATOMIC);

	/*
	 * Released last, and after put_cpu(), so the count spans the whole
	 * register window.
	 */
	eh_request_done(eh_dev);
	return ret;
}
EXPORT_SYMBOL(eh_decompress_page);

struct eh_device *eh_create(eh_cb_fn comp, eh_drain_fn drain, void *drain_priv)
{
	struct eh_device *ret = ERR_PTR(-ENODEV);

	spin_lock(&eh_dev_list_lock);
	if (!list_empty(&eh_dev_list)) {
		ret = list_first_entry(&eh_dev_list, struct eh_device,
				       eh_dev_list);
		/* _init, so a later removal of the same node is a no-op */
		list_del_init(&ret->eh_dev_list);
	}
	spin_unlock(&eh_dev_list_lock);
	if (IS_ERR(ret))
		return ret;

	ret->comp_callback = comp;
	ret->drain_cb = drain;
	ret->flush_done_cb = NULL;
	ret->drain_priv = drain_priv;

	return ret;
}
EXPORT_SYMBOL(eh_create);

void eh_set_flush_done(struct eh_device *eh_dev, eh_flush_done_fn flush_done)
{
	eh_dev->flush_done_cb = flush_done;
}
EXPORT_SYMBOL(eh_set_flush_done);

/*
 * Progress-tracked drain of eh_dev->nr_inflight.
 *
 * Because sw_fifo is unbounded, a large swap burst can legitimately take more
 * than a fixed 1s timeout while retiring thousands of pages per second. Reset
 * @stall_deadline whenever nr_inflight decreases so active drains run to
 * completion, while still catching wedged pipelines (@stall_ms) and bounding
 * system suspend (@max_total_ms) safely below DPM_WATCHDOG.
 */
static bool eh_wait_for_drain(struct eh_device *eh_dev,
			      unsigned int stall_ms,
			      unsigned int max_total_ms,
			      bool abort_on_wakeup)
{
	unsigned long stall_deadline = jiffies + msecs_to_jiffies(stall_ms);
	unsigned long total_deadline = max_total_ms ?
		jiffies + msecs_to_jiffies(max_total_ms) : 0;
	int prev = atomic_read(&eh_dev->nr_inflight);

	while (prev > 0) {
		int cur;

		if (abort_on_wakeup && pm_wakeup_pending())
			return false;

		if (!eh_sw_fifo_empty(eh_dev) ||
		    atomic_read(&eh_dev->nr_request))
			wake_up(&eh_dev->comp_wq);

		if (wait_event_timeout(eh_dev->idle_wq,
				       !atomic_read(&eh_dev->nr_inflight),
				       msecs_to_jiffies(EH_DRAIN_SLICE_MS)))
			return true;

		cur = atomic_read(&eh_dev->nr_inflight);
		if (!cur)
			return true;

		if (cur < prev) {
			prev = cur;
			stall_deadline = jiffies + msecs_to_jiffies(stall_ms);
		} else if (time_after_eq(jiffies, stall_deadline)) {
			return false;
		}

		if (max_total_ms && time_after_eq(jiffies, total_deadline))
			return false;
	}

	return true;
}

void eh_destroy(struct eh_device *eh_dev)
{
	/*
	 * Drain before tearing down. The caller (zcomp_eh_destroy) frees the
	 * cookie pool and its workqueue right after this returns, and the
	 * compression thread is still live: a request retired after that
	 * would call the already-freed completion callback/priv. Hand back
	 * anything the upper layer is still holding, close admission, and
	 * drain nr_inflight with forward-progress tracking.
	 */
	if (eh_dev->drain_cb)
		(*eh_dev->drain_cb)(eh_dev->drain_priv);

	smp_store_mb(eh_dev->destroying, true);

	if (!eh_wait_for_drain(eh_dev, EH_TEARDOWN_STALL_MS, 0, false))
		pr_warn("eh: %d request(s) stalled in flight at destroy\n",
			atomic_read(&eh_dev->nr_inflight));

	eh_dev->comp_callback = NULL;
	/* Don't leave suspend a way into a device that's been handed back */
	eh_dev->drain_cb = NULL;
	eh_dev->flush_done_cb = NULL;
	eh_dev->drain_priv = NULL;
	WRITE_ONCE(eh_dev->destroying, false);

	/*
	 * If the platform device was already removed its buffers are gone;
	 * re-publishing it would let a later eh_create() hand out a device
	 * with a dangling fifo and NULL regs. Leave it out of the pool.
	 */
	if (READ_ONCE(eh_dev->removed))
		return;

	spin_lock(&eh_dev_list_lock);
	list_add(&eh_dev->eh_dev_list, &eh_dev_list);
	spin_unlock(&eh_dev_list_lock);
}
EXPORT_SYMBOL(eh_destroy);

#ifdef CONFIG_OF
#ifdef CONFIG_GOOGLE_EH_PERF_STAT
static void eh_perf_hist_merge(struct eh_lat_hist *dst,
			       const struct eh_lat_hist *src)
{
	int i;

	dst->count += src->count;
	dst->total_ns += src->total_ns;
	if (src->max_ns > dst->max_ns)
		dst->max_ns = src->max_ns;
	for (i = 0; i < EH_PERF_HIST_BUCKETS; i++)
		dst->buckets[i] += src->buckets[i];
}

static int eh_perf_emit_hist(char *buf, int len, const char *name,
			     const struct eh_lat_hist *hist)
{
	int i;

	len += sysfs_emit_at(buf, len, "%s:", name);
	for (i = 0; i < EH_PERF_HIST_BUCKETS; i++)
		len += sysfs_emit_at(buf, len, " %llu", hist->buckets[i]);
	len += sysfs_emit_at(buf, len, "\n");
	return len;
}

static ssize_t perf_stat_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct eh_device *eh_dev = dev_get_drvdata(dev);
	struct eh_perf_stat sum = {};
	unsigned long f = eh_dev->hwfeatures2;
	u64 dcmd_avg, poll_avg;
	int cpu, len = 0;

	for_each_possible_cpu(cpu) {
		const struct eh_perf_stat *p = per_cpu_ptr(eh_dev->perf, cpu);
		int i;

		eh_perf_hist_merge(&sum.dcmd_total, &p->dcmd_total);
		eh_perf_hist_merge(&sum.dcmd_poll, &p->dcmd_poll);
		for (i = 0; i < EH_PERF_NR_COUNTERS; i++)
			sum.cnt[i] += p->cnt[i];
	}

	dcmd_avg = sum.dcmd_total.count ?
		   sum.dcmd_total.total_ns / sum.dcmd_total.count : 0;
	poll_avg = sum.dcmd_poll.count ?
		   sum.dcmd_poll.total_ns / sum.dcmd_poll.count : 0;

	len += sysfs_emit_at(buf, len,
			     "hwfeatures2: raw=0x%lx hwid=0x%lx result_wr=%lu wide_reg=%lu desc_fixed=%lu wr_coh=%lu rd_coh=%lu buf_max=%lu decompr_cmds=%lu desc_type=%lu fifos=%lu\n",
			     f, eh_dev->hwid,
			     EH_FEATURES2_RESULT_WR(f),
			     EH_FEATURES2_WIDE_REG(f),
			     EH_FEATURES2_DESC_FIXED(f),
			     EH_FEATURES2_WR_COHERENT(f),
			     EH_FEATURES2_RD_COHERENT(f),
			     EH_FEATURES2_BUF_MAX(f),
			     EH_FEATURES2_DECOMPR_CMDS(f),
			     EH_FEATURES2_DESC_TYPE(f),
			     EH_FEATURES2_FIFOS(f));
	len += sysfs_emit_at(buf, len,
			     "config: fifo_size=%u size_limit_bytes=%u dcmd_status_in_mem=%u rd_skip_sync=%u wr_skip_sync=%u\n",
			     eh_dev->fifo_size,
			     IS_ENABLED(CONFIG_GOOGLE_EH_CFIFO_DST_BUFFER_3KB) ? 3072 : 4096,
			     eh_dev->dcmd_status_in_mem,
			     !!(eh_dev->rd_dma_attrs & DMA_ATTR_SKIP_CPU_SYNC),
			     !!(eh_dev->wr_dma_attrs & DMA_ATTR_SKIP_CPU_SYNC));
	len += sysfs_emit_at(buf, len,
			     "dcmd: count=%llu avg_ns=%llu max_ns=%llu poll_iters=%llu dma_maps=%llu bounce=%llu\n",
			     sum.dcmd_total.count, dcmd_avg,
			     sum.dcmd_total.max_ns,
			     sum.cnt[EH_PERF_DCMD_POLL_ITERS],
			     sum.cnt[EH_PERF_DCMD_DMA_MAPS],
			     sum.cnt[EH_PERF_DCMD_BOUNCE_COPIES]);
	len = eh_perf_emit_hist(buf, len, "dcmd_total_ns_hist",
				&sum.dcmd_total);
	len += sysfs_emit_at(buf, len,
			     "dcmd_poll: count=%llu avg_ns=%llu max_ns=%llu\n",
			     sum.dcmd_poll.count, poll_avg,
			     sum.dcmd_poll.max_ns);
	len = eh_perf_emit_hist(buf, len, "dcmd_poll_ns_hist", &sum.dcmd_poll);
	len += sysfs_emit_at(buf, len,
			     "comp: submitted=%llu direct=%llu sw_fifo=%llu doorbells=%llu refill_batches=%llu irq_waits=%llu irqs=%llu\n",
			     sum.cnt[EH_PERF_COMP_PAGES_SUBMITTED],
			     sum.cnt[EH_PERF_COMP_DIRECT_SUBMITS],
			     sum.cnt[EH_PERF_COMP_SW_FIFO_FALLBACKS],
			     sum.cnt[EH_PERF_COMP_DOORBELLS],
			     sum.cnt[EH_PERF_COMP_REFILL_BATCHES],
			     sum.cnt[EH_PERF_COMP_IRQ_WAITS],
			     sum.cnt[EH_PERF_COMP_IRQS]);
	len += sysfs_emit_at(buf, len,
			     "cdesc: compressed=%llu copied=%llu abort=%llu zero=%llu err=%llu\n",
			     sum.cnt[EH_PERF_CDESC_COMPRESSED],
			     sum.cnt[EH_PERF_CDESC_COPIED],
			     sum.cnt[EH_PERF_CDESC_ABORT],
			     sum.cnt[EH_PERF_CDESC_ZERO],
			     sum.cnt[EH_PERF_CDESC_ERR]);

	return len;
}

static ssize_t perf_stat_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct eh_device *eh_dev = dev_get_drvdata(dev);
	int cpu;

	for_each_possible_cpu(cpu)
		memset(per_cpu_ptr(eh_dev->perf, cpu), 0,
		       sizeof(struct eh_perf_stat));

	return count;
}
static DEVICE_ATTR_RW(perf_stat);
#endif

static int eh_of_probe(struct platform_device *pdev)
{
	struct eh_device *eh_dev;
	struct resource *mem = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	int error_irq, comp_irq, ret = 0;
	unsigned short quirks = 0;
	struct clk *clk;

	pr_info("starting probing\n");

	if (!mem)
		return -ENODEV;

	error_irq = platform_get_irq(pdev, 0);
	if (error_irq < 0)
		return error_irq;

	comp_irq = platform_get_irq(pdev, 1);
	if (comp_irq < 0)
		return comp_irq;

	ret = dma_coerce_mask_and_coherent(&pdev->dev,
					   DMA_BIT_MASK(EH_DMA_BIT_MASK));
	if (ret) {
		dev_err(&pdev->dev, "failed to set %u-bit DMA mask: %d\n",
			EH_DMA_BIT_MASK, ret);
		return ret;
	}

#if IS_ENABLED(CONFIG_PKVM_S2MPU_V9)
	ret = pkvm_s2mpu_of_link_v9(&pdev->dev);
#elif IS_ENABLED(CONFIG_PKVM_S2MPU)
	ret = pkvm_s2mpu_of_link(&pdev->dev);
#endif
	if (ret == -EAGAIN) {
		return -EPROBE_DEFER;
	} else if (ret) {
		dev_err(&pdev->dev, "can't link with s2mpu, error %d\n", ret);
		return ret;
	}

	pm_runtime_enable(&pdev->dev);
	ret = pm_runtime_resume_and_get(&pdev->dev);
	if (ret < 0) {
		dev_err(&pdev->dev, "pm_runtime_resume_and_get returned %d\n",
			ret);
		goto disable_pm_runtime;
	}

	clk = of_clk_get_by_name(pdev->dev.of_node, "eh-clock");
	if (IS_ERR(clk)) {
		ret = PTR_ERR(clk);
		goto put_pm_runtime;
	}

	ret = clk_prepare_enable(clk);
	if (ret)
		goto put_clk;

	if (of_get_property(pdev->dev.of_node, "google,eh,ignore-gctrl-reset",
			    NULL))
		quirks |= EH_QUIRK_IGNORE_GCTRL_RESET;

	eh_dev = kzalloc(sizeof(*eh_dev), GFP_KERNEL);
	if (!eh_dev) {
		ret = -ENOMEM;
		goto put_disable_clk;
	}

	eh_dev->dev = &pdev->dev;

	ret = eh_init(eh_dev, eh_default_fifo_size, mem->start,
		      error_irq, comp_irq, quirks);
	if (ret)
		goto free_ehdev;
#ifdef CONFIG_SOC_ZUMA
	ret = exynos_get_idle_ip_index(dev_name(&pdev->dev));
	if (ret < 0) {
		pr_err("fail to get idle ip index\n");
		/*
		 * eh_init() succeeded, so the compression thread is running,
		 * both IRQs are registered and the fifo/completions/buffers
		 * are allocated. Tear all of that down before freeing; a bare
		 * kfree() here would leave the kthread and the IRQ handlers
		 * pointing at freed memory.
		 */
		goto deinit_ehdev;
	}
	eh_dev->ip_index = ret;
#endif
	eh_dev->clk = clk;
	platform_set_drvdata(pdev, eh_dev);
#ifdef CONFIG_GOOGLE_EH_PERF_STAT
	ret = device_create_file(&pdev->dev, &dev_attr_perf_stat);
	if (ret)
		dev_warn(&pdev->dev, "failed to create perf_stat sysfs: %d\n",
			 ret);
#endif

	pr_info("starting probing done\n");
	return 0;

#ifdef CONFIG_SOC_ZUMA
deinit_ehdev:
	/*
	 * eh_sw_init() left the device on eh_dev_list, which eh_create() hands
	 * out, so unlink it before the kfree() below.
	 */
	spin_lock(&eh_dev_list_lock);
	list_del_init(&eh_dev->eh_dev_list);
	spin_unlock(&eh_dev_list_lock);
	wake_up(&eh_dev->comp_wq);
	kthread_stop(eh_dev->comp_thread);
	cpu_latency_qos_remove_request(&eh_dev->pm_qos_req);
	free_irq(eh_dev->error_irq, eh_dev);
	free_irq(eh_dev->comp_irq, eh_dev);
	eh_hw_deinit(eh_dev);
#endif
free_ehdev:
	kfree(eh_dev);
put_disable_clk:
	clk_disable_unprepare(clk);
put_clk:
	clk_put(clk);
put_pm_runtime:
	pm_runtime_put_sync(&pdev->dev);
disable_pm_runtime:
	pm_runtime_disable(&pdev->dev);

	pr_err("Fail to probe %d\n", ret);
	return ret;
}

static void eh_of_remove(struct platform_device *pdev)
{
	struct eh_device *eh_dev = platform_get_drvdata(pdev);
	bool claimed;

#ifdef CONFIG_GOOGLE_EH_PERF_STAT
	device_remove_file(&pdev->dev, &dev_attr_perf_stat);
#endif

	/*
	 * Unlink first. eh_dev_list is the pool eh_create() hands devices
	 * out of, so taking the node out of it is what stops a new
	 * claimant appearing while the teardown below runs. A node that
	 * is self-linked instead was checked out by an upper layer and is
	 * still referenced by it.
	 */
	spin_lock(&eh_dev_list_lock);
	claimed = list_empty(&eh_dev->eh_dev_list);
	list_del_init(&eh_dev->eh_dev_list);
	spin_unlock(&eh_dev_list_lock);

	/*
	 * Drain before stopping the thread, as eh_suspend() does and for
	 * the same reason: only the thread retires requests, so stopping
	 * it first abandons whatever is still in the hardware ring or the
	 * software FIFO, and the submitter waits on a BIO nothing will
	 * ever complete.
	 *
	 * It must also run before removed is set below: the drain submits
	 * through eh_compress_page(), which refuses admission once removed
	 * is set, so setting the flag first would make every drained
	 * request a refused one -- off the upper layer's list by then, so
	 * nothing would retry it and its BIO reference would never be
	 * released.
	 *
	 * remove() cannot refuse the teardown the way eh_suspend()
	 * refuses the suspend, so a timeout is reported and the teardown
	 * proceeds. Reaching it means the pipeline is wedged, which the
	 * thread's own error path already treats as a hardware fault.
	 */
	if (eh_dev->drain_cb)
		(*eh_dev->drain_cb)(eh_dev->drain_priv);

	/*
	 * The device is going away; never hand it out again. The node is
	 * already off eh_dev_list, so eh_create() cannot hand it out in
	 * the window above.
	 *
	 * Ordered before the count read below: the producers publish their
	 * increment before re-reading this flag, so both sides need a full
	 * barrier or a request is admitted uncounted while the drain sees zero.
	 */
	smp_store_mb(eh_dev->removed, true);

	if (!eh_wait_for_drain(eh_dev, EH_TEARDOWN_STALL_MS, 0, false))
		pr_warn("eh: %d request(s) stalled in flight at remove\n",
			atomic_read(&eh_dev->nr_inflight));

	wake_up(&eh_dev->comp_wq);
	swake_up_one(&eh_dev->cirq_wq);
	kthread_stop(eh_dev->comp_thread);
	cpu_latency_qos_remove_request(&eh_dev->pm_qos_req);
	free_irq(eh_dev->error_irq, eh_dev);
	free_irq(eh_dev->comp_irq, eh_dev);

	/*
	 * A claimed device is still owned by the upper layer: the node was
	 * self-linked, meaning eh_create() handed it out and nobody called
	 * eh_destroy() yet. Do NOT deinitialize the hardware buffers in that
	 * case -- eh_hw_deinit() frees the fifo, the completions and the
	 * bounce buffers and NULLs regs, leaving the device the upper layer
	 * still holds with a dangling fifo and no registers, so the next
	 * eh_compress_page()/eh_decompress_page() writes through NULL.
	 *
	 * The struct has to outlive this remove regardless (eh_destroy()
	 * writes through the pointer it is handed), and it must stay
	 * functional, so leave the buffers intact and let the upper layer's
	 * eh_destroy() path release them. Only tear the hardware down for a
	 * device nobody else holds.
	 */
	if (!claimed) {
		unsigned long data;

		/*
		 * Disable the engine before releasing its buffers, as
		 * eh_suspend() does. eh_hw_deinit() free()s the compression
		 * output pages that the still-enabled FIFO would otherwise
		 * keep writing to if the drain above timed out (the pipeline
		 * is wedged and the thread reports it as a hardware fault).
		 */
		eh_write_register(eh_dev, EH_REG_INTRP_MASK_CMP, ~0UL);
		eh_write_register(eh_dev, EH_REG_INTRP_MASK_ERROR, ~0UL);
		eh_write_register(eh_dev, EH_REG_INTRP_MASK_DCMP, ~0UL);
		data = eh_read_register(eh_dev, EH_REG_CDESC_CTRL);
		data &= ~(1UL << EH_CDESC_CTRL_COMPRESS_ENABLE_SHIFT);
		eh_write_register(eh_dev, EH_REG_CDESC_CTRL, data);

		eh_hw_deinit(eh_dev);
		clk_disable_unprepare(eh_dev->clk);
		clk_put(eh_dev->clk);
		pm_runtime_put_sync(&pdev->dev);
		pm_runtime_disable(&pdev->dev);
		kfree(eh_dev);
		return;
	}

	pr_warn("eh: device still claimed at remove; leaving hardware up\n");
}

static int eh_suspend(struct device *dev)
{
	unsigned long data;
	struct eh_device *eh_dev = dev_get_drvdata(dev);

	/*
	 * Take back anything the upper layer is still holding. Requests
	 * batched on a block plug are released only when the owning task
	 * unplugs, and a task the freezer has already stopped will never
	 * unplug -- so unless they are handed over here they sit there while
	 * the clock is gated underneath them, and whoever submitted them
	 * blocks forever on a BIO reference nothing will ever complete.
	 *
	 * This has to happen before admission is closed below: the drain
	 * hands the batch back through eh_compress_page(), which refuses
	 * once suspended is set, so closing first would make every drained
	 * request a refused one, off the upper layer's list by then, with
	 * its BIO reference never released.
	 */
	if (eh_dev->drain_cb)
		(*eh_dev->drain_cb)(eh_dev->drain_priv);

	/*
	 * Close admission only now that the batch has been handed over, so
	 * the in-flight count can only fall from here. A request admitted in
	 * the window between this and the clock gate is still counted by
	 * nr_inflight, which the wait below covers; one admitted after it is
	 * refused rather than discarded by eh_compr_fifo_init() on resume.
	 *
	 * smp_store_mb() and not a bare WRITE_ONCE(): this store and the
	 * count read below are one half of a store-buffering pair whose
	 * other half is the submitter, which orders its increment with
	 * smp_mb__after_atomic() before re-reading the flag. Ordering only
	 * the producer leaves an execution in which both sides miss and the
	 * clock is gated with a request admitted but unaccounted for.
	 * wait_event_timeout() supplies no barrier of its own here: its
	 * fast-path condition runs before the waitqueue lock is taken.
	 */
	smp_store_mb(eh_dev->suspended, true);

	/*
	 * Wait for every admitted request to retire, not merely for the
	 * hardware ring to look empty.
	 *
	 * nr_request only ever counted the ring, so a request parked in the
	 * software FIFO, or one still inside its completion callback, was
	 * invisible here and had the clock pulled out from under it. The
	 * software FIFO stays unbounded at runtime -- that overflow capacity
	 * is the whole point of the device -- it simply has to be empty
	 * before the clock can go away.
	 */
	if (!eh_wait_for_drain(eh_dev, EH_SUSPEND_STALL_MS,
			       EH_SUSPEND_MAX_DRAIN_MS, true)) {
		pr_warn("block suspend (%d requests in flight)\n",
			atomic_read(&eh_dev->nr_inflight));
		/*
		 * Re-open admission and flush any plug cookies refused onto
		 * zcomp_eh->request_list while suspended was set.
		 */
		smp_store_mb(eh_dev->suspended, false);
		if (eh_dev->drain_cb)
			(*eh_dev->drain_cb)(eh_dev->drain_priv);
		return -EBUSY;
	}

	/* disable all interrupts */
	eh_write_register(eh_dev, EH_REG_INTRP_MASK_CMP, ~0UL);
	eh_write_register(eh_dev, EH_REG_INTRP_MASK_ERROR, ~0UL);
	eh_write_register(eh_dev, EH_REG_INTRP_MASK_DCMP, ~0UL);

	/* disable compression FIFO */
	data = eh_read_register(eh_dev, EH_REG_CDESC_CTRL);
	data &= ~(1UL << EH_CDESC_CTRL_COMPRESS_ENABLE_SHIFT);
	eh_write_register(eh_dev, EH_REG_CDESC_CTRL, data);

	/* disable EH clock */
	clk_disable_unprepare(eh_dev->clk);
	dev_dbg(dev, "EH suspended\n");

	return 0;
}

static int eh_resume(struct device *dev)
{
	struct eh_device *eh_dev = dev_get_drvdata(dev);
	int ret;

	/* re-enable EH clock */
	ret = clk_prepare_enable(eh_dev->clk);
	if (ret) {
		dev_err(dev, "failed to enable clock: %d\n", ret);
		return ret;
	}

	/* re-enable compression FIFO (keeps CMP and DCMP IRQs masked) */
	eh_compr_fifo_init(eh_dev);

	/* re-enable error interrupt */
	eh_write_register(eh_dev, EH_REG_INTRP_MASK_ERROR, 0);

	/*
	 * Admit requests again now that the ring is ready, then flush any
	 * cookies parked on the upper layer's plug list while suspended.
	 */
	smp_store_mb(eh_dev->suspended, false);
	if (eh_dev->drain_cb)
		(*eh_dev->drain_cb)(eh_dev->drain_priv);

	dev_dbg(dev, "EH resumed\n");
	return 0;
}

static const struct dev_pm_ops eh_pm_ops = {
	.suspend = eh_suspend,
	.resume = eh_resume,
};

static const struct of_device_id eh_of_match[] = {
	{ .compatible = "google,eh", },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, eh_of_match);

static struct platform_driver eh_of_driver = {
	.probe		= eh_of_probe,
	.remove		= eh_of_remove,
	.driver		= {
		.name	= "eh",
		.pm	= &eh_pm_ops,
		.of_match_table = of_match_ptr(eh_of_match),
	},
};

module_platform_driver(eh_of_driver);
#endif

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Petri Gynther <pgynther@google.com>");
MODULE_DESCRIPTION("Emerald Hill compression engine driver");
