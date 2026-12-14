/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright 2020 Google LLC.
 *
 * Author: Vinay Kalia <vinaykalia@google.com>
 */

#ifndef _BIGO_PRIV_H_
#define _BIGO_PRIV_H_

#include <linux/atomic.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/hashtable.h>
#include <linux/kref.h>
#include <linux/platform_device.h>
#include <linux/wait.h>
#include <soc/google/bts.h>
#include <soc/google/exynos_pm_qos.h>

#if IS_ENABLED(CONFIG_EXYNOS_ITMON)
#include <soc/google/exynos-itmon.h>
#endif

#include "uapi/linux/bigo.h"

#if IS_ENABLED(CONFIG_SLC_PARTITION_MANAGER)
#include <soc/google/pt.h>
#endif

#define BO_MAX_PRIO 2

struct bufinfo {
	struct hlist_node hnode;
	struct dma_buf *dmabuf;
	struct sg_table *sgt;
	struct dma_buf_attachment *attachment;
	int fd;
	dma_addr_t iova;
};

struct bigo_opp {
	struct list_head list;
	u32 freq_khz;
	u32 load_pps;
};

struct bigo_bw {
	struct list_head list;
	u32 load_pps;
	u32 rd_bw;
	u32 wr_bw;
	u32 pk_bw;
	u32 rd_bw_afbc;
	u32 wr_bw_afbc;
	u32 pk_bw_afbc;
	u32 rd_bw_enc;
	u32 wr_bw_enc;
	u32 pk_bw_enc;
};

struct power_manager {
	int bwindex;
	struct exynos_pm_qos_request qos_bigo;
	struct exynos_pm_qos_request qos_req_mif;
	struct list_head opps;
	struct list_head bw;
	u32 max_load;
	struct bts_bw cur_bw;
	u32 cur_freq;
	bool cur_mif_active;
	bool pm_applied;
};

struct slc_manager {
#if IS_ENABLED(CONFIG_SLC_PARTITION_MANAGER)
	struct pt_handle *pt_hnd;
	ptid_t pid;
	ptid_t programmed_pid;
	s8 programmed_mode;
	bool alloc_programmed;
#endif
	void __iomem *ssmt_pid_base;
	size_t size;
};

struct bigo_job {
	struct list_head list;
	void *regs;
	size_t regs_size;
	int status;
	/* sequence number assigned by the submitting BIGO_IOCX_PROCESS */
	u32 seq;
	u8 prio;
#if IS_ENABLED(CONFIG_GCHIPS_PERF_STAT)
	u64 submit_ns;
	u64 done_ns;
#endif
};

struct bigo_debugfs {
	struct dentry *root;
	u32 set_freq;
	u32 trigger_ssr;
	u32 timeout;
};

struct bigo_prio_array {
	spinlock_t lock;
	unsigned long bitmap;
	struct list_head queue[BO_MAX_PRIO];
};

struct bigo_core {
	struct class *_class;
	struct cdev cdev;
	struct device *svc_dev;
	struct device *dev;
	struct platform_device *sscd_dev;
	dev_t devno;
	struct kref refcount;
	/* mutex protecting this data structure */
	struct mutex lock;
	void __iomem *base;
	int irq;
	struct completion frame_done;
	struct list_head instances;
	u32 stat_with_irq;
	struct power_manager pm;
	struct slc_manager slc;
	unsigned int regs_size;
	phys_addr_t paddr;
	struct bigo_debugfs debugfs;
	spinlock_t status_lock;
	struct task_struct *worker_thread;
	bool powered_on;
	bool removing;
#if IS_ENABLED(CONFIG_EXYNOS_ITMON)
	bool itmon_registered;
#endif
	/*
	 * Set while worker_thread is being stopped: the pointer stays valid
	 * until kthread_stop() returns, so bigo_open() must consult this flag
	 * rather than the pointer alone.
	 */
	bool worker_stopping;
	/*
	 * Signalled when worker_stopping is cleared.  bigo_remove() waits on
	 * it so that it cannot free core underneath an in-flight stop.
	 */
	wait_queue_head_t worker_stop_wq;
	wait_queue_head_t worker;
	struct bigo_prio_array prioq;
	atomic_t qos_dirty;
#if IS_ENABLED(CONFIG_EXYNOS_ITMON)
	struct notifier_block itmon_nb;
#endif
	u32 ip_ver;
};

struct bigo_inst {
	struct list_head list;
	DECLARE_HASHTABLE(buffers, 5);
	/* mutex protecting this data structure */
	struct mutex lock;
	struct kref refcount;
	struct bigo_core *core;
	u32 height;
	u32 width;
	u32 fps;
	u32 is_secure;
	int priority;
	/* BIGO_IOCX_PROCESS handshake. job_seq is bumped by the submitting
	 * ioctl and job_done_seq is set by the worker to the sequence of the
	 * job it finished, so the two are equal when nothing is outstanding.
	 */
	struct mutex job_lock;
	wait_queue_head_t job_wait;
	u32 job_seq;
	u32 job_done_seq;
	struct bigo_job job;
	/* bytes per pixel */
	u32 bpp;
	bool idle;
        bool is_decoder_usage;
        bool afbc;
};

#endif //_BIGO_PRIV_H_
