// SPDX-License-Identifier: GPL-2.0-only
/*
 * Driver for BigWave/BigOcean video accelerator
 *
 * Copyright 2022 Google LLC.
 *
 * Author: Vinay Kalia <vinaykalia@google.com>
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/init.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/slab.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/platform_data/sscoredump.h>
#include <linux/soc/samsung/exynos-smc.h>
#include <linux/kthread.h>
#include <linux/arm-smccc.h>
#include <linux/compat.h>
#include <uapi/linux/sched/types.h>

#include "bigo_io.h"
#include "bigo_iommu.h"
#include "bigo_of.h"
#include "bigo_pm.h"
#include "bigo_priv.h"
#include "bigo_slc.h"
#include "bigo_debug.h"
#include "bigo_prioq.h"
#include "bigo_perf_stat.h"

#define BIGO_DEVCLASS_NAME "video_codec"

#define DEFAULT_WIDTH 3840
#define DEFAULT_HEIGHT 2160
#define DEFAULT_FPS 60
#define BIGO_SMC_ID 0xd
#define BIGO_MAX_INST_NUM 16

#if IS_ENABLED(CONFIG_SOC_ZUMA)
#define BIGO_HBD_BIT BIT(21)
#define BIGO_CHRDEV_NAME "bigwave"
#else
#define BIGO_HBD_BIT BIT(17)
#define BIGO_CHRDEV_NAME "bigocean"
#endif

#define BIGO_IDLE_TIMEOUT_MS 1000

#define SMC_DRM_GET_PADDING_SIZE        ((unsigned int)(0x8200211E))

enum misc_command {
     BIGO_GET_PADDING_SIZE,
     BIGO_CONFIG_AFBC,
};

static int bigo_worker_thread(void *data);

static struct sscd_platform_data bigo_sscd_platdata;

static void bigo_core_release(struct kref *ref)
{
	struct bigo_core *core = container_of(ref, struct bigo_core, refcount);

	put_device(core->dev);
	kfree(core);
}

static void bigo_coredump(struct bigo_core *core, const char *crash_info)
{
	struct sscd_platform_data *sscd_platdata = &bigo_sscd_platdata;
	struct sscd_segment seg;

	if (!core->sscd_dev || !sscd_platdata->sscd_report)
		return;

	memset(&seg, 0, sizeof(seg));
	seg.addr = (void *)core->base;
	seg.size = core->regs_size;
	seg.flags = 0;
	seg.paddr = (void *)core->paddr;
	seg.vaddr = (void *)core->base;

	sscd_platdata->sscd_report(core->sscd_dev, &seg, 1,
		SSCD_FLAGS_ELFARM64HDR, crash_info);
}

static inline int on_first_instance_open(struct bigo_core *core)
{
	int rc;

	core->worker_thread = kthread_run(bigo_worker_thread, (void*)core,
					"bigo_worker_thread");
	if (IS_ERR(core->worker_thread)) {
		rc = PTR_ERR(core->worker_thread);
		core->worker_thread = NULL;
		pr_err("failed to create worker thread rc = %d\n", rc);
		goto exit;
	}

	sched_set_fifo_low(core->worker_thread);

	rc = bigo_pt_client_enable(core);
	if (rc) {
		pr_info("failed to enable SLC");
		/*
		 * Leave core->worker_thread set; bigo_open() stops it after
		 * dropping core->lock, since stopping it here would deadlock
		 * against mark_instances_idle().
		 */
		goto exit;
	}
#if IS_ENABLED(CONFIG_PM)
	rc = pm_runtime_resume_and_get(core->dev);
	if (rc < 0) {
		pr_err("failed to resume: %d\n", rc);
		bigo_pt_client_disable(core);
		goto exit;
	}
#endif
	core->powered_on = true;

exit:
	return rc;
}

static inline void on_last_inst_close(struct bigo_core *core)
{
	if (!core->powered_on)
		return;
	core->powered_on = false;
#if IS_ENABLED(CONFIG_PM)
	if (pm_runtime_put_sync_suspend(core->dev))
		pr_warn("failed to suspend\n");
#endif
	bigo_pt_client_disable(core);
}

static inline int bigo_count_inst(struct bigo_core *core)
{
	int count = 0;
	struct list_head *pos;

	list_for_each(pos, &core->instances)
		count++;

	return count;
}

static int bigo_open(struct inode *inode, struct file *file)
{
	int rc = 0;
	struct bigo_core *core = container_of(inode->i_cdev, struct bigo_core, cdev);
	struct bigo_inst *inst;
	struct task_struct *worker_to_stop = NULL;

	inst = kzalloc(sizeof(*inst), GFP_KERNEL);
	if (!inst) {
		rc = -ENOMEM;
		pr_err("Failed to create instance\n");
		goto err;
	}
	INIT_LIST_HEAD(&inst->list);
	hash_init(inst->buffers);
	INIT_LIST_HEAD(&inst->job.list);
	kref_init(&inst->refcount);
	mutex_init(&inst->lock);
	mutex_init(&inst->job_lock);
	init_waitqueue_head(&inst->job_wait);
	file->private_data = inst;
	inst->width = DEFAULT_WIDTH;
	inst->height = DEFAULT_HEIGHT;
	inst->fps = DEFAULT_FPS;
	inst->bpp = 1;
	inst->core = core;
	inst->idle = true;
	inst->job.regs_size = core->regs_size;
	inst->job.regs = kzalloc(core->regs_size, GFP_KERNEL);
	if (!inst->job.regs) {
		rc = -ENOMEM;
		pr_err("Failed to alloc job regs\n");
		goto err_first_inst;
	}
	mutex_lock(&core->lock);
	if (core->removing) {
		rc = -ENODEV;
		mutex_unlock(&core->lock);
		goto err_inst_open;
	}
	if (bigo_count_inst(core) >= BIGO_MAX_INST_NUM) {
		rc = -ENOMEM;
		pr_err("Reaches max number of supported instances\n");
		mutex_unlock(&core->lock);
		goto err_inst_open;
	}
	if (list_empty(&core->instances)) {
		if (core->worker_stopping) {
			/*
			 * The previous worker is still exiting; do not start a
			 * second thread driving the same hardware.
			 */
			rc = -EAGAIN;
			pr_info("worker thread still stopping, retry open\n");
			mutex_unlock(&core->lock);
			goto err_inst_open;
		}
		rc = on_first_instance_open(core);
		if (rc) {
			/*
			 * on_first_instance_open() cannot stop the worker under
			 * core->lock.  worker_stopping covers the gap until the
			 * stop returns, so a concurrent bigo_open() does not start
			 * a second worker.
			 */
			worker_to_stop = core->worker_thread;
			core->worker_thread = NULL;
			if (worker_to_stop)
				core->worker_stopping = true;
			pr_err("failed to setup first instance");
			mutex_unlock(&core->lock);
			if (worker_to_stop) {
				kthread_stop(worker_to_stop);
				mutex_lock(&core->lock);
				core->worker_stopping = false;
				wake_up_all(&core->worker_stop_wq);
				mutex_unlock(&core->lock);
			}
			goto err_inst_open;
		}
	}
	kref_get(&core->refcount);
	list_add_tail(&inst->list, &core->instances);
	mutex_unlock(&core->lock);
	bigo_mark_qos_dirty(core);
	pr_debug("opened instance\n");
	return rc;

err_inst_open:
	kfree(inst->job.regs);
err_first_inst:
	kfree(inst);
err:
	return rc;
}

static void bigo_close(struct kref *ref)
{
	struct bigo_inst *inst = container_of(ref, struct bigo_inst, refcount);
	struct bigo_core *core = inst->core;

	bigo_unmap_all(inst);
	if (core) {
		if (!READ_ONCE(core->removing)) {
			bigo_mark_qos_dirty(core);
			bigo_update_qos(core);
		}
		kref_put(&core->refcount, bigo_core_release);
	}
	kfree(inst->job.regs);
	kfree(inst);
	pr_debug("closed instance\n");
}

static int bigo_release(struct inode *inode, struct file *file)
{
	struct bigo_inst *inst = file->private_data;
	struct bigo_core *core;
	struct task_struct *worker_to_stop = NULL;

	if (!inst || !inst->core)
		return -EINVAL;
	core = inst->core;

	mutex_lock(&core->lock);
	if (clear_job_from_prioq(core, inst))
		kref_put(&inst->refcount, bigo_close);
	list_del(&inst->list);
	if (list_empty(&core->instances)) {
		if (core->worker_thread) {
			/*
			 * Mark worker_stopping and keep worker_thread valid until
			 * the stop returns; the stop itself must run after the lock
			 * is dropped, or it deadlocks against mark_instances_idle().
			 */
			worker_to_stop = core->worker_thread;
			core->worker_stopping = true;
		} else if (!core->worker_stopping) {
			on_last_inst_close(core);
		}
	}
	mutex_unlock(&core->lock);

	if (worker_to_stop) {
		kthread_stop(worker_to_stop);
		mutex_lock(&core->lock);
		if (list_empty(&core->instances))
			on_last_inst_close(core);
		core->worker_thread = NULL;
		core->worker_stopping = false;
		wake_up_all(&core->worker_stop_wq);
		mutex_unlock(&core->lock);
	}

	kref_put(&inst->refcount, bigo_close);
	return 0;
}

static int bigo_run_job(struct bigo_core *core, struct bigo_job *job)
{
	long ret = 0;
	int rc = 0;
	u32 status = 0;
	u32 start_stat;
	u32 timeout_ms;
	bool trigger_ssr;
	struct bigo_inst *inst;

	inst = container_of(job, struct bigo_inst, job);
#ifdef CONFIG_DEBUG_FS
	timeout_ms = READ_ONCE(core->debugfs.timeout);
	trigger_ssr = READ_ONCE(core->debugfs.trigger_ssr);
#else
	timeout_ms = JOB_COMPLETE_TIMEOUT_MS;
	trigger_ssr = false;
#endif
	bigo_bypass_ssmt_pid(core, inst->is_decoder_usage);
	/*
	 * Arm frame_done before pushing registers and clear any stale enable or
	 * IRQ bits in the user register image so HW cannot race ahead.
	 */
	WRITE_ONCE(core->stat_with_irq, 0);
	reinit_completion(&core->frame_done);
	start_stat = (*(u32 *)(job->regs + BIGO_REG_STAT)) &
		     ~(BIGO_STAT_ENABLE | BIGO_STAT_IRQMASK);
	*(u32 *)(job->regs + BIGO_REG_STAT) = start_stat;
	bigo_push_regs(core, job->regs);
	bigo_core_enable(core, start_stat);
	ret = wait_for_completion_timeout(&core->frame_done,
					  msecs_to_jiffies(timeout_ms));
	if (!ret) {
		unsigned long flags;

		pr_err("timed out waiting for HW for %u ms\n", timeout_ms);
		pr_err("last rd addr: 0x%x, last_wr_addr: 0x%x\n",
			bigo_core_readl(core, BIGO_REG_LAST_RD_AXI_ADDR),
			bigo_core_readl(core, BIGO_REG_LAST_WR_AXI_ADDR));

		spin_lock_irqsave(&core->status_lock, flags);
		if (!(core->stat_with_irq & BIGO_STAT_IRQ))
			core->stat_with_irq = bigo_core_readl(core, BIGO_REG_STAT);
		spin_unlock_irqrestore(&core->status_lock, flags);

		bigo_core_disable(core);
		synchronize_irq(core->irq);
		rc = -ETIMEDOUT;
	} else {
		rc = 0;
	}

	status = bigo_check_status(core, rc != 0);
	if (likely(!rc && !(status & BIGO_STAT_ENABLE)))
		ret = 0;
	else
		ret = bigo_wait_disabled(core, BIGO_DISABLE_TIMEOUT_MS);
	if (rc || ret || trigger_ssr) {
		if (trigger_ssr)
			rc = -EFAULT;
		pr_err("timed out or failed to disable hw: %d, %ld, status: 0x%x\n",
				rc, ret, status);
		bigo_coredump(core, "bigo_timeout");
		bigo_ssmt_invalidate(core);
	}

	bigo_pull_regs(core, job->regs);
	*(u32 *)(job->regs + BIGO_REG_STAT) = status;
	if (!rc && ret)
		rc = -ETIMEDOUT;
	return rc;
}

inline void bigo_config_frmrate(struct bigo_inst *inst, __u32 frmrate)
{
	if (READ_ONCE(inst->fps) == frmrate)
		return;

	mutex_lock(&inst->core->lock);
	if (inst->fps != frmrate) {
		inst->fps = frmrate;
		bigo_mark_qos_dirty(inst->core);
	}
	mutex_unlock(&inst->core->lock);
}

inline void bigo_config_frmsize(struct bigo_inst *inst,
				struct bigo_ioc_frmsize *frmsize)
{
	if (READ_ONCE(inst->height) == frmsize->height &&
	    READ_ONCE(inst->width) == frmsize->width)
		return;

	mutex_lock(&inst->core->lock);
	if (inst->height != frmsize->height || inst->width != frmsize->width) {
		inst->height = frmsize->height;
		inst->width = frmsize->width;
		bigo_mark_qos_dirty(inst->core);
	}
	mutex_unlock(&inst->core->lock);
}

inline void bigo_config_secure(struct bigo_inst *inst, __u32 is_secure)
{
	WRITE_ONCE(inst->is_secure, !!is_secure);
}

inline void bigo_config_priority(struct bigo_inst *inst, __s32 priority)
{
	if (priority < 0 || priority >= BO_MAX_PRIO)
		return;
	WRITE_ONCE(inst->priority, priority);
}

inline void bigo_config_afbc(struct bigo_inst *inst)
{
	if (READ_ONCE(inst->afbc))
		return;

	mutex_lock(&inst->core->lock);
	if (!inst->afbc) {
		inst->afbc = true;
		bigo_mark_qos_dirty(inst->core);
	}
	mutex_unlock(&inst->core->lock);
}

static int copy_regs_from_user(struct bigo_core *core,
			struct bigo_ioc_regs *desc,
			void __user *user_desc,
			struct bigo_job *job)
{
	if (!core || !desc || !user_desc || !job)
		return -EINVAL;

	if (copy_from_user(desc, user_desc, sizeof(*desc)))
		return -EFAULT;

	if (desc->regs_size != core->regs_size) {
		pr_err("Reg size of userspace(%u) is different(%u)\n",
		(unsigned int)desc->regs_size, core->regs_size);
		return -EINVAL;
	}

	if (copy_from_user(job->regs, u64_to_user_ptr(desc->regs),
			   desc->regs_size))
		return -EFAULT;

	return 0;
}

static int copy_regs_to_user(struct bigo_ioc_regs *desc,
				struct bigo_job *job)
{
	if (!desc || !job)
		return -EINVAL;

	if (copy_to_user(u64_to_user_ptr(desc->regs), job->regs,
			 desc->regs_size))
		return -EFAULT;

	return 0;
}

static int bigo_ioctl_process(struct bigo_core *core, struct bigo_inst *inst,
			      void __user *user_desc)
{
	struct bigo_ioc_regs desc;
	struct bigo_job *job = &inst->job;
	bool dec_usage = true;
	long ret;
	u32 hbd;
	u32 bpp;
	int rc = 0;
	u64 perf_ts = bigo_perf_ts();

	/*
	 * inst->job and inst->job.regs are a single per-instance slot shared
	 * with the worker, so only one request may be in flight at a time.
	 */
	mutex_lock(&inst->job_lock);

	/*
	 * A request that timed out earlier may have left the worker still
	 * running this slot. Its completion has to arrive before the slot can
	 * be written again.
	 */
	if (smp_load_acquire(&inst->job_done_seq) /* pairs w/ store_release */
	    != inst->job_seq &&
	    !wait_event_timeout(inst->job_wait,
				smp_load_acquire(&inst->job_done_seq) /* pairs w/ store_release */
				== inst->job_seq,
				msecs_to_jiffies(JOB_COMPLETE_TIMEOUT_MS * 16))) {
		pr_err("previous job is still running\n");
		rc = -EBUSY;
		goto process_out;
	}

	if (copy_regs_from_user(core, &desc, user_desc, job)) {
		pr_err("Failed to copy regs from user\n");
		rc = -EFAULT;
		goto process_out;
	}

	hbd = (((u32 *)job->regs)[3]) & BIGO_HBD_BIT;
	bpp = hbd ? 2 : 1;
#if IS_ENABLED(CONFIG_SOC_ZUMA)
	dec_usage = !!(((uint8_t *)job->regs)[BIGO_REG_STAT] & BIGO_STAT_MODE);
#endif
	if (bpp != READ_ONCE(inst->bpp) ||
	    dec_usage != READ_ONCE(inst->is_decoder_usage)) {
		mutex_lock(&core->lock);
		inst->bpp = bpp;
		inst->is_decoder_usage = dec_usage;
		bigo_mark_qos_dirty(core);
		mutex_unlock(&core->lock);
	}
	/*
	 * The worker reports completion by sequence number, so a completion
	 * left behind by an earlier job cannot satisfy this request's wait.
	 */
	job->seq = ++inst->job_seq;
#if IS_ENABLED(CONFIG_GCHIPS_PERF_STAT)
	job->submit_ns = bigo_perf_ts();
#endif

	bigo_perf_cnt_inc(BIGO_CNT_KREF_OP);
	kref_get(&inst->refcount);
	if (enqueue_prioq(core, inst)) {
		pr_err("Failed enqueue frame\n");
		kref_put(&inst->refcount, bigo_close);
		/* Order any slot updates before publishing job_done_seq */
		smp_store_release(&inst->job_done_seq, job->seq);
		rc = -EFAULT;
		goto process_out;
	}

	ret = wait_event_timeout(inst->job_wait,
				 smp_load_acquire(&inst->job_done_seq) /* pairs w/ store_release */
				 == job->seq,
				 msecs_to_jiffies(JOB_COMPLETE_TIMEOUT_MS * 16));
	if (!ret) {
		pr_err("timed out waiting for HW: %d\n", rc);
		if (clear_job_from_prioq(core, inst)) {
			/*
			 * The worker never took the job, so it will never
			 * report it; account for it here.
			 */
			smp_store_release(&inst->job_done_seq, job->seq); /* pairs w/ load_acquire */
			kref_put(&inst->refcount, bigo_close);
		}
		rc = -ETIMEDOUT;
		goto process_out;
	}

	rc = job->status;
#if IS_ENABLED(CONFIG_GCHIPS_PERF_STAT)
	if (job->done_ns)
		bigo_perf_lat_add(BIGO_LAT_RETURN, job->done_ns);
#endif
	if (copy_regs_to_user(&desc, job)) {
		pr_err("Failed to copy regs to user\n");
		rc = -EFAULT;
	}
process_out:
	mutex_unlock(&inst->job_lock);
	bigo_perf_lat_add(BIGO_LAT_IOCTL_PROC, perf_ts);
	return rc;
}

static long bigo_unlocked_ioctl(struct file *file, unsigned int cmd,
				unsigned long arg)
{
	struct bigo_inst *inst = file->private_data;
	struct bigo_core *core;
	void __user *user_desc = (void __user *)arg;
	struct bigo_ioc_mapping mapping;
	struct bigo_ioc_frmsize frmsize;
	struct bigo_cache_info cinfo;
	int rc = 0;

	if (_IOC_TYPE(cmd) != BIGO_IOC_MAGIC) {
		pr_err("Bad IOCTL\n");
		return -EINVAL;
	}
	if (_IOC_NR(cmd) > BIGO_CMD_MAXNR) {
		pr_err("Bad IOCTL\n");
		return -EINVAL;
	}
	if (!inst || !inst->core) {
		pr_err("No instance or core\n");
		return -EINVAL;
	}
	core = inst->core;
	if (READ_ONCE(core->removing))
		return -ENODEV;

	switch (cmd) {
	case BIGO_IOCX_PROCESS:
		rc = bigo_ioctl_process(core, inst, user_desc);
		break;
	case BIGO_IOCX_MAP:
		if (copy_from_user(&mapping, user_desc, sizeof(mapping))) {
			pr_err("Failed to copy from user\n");
			rc = -EFAULT;
			break;
		}
		rc = bigo_map(core, inst, &mapping);
		if (rc)
			pr_err("Error mapping: %d\n", mapping.fd);
		else if (copy_to_user(user_desc, &mapping, sizeof(mapping))) {
			pr_err("Failed to copy to user\n");
			rc = -EFAULT;
		}
		break;
	case BIGO_IOCX_UNMAP:
		if (copy_from_user(&mapping, user_desc, sizeof(mapping))) {
			pr_err("Failed to copy from user\n");
			rc = -EFAULT;
			break;
		}
		rc = bigo_unmap(inst, &mapping);
		if (rc)
			pr_err("Error un-mapping: %d\n", mapping.fd);
		break;
	case BIGO_IOCX_DMA_SYNC: {
		struct bigo_buf_sync sync;
		if (copy_from_user(&sync, user_desc, sizeof(sync))) {
			pr_err("Failed to copy from user\n");
			rc = -EFAULT;
			break;
		}
		rc = bigo_dma_sync(&sync);
		if (rc)
			pr_err("Error dma sync: %d\n", sync.fd);
		break;
	}
	case BIGO_IOCX_CONFIG_FRMRATE: {
		u32 frmrate = (u32)arg;

		bigo_config_frmrate(inst, frmrate);
		break;
	}
	case BIGO_IOCX_CONFIG_FRMSIZE:
		if (copy_from_user(&frmsize, user_desc, sizeof(frmsize))) {
			pr_err("Failed to copy from user\n");
			rc = -EFAULT;
			break;
		}
		bigo_config_frmsize(inst, &frmsize);
		break;
	case BIGO_IOCX_GET_CACHE_INFO:
		bigo_get_cache_info(inst->core, &cinfo);
		if (copy_to_user(user_desc, &cinfo, sizeof(cinfo))) {
			pr_err("Failed to copy to user\n");
			rc = -EFAULT;
		}
		break;
	case BIGO_IOCX_CONFIG_SECURE: {
		u32 is_secure = (u32)arg;
		bigo_config_secure(inst, is_secure);
		break;
	}
	case BIGO_IOCX_CONFIG_PRIORITY: {
		s32 priority = (s32)arg;
		bigo_config_priority(inst, priority);
		break;
	}
	case BIGO_IOCX_MISC: {
		struct bigo_ioc_misc misc;
		if (copy_from_user(&misc, user_desc, sizeof(misc))) {
			pr_err("Failed to copy from user\n");
			rc = -EFAULT;
			break;
		}
		switch (misc.cmd) {
		case BIGO_GET_PADDING_SIZE: {
			struct arm_smccc_res res;
			uint64_t iova = (uint64_t)misc.data0;
			uint64_t offset = (uint64_t)misc.data1;

			if ((s64)misc.data2 <= 0 || misc.data2 > S32_MAX) {
				rc = -EINVAL;
				break;
			}

			arm_smccc_smc(SMC_DRM_GET_PADDING_SIZE, iova, offset,
				      (int32_t)misc.data2, 0, 0, 0, 0, &res);

			misc.ret = res.a0;
			misc.data0 = res.a1;
			break;
		}
		case BIGO_CONFIG_AFBC:
			bigo_config_afbc(inst);
			misc.ret = 0;
			break;
		default:
			rc = -EINVAL;
			break;
		}
		if (!rc && copy_to_user(user_desc, &misc, sizeof(misc))) {
			pr_err("Failed to copy to user\n");
			rc = -EFAULT;
		}
		break;
	}
	case BIGO_IOCX_ABORT:
		break;
	default:
		rc = -EINVAL;
		break;
	}

	return rc;
}

static long bigo_compat_ioctl(struct file *file, unsigned int cmd,
			      unsigned long arg)
{
	switch (cmd) {
	case BIGO_IOCX_CONFIG_FRMRATE:
	case BIGO_IOCX_CONFIG_SECURE:
	case BIGO_IOCX_CONFIG_PRIORITY:
	case BIGO_IOCX_ABORT:
		break;
	default:
		arg = (unsigned long)compat_ptr(arg);
		break;
	}
	return bigo_unlocked_ioctl(file, cmd, arg);
}

static irqreturn_t bigo_isr(int irq, void *arg)
{
	struct bigo_core *core = (struct bigo_core *)arg;
	u32 bigo_stat;

	spin_lock(&core->status_lock);
	bigo_stat = bigo_core_readl(core, BIGO_REG_STAT);
	if (!(bigo_stat & BIGO_STAT_IRQ)) {
		spin_unlock(&core->status_lock);
		return IRQ_NONE;
	}

	core->stat_with_irq = bigo_stat;
#if IS_ENABLED(CONFIG_SOC_ZUMA)
	bigo_stat &= ~BIGO_STAT_MODE;
	bigo_stat &= ~BIGO_STAT_CODING_MODE;
#endif
	bigo_stat &= ~BIGO_STAT_IRQMASK;
	bigo_core_writel(core, BIGO_REG_STAT, bigo_stat);
	spin_unlock(&core->status_lock);

	complete(&core->frame_done);
	return IRQ_HANDLED;
}

#if IS_ENABLED(CONFIG_PM)
static const struct dev_pm_ops bigo_pm_ops = {
	SET_RUNTIME_PM_OPS(bigo_runtime_suspend, bigo_runtime_resume, NULL)
};
#endif

static const struct file_operations bigo_fops = {
	.owner = THIS_MODULE,
	.open = bigo_open,
	.release = bigo_release,
	.unlocked_ioctl = bigo_unlocked_ioctl,
	.compat_ioctl = bigo_compat_ioctl,
};

static int init_chardev(struct bigo_core *core)
{
	int rc;

	cdev_init(&core->cdev, &bigo_fops);
	core->cdev.owner = THIS_MODULE;
	rc = alloc_chrdev_region(&core->devno, 0, 1, BIGO_CHRDEV_NAME);
	if (rc < 0) {
		pr_err("Failed to alloc chrdev region\n");
		goto err;
	}
	rc = cdev_add(&core->cdev, core->devno, 1);
	if (rc) {
		pr_err("Failed to register chrdev\n");
		goto err_cdev_add;
	}

	core->_class = class_create(BIGO_DEVCLASS_NAME);
	if (IS_ERR(core->_class)) {
		rc = PTR_ERR(core->_class);
		goto err_class_create;
	}

	core->svc_dev = device_create(core->_class, NULL, core->cdev.dev, core,
				      BIGO_CHRDEV_NAME);
	if (IS_ERR(core->svc_dev)) {
		pr_err("device_create err\n");
		rc = PTR_ERR(core->svc_dev);
		goto err_device_create;
	}
	return rc;

err_device_create:
	class_destroy(core->_class);
err_class_create:
	cdev_del(&core->cdev);
err_cdev_add:
	unregister_chrdev_region(core->devno, 1);
err:
	return rc;
}

static void deinit_chardev(struct bigo_core *core)
{
	if (!core)
		return;

	device_destroy(core->_class, core->devno);
	class_destroy(core->_class);
	cdev_del(&core->cdev);
	unregister_chrdev_region(core->devno, 1);
}

static inline void mark_instances_idle(struct bigo_core *core)
{
	struct bigo_inst *curr_inst;
	mutex_lock(&core->lock);
	list_for_each_entry(curr_inst, &core->instances, list)
		curr_inst->idle = true;
	mutex_unlock(&core->lock);
}

static int bigo_worker_thread(void *data)
{
	struct bigo_core *core = (struct bigo_core *)data;
	struct bigo_inst *inst;
	struct bigo_job *job = NULL;
	bool should_stop;
	int rc;

	if (!core)
		return -ENOMEM;

	while(1) {
		rc = wait_event_timeout(core->worker,
			dequeue_prioq(core, &job, &should_stop),
			msecs_to_jiffies(BIGO_IDLE_TIMEOUT_MS));
		if (!rc && !should_stop) {
			/* Mark all instances as IDLE since none of these
			 * instances queued a job for BIGO_IDLE_TIMEOUT_MS
			 */
			mark_instances_idle(core);
			bigo_clocks_off(core);
			pr_debug("bigocean entered idle state\n");
			wait_event(core->worker,
				dequeue_prioq(core, &job, &should_stop));
			pr_debug("bigocean resumed to work\n");
		}
		if (should_stop) {
			pr_debug("worker thread received stop signal, exit\n");
			return 0;
		}
		if (!job)
			continue;

		inst = container_of(job, struct bigo_inst, job);
		bool is_secure = READ_ONCE(inst->is_secure);

		if (READ_ONCE(inst->idle)) {
			mutex_lock(&core->lock);
			if (inst->idle) {
				inst->idle = false;
				bigo_mark_qos_dirty(core);
			}
			mutex_unlock(&core->lock);
		}

		bigo_update_qos(core);
		if (is_secure) {
			bigo_ssmt_invalidate(core);
			rc = exynos_smc(SMC_PROTECTION_SET, 0, BIGO_SMC_ID,
					SMC_PROTECTION_ENABLE);
			if (rc) {
				pr_err("failed to enable SMC_PROTECTION_SET: %d\n", rc);
				goto done;
			}
		}

		u64 hw_ts;

#if IS_ENABLED(CONFIG_GCHIPS_PERF_STAT)
		if (job->submit_ns)
			bigo_perf_lat_add(BIGO_LAT_DISPATCH, job->submit_ns);
#endif
		hw_ts = bigo_perf_ts();
		rc = bigo_run_job(core, job);
		bigo_perf_lat_add(BIGO_LAT_HW_RUN, hw_ts);

		if (is_secure) {
			bigo_ssmt_invalidate(core);
			if (exynos_smc(SMC_PROTECTION_SET, 0, BIGO_SMC_ID,
					SMC_PROTECTION_DISABLE))
				pr_err("failed to disable SMC_PROTECTION_SET: %d\n", rc);
		}

	done:
		job->status = rc;
#if IS_ENABLED(CONFIG_GCHIPS_PERF_STAT)
		job->done_ns = bigo_perf_ts();
#endif
		/* Order job->status and job->regs stores before job_done_seq */
		smp_store_release(&inst->job_done_seq, job->seq);
		wake_up(&inst->job_wait);
		bigo_perf_cnt_inc(BIGO_CNT_KREF_OP);
		kref_put(&inst->refcount, bigo_close);
	}
	return 0;
}
#if IS_ENABLED(CONFIG_EXYNOS_ITMON)
static int bigo_itmon_notifier(struct notifier_block *nb, unsigned long action,
				void *nb_data)
{
	struct bigo_core *core;
	struct itmon_notifier *itmon_info = nb_data;
	int is_bo_itmon = 0;
	int ret = NOTIFY_OK;

	core = container_of(nb, struct bigo_core, itmon_nb);

	if (unlikely(!core) || IS_ERR_OR_NULL(itmon_info))
		return ret;

	if ((itmon_info->port && !strncmp("BW", itmon_info->port, 2))
		|| (itmon_info->client && !strncmp("BW", itmon_info->client, 2))
		|| (itmon_info->dest && !strncmp("BW", itmon_info->dest, 2))) {
		is_bo_itmon = 1;
	}

	if (!is_bo_itmon)
		return ret;

	dev_err(core->dev, "port %s client %s dest %s\n", itmon_info->port,
				itmon_info->client, itmon_info->dest);
	ret = NOTIFY_BAD;

	BUG();

	return ret;
}
#endif

static int bigo_probe(struct platform_device *pdev)
{
	int rc = 0;
	int i;
	struct bigo_core *core;

	core = kzalloc_obj(*core);
	if (!core)
		return -ENOMEM;

	kref_init(&core->refcount);
	mutex_init(&core->lock);
	spin_lock_init(&core->prioq.lock);
	INIT_LIST_HEAD(&core->instances);
	INIT_LIST_HEAD(&core->pm.opps);
	INIT_LIST_HEAD(&core->pm.bw);
	for (i = 0; i < BO_MAX_PRIO; ++i)
		INIT_LIST_HEAD(&core->prioq.queue[i]);
	spin_lock_init(&core->status_lock);
	init_completion(&core->frame_done);
	init_waitqueue_head(&core->worker);
	init_waitqueue_head(&core->worker_stop_wq);
	core->dev = get_device(&pdev->dev);
	platform_set_drvdata(pdev, core);

	rc = bigo_of_dt_parse(core);
	if (rc) {
		pr_err("Failed to parse DT node\n");
		goto err_dt_parse;
	}

	rc = bigo_init_io(core, bigo_isr);
	if (rc < 0) {
		pr_err("failed to request irq\n");
		goto err_io;
	}

	/* TODO(vinaykalia@): Move pm_runtime_enable call somewhere else? */
	pm_runtime_enable(&pdev->dev);

	rc = bigo_pt_client_register(pdev->dev.of_node, core);
	if (rc == -EPROBE_DEFER) {
		pr_warn("pt_client returns -EPROBE_DEFER, try again later\n");
		goto err_pt_client;
	}
	rc = 0;

	core->sscd_dev = platform_device_alloc(BIGO_CHRDEV_NAME, -1);
	if (core->sscd_dev) {
		core->sscd_dev->dev.platform_data = &bigo_sscd_platdata;
		if (device_set_driver_override(&core->sscd_dev->dev, SSCD_NAME))
			pr_warn("Failed to set driver override\n");
		if (platform_device_add(core->sscd_dev)) {
			pr_warn("Failed to register bigo_sscd_dev\n");
			platform_device_put(core->sscd_dev);
			core->sscd_dev = NULL;
		}
	}

	bigo_init_debugfs(core);

#if IS_ENABLED(CONFIG_EXYNOS_ITMON)
	core->itmon_nb.notifier_call = bigo_itmon_notifier;
	core->itmon_registered = !itmon_notifier_chain_register(&core->itmon_nb);
#endif

	rc = init_chardev(core);
	if (rc) {
		pr_err("Failed to initialize chardev for bigocean: %d\n", rc);
		goto err_init_chardev;
	}

#if IS_ENABLED(CONFIG_GCHIPS_PERF_STAT)
	if (device_create_file(&pdev->dev, &bigo_dev_attr_perf_stat))
		pr_warn("Failed to create bigo perf_stat sysfs attribute\n");
#endif

	return 0;

err_init_chardev:
#if IS_ENABLED(CONFIG_EXYNOS_ITMON)
	if (core->itmon_registered)
		itmon_notifier_chain_unregister(&core->itmon_nb);
#endif
	bigo_uninit_debugfs(core);
	if (core->sscd_dev)
		platform_device_unregister(core->sscd_dev);
	bigo_pt_client_unregister(core);
err_pt_client:
	bigo_pm_exit(core);
	pm_runtime_disable(&pdev->dev);
	devm_free_irq(&pdev->dev, core->irq, core);
err_io:
	bigo_of_dt_release(core);
err_dt_parse:
	platform_set_drvdata(pdev, NULL);
	kref_put(&core->refcount, bigo_core_release);
	return rc;
}

static void bigo_remove(struct platform_device *pdev)
{
	struct bigo_core *core = (struct bigo_core *)platform_get_drvdata(pdev);
	struct task_struct *worker_to_stop = NULL;

	/*
	 * Unpublish first: bigo_open() starts a worker when the instance list
	 * is empty, and a worker created after the stop below would outlive
	 * the active driver lifetime.
	 */
	deinit_chardev(core);
#if IS_ENABLED(CONFIG_GCHIPS_PERF_STAT)
	device_remove_file(&pdev->dev, &bigo_dev_attr_perf_stat);
#endif

#if IS_ENABLED(CONFIG_EXYNOS_ITMON)
	if (core->itmon_registered)
		itmon_notifier_chain_unregister(&core->itmon_nb);
#endif

	/*
	 * worker_thread is kept set while a stop is in flight, and
	 * kthread_stop() is not idempotent, so wait for that stop before
	 * touching the pointer.
	 */
	mutex_lock(&core->lock);
	WRITE_ONCE(core->removing, true);
	while (READ_ONCE(core->worker_stopping)) {
		mutex_unlock(&core->lock);
		wait_event(core->worker_stop_wq,
			   !READ_ONCE(core->worker_stopping));
		mutex_lock(&core->lock);
	}
	worker_to_stop = core->worker_thread;
	core->worker_thread = NULL;
	/*
	 * Keep the spawn path shut: an open already past the cdev lookup can
	 * still reach on_first_instance_open() after deinit_chardev().
	 */
	core->worker_stopping = true;
	mutex_unlock(&core->lock);

	if (worker_to_stop)
		kthread_stop(worker_to_stop);

	mutex_lock(&core->lock);
	on_last_inst_close(core);
	mutex_unlock(&core->lock);

	devm_free_irq(&pdev->dev, core->irq, core);
	bigo_uninit_debugfs(core);
	if (core->sscd_dev)
		platform_device_unregister(core->sscd_dev);
	bigo_pt_client_unregister(core);
	bigo_pm_exit(core);
	pm_runtime_disable(&pdev->dev);
	bigo_of_dt_release(core);
	platform_set_drvdata(pdev, NULL);
	kref_put(&core->refcount, bigo_core_release);
}

static const struct of_device_id bigo_dt_match[] = {
	{ .compatible = "google,bigwave"},
	{ .compatible = "google,bigocean"},
	{}
};
MODULE_DEVICE_TABLE(of, bigo_dt_match);

static struct platform_driver bigo_driver = {
	.probe = bigo_probe,
	.remove = bigo_remove,
	.driver = {
		.name = BIGO_CHRDEV_NAME,
		.owner = THIS_MODULE,
		.of_match_table = bigo_dt_match,
#if IS_ENABLED(CONFIG_PM)
		.pm = &bigo_pm_ops,
#endif
	},
};

static int __init bigo_init(void)
{
	int rc;

	rc = bigo_bufinfo_cache_init();
	if (rc)
		return rc;

	rc = platform_driver_register(&bigo_driver);
	if (rc)
		bigo_bufinfo_cache_exit();

	return rc;
}

static void __exit bigo_exit(void)
{
	platform_driver_unregister(&bigo_driver);
	bigo_bufinfo_cache_exit();
}

module_init(bigo_init);
module_exit(bigo_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Vinay Kalia <vinaykalia@google.com>");
MODULE_DESCRIPTION("BigWave driver");
MODULE_IMPORT_NS("DMA_BUF");
