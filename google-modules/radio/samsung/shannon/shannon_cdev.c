// SPDX-License-Identifier: GPL-2.0
/*
 * Character devices (/dev/umts_*, /dev/oem_ipc*, /dev/multipdp, /dev/umts_toe0)
 * and streaming zero-skb log dump support for Shannon S5123/S5300.
 */

#include <linux/fs.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "shannon.h"

void shannon_cdev_deliver_skb(struct shannon_cdev *sc, struct sk_buff *skb)
{
	if (!(sc->attrs & IO_ATTR_NO_CHECK_MAXQ) &&
	    skb_queue_len(&sc->rx_q) >= SHANNON_MAX_CDEV_RXQ) {
		dev_kfree_skb_any(skb);
		return;
	}

	skb_queue_tail(&sc->rx_q, skb);
	wake_up_interruptible(&sc->wq);
}

void shannon_cdevs_wake_all(struct shannon_modem *mdm)
{
	unsigned int i;

	for (i = 0; i < mdm->num_cdevs; i++) {
		if (mdm->cdevs[i])
			wake_up_interruptible(&mdm->cdevs[i]->wq);
	}
}

static void shannon_cdev_purge_queues(struct shannon_cdev *sc)
{
	/* Pairs with smp_store_release() in shannon_ipc_reassemble(). */
	struct sk_buff_head *fqs = smp_load_acquire(&sc->frag_q);
	unsigned int j;

	skb_queue_purge(&sc->rx_q);
	if (fqs) {
		for (j = 0; j < SHANNON_SIT_MAX_FRAG_IDS; j++)
			skb_queue_purge(&fqs[j]);
	}
}

void shannon_cdevs_purge_all(struct shannon_modem *mdm)
{
	unsigned int i;

	for (i = 0; i < mdm->num_cdevs; i++) {
		struct shannon_cdev *sc = mdm->cdevs[i];

		if (!sc)
			continue;
		shannon_cdev_purge_queues(sc);
		mutex_lock(&sc->read_lock);
		sc->dump.active = false;
		sc->dump.pos = 0;
		mutex_unlock(&sc->read_lock);
	}
}

static int shannon_cdev_open(struct inode *inode, struct file *filp)
{
	struct shannon_cdev *sc = container_of(inode->i_cdev,
					       struct shannon_cdev, cdev);

	filp->private_data = sc;
	atomic_inc(&sc->opened);
	return 0;
}

static int shannon_cdev_release(struct inode *inode, struct file *filp)
{
	struct shannon_cdev *sc = filp->private_data;

	if (atomic_dec_and_test(&sc->opened) ||
	    (sc->io_type == IODEV_BOOTDUMP && !strncmp(current->comm, "cbd", 3))) {
		shannon_cdev_purge_queues(sc);
		mutex_lock(&sc->read_lock);
		sc->dump.active = false;
		sc->dump.pos = 0;
		mutex_unlock(&sc->read_lock);
	}

	return 0;
}

static __poll_t shannon_cdev_poll(struct file *filp, poll_table *wait)
{
	struct shannon_cdev *sc = filp->private_data;
	struct shannon_modem *mdm = sc->mdm;
	enum modem_state st;

	if (skb_queue_empty(&sc->rx_q) && !READ_ONCE(sc->dump.active))
		poll_wait(filp, &sc->wq, wait);

	if (READ_ONCE(sc->dump.active))
		return EPOLLIN | EPOLLRDNORM;

	st = READ_ONCE(mdm->state);
	switch (st) {
	case STATE_BOOTING:
	case STATE_ONLINE:
		if (!skb_queue_empty(&sc->rx_q))
			return EPOLLIN | EPOLLRDNORM;
		break;

	case STATE_CRASH_EXIT:
	case STATE_CRASH_RESET:
	case STATE_NV_REBUILDING:
	case STATE_CRASH_WATCHDOG:
		if (sc->io_type == IODEV_BOOTDUMP) {
			if (!skb_queue_empty(&sc->rx_q))
				return EPOLLIN | EPOLLRDNORM;
			return EPOLLHUP;
		}
		if (sc->format == IPC_FMT)
			return EPOLLHUP;
		break;

	case STATE_RESET:
		if (sc->attrs & IO_ATTR_STATE_RESET_NOTI)
			return EPOLLHUP;
		break;

	default:
		break;
	}

	return 0;
}

static bool shannon_cdev_read_ready(struct shannon_cdev *sc)
{
	enum modem_state st;

	if (!skb_queue_empty(&sc->rx_q) || READ_ONCE(sc->dump.active))
		return true;

	st = READ_ONCE(sc->mdm->state);
	return st != STATE_ONLINE && st != STATE_BOOTING;
}

static ssize_t shannon_cdev_read(struct file *filp, char __user *buf,
				 size_t count, loff_t *fpos)
{
	struct shannon_cdev *sc = filp->private_data;
	struct sk_buff *skb;
	size_t copied;

	if (!count)
		return 0;

	/* Streaming zero-allocation path for IOCTL_GET_LOG_DUMP. */
	if (sc->io_type == IODEV_BOOTDUMP && READ_ONCE(sc->dump.active)) {
		mutex_lock(&sc->read_lock);
		if (sc->dump.active && sc->dump.pos < sc->dump.size) {
			u32 rem = sc->dump.size - sc->dump.pos;
			size_t n = min_t(size_t, count, rem);

			if (copy_to_user(buf, sc->dump.base + sc->dump.pos, n)) {
				mutex_unlock(&sc->read_lock);
				return -EFAULT;
			}
			sc->dump.pos += (u32)n;
			if (sc->dump.pos >= sc->dump.size)
				WRITE_ONCE(sc->dump.active, false);
			mutex_unlock(&sc->read_lock);
			return (ssize_t)n;
		}
		WRITE_ONCE(sc->dump.active, false);
		mutex_unlock(&sc->read_lock);
	}

	if (skb_queue_empty(&sc->rx_q)) {
		if (filp->f_flags & O_NONBLOCK)
			return -EAGAIN;

		if (wait_event_interruptible(sc->wq, shannon_cdev_read_ready(sc)))
			return -ERESTARTSYS;
	}

	skb = skb_dequeue(&sc->rx_q);
	if (!skb)
		return 0;

	copied = min_t(size_t, count, skb->len);
	if (copy_to_user(buf, skb->data, copied)) {
		dev_kfree_skb_any(skb);
		return -EFAULT;
	}

	if (skb->len > copied) {
		skb_pull(skb, (unsigned int)copied);
		skb_queue_head(&sc->rx_q, skb);
	} else {
		dev_consume_skb_any(skb);
	}

	return (ssize_t)copied;
}

static ssize_t shannon_cdev_write(struct file *filp, const char __user *buf,
				  size_t count, loff_t *fpos)
{
	struct shannon_cdev *sc = filp->private_data;

	return shannon_ipc_write_user(sc, buf, count,
				      sc->io_type == IODEV_BOOTDUMP);
}

static int shannon_ioctl_log_dump(struct shannon_cdev *sc, unsigned long arg)
{
	struct shannon_modem *mdm = sc->mdm;
	struct cp_log_dump req;
	const u8 *base = NULL;
	u32 size = 0;

	if (copy_from_user(&req, (const void __user *)arg, sizeof(req)))
		return -EFAULT;

	req.name[sizeof(req.name) - 1] = '\0';

	switch (req.idx) {
	case LOG_IDX_SHMEM:
		base = mdm->shm[SHMEM_IPC].vbase;
		size = mdm->shm[SHMEM_IPC].size;
		break;
	case LOG_IDX_DATABUF_DL:
		base = mdm->shm[SHMEM_PKTPROC].vbase;
		size = mdm->shm[SHMEM_PKTPROC].size;
		break;
	case LOG_IDX_DATABUF_UL:
		base = mdm->shm[SHMEM_PKTPROC_UL].vbase;
		size = mdm->shm[SHMEM_PKTPROC_UL].size;
		break;
	default:
		return -EINVAL;
	}

	if (!base || !size)
		return -EINVAL;

	req.size = size;
	if (copy_to_user((void __user *)arg, &req, sizeof(req)))
		return -EFAULT;

	mutex_lock(&sc->read_lock);
	sc->dump.base = base;
	sc->dump.size = size;
	sc->dump.pos = 0;
	WRITE_ONCE(sc->dump.active, true);
	mutex_unlock(&sc->read_lock);
	wake_up_interruptible(&sc->wq);

	dev_info(mdm->dev, "armed streaming log dump %s (%u bytes)\n",
		 req.name, size);
	return 0;
}

static int shannon_ioctl_common(struct shannon_cdev *sc, unsigned int cmd,
				unsigned long arg)
{
	struct shannon_modem *mdm = sc->mdm;

	switch (cmd) {
	case IOCTL_GET_CP_STATUS: {
		enum modem_state st = READ_ONCE(mdm->state);

		if (st == STATE_NV_REBUILDING)
			shannon_set_state(mdm, STATE_ONLINE);
		else if (st == STATE_RESET)
			st = STATE_OFFLINE;
		return st;
	}

	case IOCTL_TRIGGER_CP_CRASH: {
		char reason[CP_CRASH_INFO_SIZE] = "RIL requested CP crash";

		if (arg) {
			if (copy_from_user(reason, (const void __user *)arg,
					   sizeof(reason) - 1))
				strscpy(reason, "RIL requested CP crash",
					sizeof(reason));
			else
				reason[sizeof(reason) - 1] = '\0';
		}
		return shannon_trigger_cp_crash(mdm,
						CRASH_REASON_RIL_TRIGGER_CP_CRASH,
						reason);
	}

	case IOCTL_GET_OPENED_STATUS: {
		int val = atomic_read(&sc->opened);

		if (copy_to_user((void __user *)arg, &val, sizeof(val)))
			return -EFAULT;
		return 0;
	}

	case IOCTL_GET_SRINFO: {
		struct shmem_srinfo __user *u = (struct shmem_srinfo __user *)arg;
		unsigned int count, size;

		if (copy_from_user(&count, &u->size, sizeof(count)))
			return -EFAULT;
		size = min(count, mdm->srinfo_size);
		if (copy_to_user(&u->size, &size, sizeof(size)) ||
		    copy_to_user(u->buf, mdm->ipc_base + mdm->srinfo_offset, size))
			return -EFAULT;
		return 0;
	}

	case IOCTL_SET_SRINFO: {
		struct shmem_srinfo __user *u = (struct shmem_srinfo __user *)arg;
		unsigned int count, size;

		if (copy_from_user(&count, &u->size, sizeof(count)))
			return -EFAULT;
		size = min(count, mdm->srinfo_size);
		if (copy_from_user(mdm->ipc_base + mdm->srinfo_offset, u->buf, size))
			return -EFAULT;
		return 0;
	}

	case IOCTL_GET_CP_BOOTLOG: {
		u8 *base = mdm->ipc_base + SHM_BOOTLOG_OFFSET;
		u32 len = readl(base);
		char str[SHM_BOOTLOG_SIZE];

		if (!len || len > SHM_BOOTLOG_SIZE - SHM_BOOTLOG_HDR_SIZE)
			return -EINVAL;
		memcpy(str, base + SHM_BOOTLOG_HDR_SIZE, len);
		str[len] = '\0';
		dev_info(mdm->dev, "CP bootlog[%u]: %s\n", len, str);
		return 0;
	}

	case IOCTL_CLR_CP_BOOTLOG:
		memset(mdm->ipc_base + SHM_BOOTLOG_OFFSET, 0, SHM_BOOTLOG_SIZE);
		return 0;

	default:
		return -ENOIOCTLCMD;
	}
}

static long shannon_ipc_ioctl(struct file *filp, unsigned int cmd,
			      unsigned long arg)
{
	struct shannon_cdev *sc = filp->private_data;
	int ret = shannon_ioctl_common(sc, cmd, arg);

	return ret == -ENOIOCTLCMD ? -EINVAL : ret;
}

static long shannon_bootdump_ioctl(struct file *filp, unsigned int cmd,
				   unsigned long arg)
{
	struct shannon_cdev *sc = filp->private_data;
	struct shannon_modem *mdm = sc->mdm;
	struct boot_mode mode;
	int ret;

	ret = shannon_ioctl_common(sc, cmd, arg);
	if (ret != -ENOIOCTLCMD)
		return ret;

	switch (cmd) {
	case IOCTL_POWER_ON:
		if (mdm->offset_boot_ind)
			dev_info(mdm->dev, "cp boot indicator: 0x%08x\n",
				 readl(mdm->ipc_base + mdm->offset_boot_ind));
		return shannon_power_on(mdm);

	case IOCTL_POWER_OFF:
		return shannon_power_off(mdm);

	case IOCTL_POWER_RESET:
		if (mdm->offset_boot_ind)
			dev_info(mdm->dev, "cp boot indicator: 0x%08x\n",
				 readl(mdm->ipc_base + mdm->offset_boot_ind));
		if (copy_from_user(&mode, (const void __user *)arg, sizeof(mode)))
			return -EFAULT;
		switch (mode.idx) {
		case CP_BOOT_MODE_NORMAL:
			return shannon_power_reset(mdm);
		case CP_BOOT_MODE_DUMP:
			return shannon_power_reset_dump(mdm, false);
		case CP_BOOT_MODE_SILENT:
			return shannon_power_reset_dump(mdm, true);
		default:
			return -EINVAL;
		}

	case IOCTL_SILENT_RESET:
		return shannon_silent_reset(mdm);

	case IOCTL_LOAD_CP_IMAGE:
		return shannon_spi_load_image(mdm, arg);

	case IOCTL_START_CP_BOOTLOADER:
		if (copy_from_user(&mode, (const void __user *)arg, sizeof(mode)))
			return -EFAULT;
		switch (mode.idx) {
		case CP_BOOT_MODE_NORMAL:
			return shannon_start_normal_boot(mdm);
		case CP_BOOT_MODE_DUMP:
			return shannon_start_dump_boot(mdm);
		default:
			return -EINVAL;
		}

	case IOCTL_COMPLETE_NORMAL_BOOTUP:
		return shannon_complete_normal_boot(mdm);

	case IOCTL_TRIGGER_KERNEL_PANIC: {
		char reason[CP_CRASH_INFO_SIZE] = CP_CRASH_TAG;
		size_t tag_len = strlen(CP_CRASH_TAG);

		if (arg) {
			if (copy_from_user(reason + tag_len,
					   (const void __user *)arg,
					   sizeof(reason) - tag_len - 1))
				return -EFAULT;
			reason[sizeof(reason) - 1] = '\0';
		}
		/*
		 * Downgrade userspace kernel-panic ioctl to a logged CP crash
		 * so a misbehaving RIL daemon cannot reboot the host kernel.
		 */
		dev_err(mdm->dev, "IOCTL_TRIGGER_KERNEL_PANIC downgraded: %s\n",
			reason);
		WARN_ON_ONCE(1);
		return shannon_trigger_cp_crash(mdm,
						CRASH_REASON_RIL_TRIGGER_CP_CRASH,
						reason);
	}

	case IOCTL_GET_LOG_DUMP:
		return shannon_ioctl_log_dump(sc, arg);

	case IOCTL_GET_CP_CRASH_REASON:
		if (copy_to_user((void __user *)arg, &mdm->crash_reason,
				 sizeof(mdm->crash_reason)))
			return -EFAULT;
		return 0;

	case IOCTL_GET_CPIF_VERSION: {
		struct cpif_version ver = {};

		strscpy(ver.string, SHANNON_CPIF_VERSION_STR, sizeof(ver.string));
		if (copy_to_user((void __user *)arg, &ver, sizeof(ver)))
			return -EFAULT;
		return 0;
	}

	case IOCTL_HANDOVER_BLOCK_INFO: {
		struct t_handover_block_info info;

		if (copy_from_user(&info, (const void __user *)arg, sizeof(info)))
			return -EFAULT;
		memcpy(mdm->ipc_base + mdm->off_handover, &info, sizeof(info));
		dma_wmb();
		return 0;
	}

	case IOCTL_SET_SPI_BOOT_MODE:
		return 0;

	default:
		return -EINVAL;
	}
}

static const struct file_operations shannon_bootdump_fops = {
	.owner = THIS_MODULE,
	.open = shannon_cdev_open,
	.release = shannon_cdev_release,
	.poll = shannon_cdev_poll,
	.read = shannon_cdev_read,
	.write = shannon_cdev_write,
	.unlocked_ioctl = shannon_bootdump_ioctl,
	.compat_ioctl = shannon_bootdump_ioctl,
};

static const struct file_operations shannon_ipc_fops = {
	.owner = THIS_MODULE,
	.open = shannon_cdev_open,
	.release = shannon_cdev_release,
	.poll = shannon_cdev_poll,
	.read = shannon_cdev_read,
	.write = shannon_cdev_write,
	.unlocked_ioctl = shannon_ipc_ioctl,
	.compat_ioctl = shannon_ipc_ioctl,
};

/* Minimal /dev/umts_toe0 stub (HW CLAT/DIT disabled on GS101) */
static long shannon_toe_ioctl(struct file *filp, unsigned int cmd,
			      unsigned long arg)
{
	struct shannon_modem *mdm = container_of(filp->private_data,
						 struct shannon_modem, toe_misc);
	u32 val;

	switch (cmd) {
	case IOCTL_TOE_SET_CLAT_READY:
		if (copy_from_user(&val, (const void __user *)arg, sizeof(val)))
			return -EFAULT;
		mdm->clat_hal_ready = !!val;
		return 0;
	case IOCTL_TOE_SET_CLAT_IFACES_NUM:
		if (copy_from_user(&val, (const void __user *)arg, sizeof(val)))
			return -EFAULT;
		mdm->clat_ifaces_num = val;
		return 0;
	case IOCTL_TOE_SET_CLAT_INFO:
	default:
		return -EINVAL;
	}
}

static const struct file_operations shannon_toe_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = shannon_toe_ioctl,
	.compat_ioctl = shannon_toe_ioctl,
};

static int shannon_add_one_cdev(struct shannon_modem *mdm, const char *name,
				u8 ch, u32 format, u32 io_type, u32 attrs)
{
	const struct file_operations *fops = NULL;
	struct shannon_cdev *sc;
	unsigned int idx = mdm->num_cdevs;
	int ret;

	if (idx >= SHANNON_MAX_CDEVS)
		return -ENOSPC;

	sc = devm_kzalloc(mdm->dev, sizeof(*sc), GFP_KERNEL);
	if (!sc)
		return -ENOMEM;

	sc->mdm = mdm;
	strscpy(sc->name, name, sizeof(sc->name));
	sc->ch = ch;
	sc->format = format;
	sc->io_type = io_type;
	sc->attrs = attrs;
	init_waitqueue_head(&sc->wq);
	skb_queue_head_init(&sc->rx_q);
	mutex_init(&sc->read_lock);

	if (io_type == IODEV_BOOTDUMP)
		fops = &shannon_bootdump_fops;
	else if (io_type == IODEV_IPC)
		fops = &shannon_ipc_fops;

	cdev_init(&sc->cdev, fops);
	sc->cdev.owner = THIS_MODULE;
	ret = cdev_add(&sc->cdev, MKDEV(MAJOR(mdm->chrdev_base), idx), 1);
	if (ret)
		return ret;

	sc->dev = device_create(mdm->chrdev_class, NULL, sc->cdev.dev, sc,
				"%s", sc->name);
	if (IS_ERR(sc->dev)) {
		ret = PTR_ERR(sc->dev);
		sc->dev = NULL;
		cdev_del(&sc->cdev);
		return ret;
	}

	mdm->cdevs[idx] = sc;
	mdm->num_cdevs++;

	if (io_type != IODEV_DUMMY)
		mdm->ch_to_cdev[ch] = sc;
	if (io_type == IODEV_BOOTDUMP)
		mdm->boot_cdev = sc;

	return 0;
}

int shannon_cdevs_init(struct shannon_modem *mdm)
{
	struct device_node *iodevs_np __free(device_node) = NULL;
	int ret;

	ret = alloc_chrdev_region(&mdm->chrdev_base, 0, SHANNON_MAX_CDEVS, "cpif");
	if (ret)
		return ret;

	mdm->chrdev_class = class_create("cpif");
	if (IS_ERR(mdm->chrdev_class)) {
		ret = PTR_ERR(mdm->chrdev_class);
		mdm->chrdev_class = NULL;
		unregister_chrdev_region(mdm->chrdev_base, SHANNON_MAX_CDEVS);
		return ret;
	}

	iodevs_np = of_get_child_by_name(mdm->dev->of_node, "iodevs");
	if (!iodevs_np) {
		ret = -EINVAL;
		goto err_cleanup;
	}

	for_each_child_of_node_scoped(iodevs_np, child) {
		const char *base_name;
		u32 ch, format, io_type, attrs = 0, ch_count = 1;
		unsigned int k;

		if (of_property_read_string(child, "iod,name", &base_name) ||
		    of_property_read_u32(child, "iod,ch", &ch) ||
		    of_property_read_u32(child, "iod,format", &format) ||
		    of_property_read_u32(child, "iod,io_type", &io_type))
			continue;

		if (io_type == IODEV_NET)
			continue;

		of_property_read_u32(child, "iod,attrs", &attrs);
		if (attrs & IO_ATTR_MULTI_CH)
			of_property_read_u32(child, "iod,ch_count", &ch_count);

		for (k = 0; k < ch_count; k++) {
			char dev_name[32];

			if (attrs & IO_ATTR_MULTI_CH)
				snprintf(dev_name, sizeof(dev_name), "%s%u",
					 base_name, k);
			else
				strscpy(dev_name, base_name, sizeof(dev_name));

			if (ch + k >= IOD_CH_ID_MAX)
				continue;

			ret = shannon_add_one_cdev(mdm, dev_name,
						   (u8)(ch + k), format,
						   io_type, attrs);
			if (ret)
				goto err_cleanup;
		}
	}

	mdm->toe_misc.minor = MISC_DYNAMIC_MINOR;
	mdm->toe_misc.name = "umts_toe0";
	mdm->toe_misc.fops = &shannon_toe_fops;
	ret = misc_register(&mdm->toe_misc);
	if (ret)
		goto err_cleanup;
	mdm->toe_registered = true;

	return 0;

err_cleanup:
	shannon_cdevs_cleanup(mdm);
	return ret;
}

void shannon_cdevs_cleanup(struct shannon_modem *mdm)
{
	unsigned int i;

	if (mdm->toe_registered) {
		misc_deregister(&mdm->toe_misc);
		mdm->toe_registered = false;
	}

	for (i = 0; i < mdm->num_cdevs; i++) {
		struct shannon_cdev *sc = mdm->cdevs[i];

		if (!sc)
			continue;
		if (sc->dev)
			device_destroy(mdm->chrdev_class, sc->cdev.dev);
		cdev_del(&sc->cdev);
		shannon_cdev_purge_queues(sc);
		mdm->cdevs[i] = NULL;
	}
	mdm->num_cdevs = 0;

	if (mdm->chrdev_class) {
		class_destroy(mdm->chrdev_class);
		mdm->chrdev_class = NULL;
	}
	if (mdm->chrdev_base) {
		unregister_chrdev_region(mdm->chrdev_base, SHANNON_MAX_CDEVS);
		mdm->chrdev_base = 0;
	}
}
