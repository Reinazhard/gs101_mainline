// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google LWIS SLC Device Driver
 *
 * Copyright (c) 2018 Google, LLC
 */

#include "lwis_device_slc.h"

#include <linux/anon_inodes.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/file.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <soc/google/pt.h>

#ifdef CONFIG_OF
#include "lwis_dt.h"
#endif

#define LWIS_DRIVER_NAME "lwis-slc"

#define SIZE_TO_KB(x) ((x) / 1024)

static int lwis_slc_pt_release(struct inode *inode, struct file *fp)
{
	struct slc_partition *slc_pt = fp->private_data;
	struct lwis_slc_device *slc_dev;

	if (!slc_pt || !slc_pt->slc_dev)
		return 0;

	slc_dev = slc_pt->slc_dev;
	mutex_lock(&slc_dev->pt_lock);
	if (slc_pt->owner_file == fp && slc_pt->partition_id != PT_PTID_INVALID &&
	    slc_pt->partition_handle && slc_dev->partition_handle == slc_pt->partition_handle) {
		pt_client_disable(slc_pt->partition_handle, slc_pt->id);
		slc_pt->partition_id = PT_PTID_INVALID;
		slc_pt->fd = -1;
		slc_pt->owner_file = NULL;
	}
	mutex_unlock(&slc_dev->pt_lock);
	put_device(slc_dev->base_dev.k_dev);
	return 0;
}

static const struct file_operations pt_file_ops = {
	.owner = THIS_MODULE,
	.release = lwis_slc_pt_release,
};

static int lwis_slc_enable(struct lwis_device *lwis_dev);
static int lwis_slc_disable(struct lwis_device *lwis_dev);

static struct lwis_device_subclass_operations slc_vops = {
	.register_io = NULL,
	.register_io_locked = NULL,
	.register_io_barrier = NULL,
	.device_enable = lwis_slc_enable,
	.device_disable = lwis_slc_disable,
	.event_enable = NULL,
	.event_flags_updated = NULL,
	.close = NULL,
};

static int lwis_slc_parse_dt(struct lwis_slc_device *slc_dev)
{
#ifdef CONFIG_OF
	struct lwis_device *lwis_dev = &slc_dev->base_dev;
	struct device_node *node = lwis_dev->k_dev->of_node;
	int num_pt_id, num_pt_size, i, ret;

	num_pt_id = of_property_count_strings(node, "pt_id");
	num_pt_size = of_property_count_u32_elems(node, "pt_size");
	if (num_pt_id <= 0 || num_pt_size <= 0) {
		dev_err(lwis_dev->dev, "Invalid SLC partition counts: names %d, sizes %d\n",
			num_pt_id, num_pt_size);
		return -EINVAL;
	}
	if (num_pt_id != num_pt_size) {
		dev_err(lwis_dev->dev,
			"Mismatch partition names and sizes: %d partition names VS %d partition sizes",
			num_pt_id, num_pt_size);
		return -EINVAL;
	}
	if (num_pt_id > MAX_NUM_PT) {
		dev_err(lwis_dev->dev,
			"The number of partitions in slc device is %d, exceeds the max value %d",
			num_pt_id, MAX_NUM_PT);
		return -EINVAL;
	}

	for (i = 0; i < num_pt_id; i++) {
		u32 size_kb = 0;

		ret = of_property_read_u32_index(node, "pt_size", i, &size_kb);
		if (ret) {
			dev_err(lwis_dev->dev, "Failed to read pt_size[%d] (%d)\n", i, ret);
			return ret;
		}
		slc_dev->pt[i].id = i;
		slc_dev->pt[i].size_kb = size_kb;
		slc_dev->pt[i].fd = -1;
		slc_dev->pt[i].owner_file = NULL;
		slc_dev->pt[i].partition_id = PT_PTID_INVALID;
		slc_dev->pt[i].slc_dev = slc_dev;
		/* Make sure pt_size are in ascending order, since it's required by the allocation logic. */
		if (i > 0 && slc_dev->pt[i].size_kb < slc_dev->pt[i - 1].size_kb) {
			dev_err(lwis_dev->dev, "SLC partition sizes are not in ascending order!");
			return -EINVAL;
		}
	}
	slc_dev->num_pt = num_pt_id;
	return 0;
#else
	return -ENOENT;
#endif
}

static int lwis_slc_enable(struct lwis_device *lwis_dev)
{
#ifdef CONFIG_OF
	struct device_node *node;
	int i = 0, ret = 0;
	struct lwis_slc_device *slc_dev;
	struct pt_handle *handle;

	if (!lwis_dev) {
		pr_err("LWIS device cannot be NULL\n");
		return -ENODEV;
	}

	slc_dev = container_of(lwis_dev, struct lwis_slc_device, base_dev);
	if (slc_dev->num_pt <= 0) {
		ret = lwis_slc_parse_dt(slc_dev);
		if (ret)
			return ret;
	}
	node = lwis_dev->k_dev->of_node;

	/* Initialize SLC partitions and get a handle */
	handle = pt_client_register(node, NULL, NULL);
	if (IS_ERR_OR_NULL(handle)) {
		ret = handle ? PTR_ERR(handle) : -ENODEV;
		dev_err(lwis_dev->dev, "Failed to register PT client (%d)\n", ret);
		return ret;
	}

	mutex_lock(&slc_dev->pt_lock);
	slc_dev->partition_handle = handle;
	for (i = 0; i < slc_dev->num_pt; i++) {
		slc_dev->pt[i].fd = -1;
		slc_dev->pt[i].owner_file = NULL;
		slc_dev->pt[i].partition_id = PT_PTID_INVALID;
		slc_dev->pt[i].partition_handle = slc_dev->partition_handle;
	}
	mutex_unlock(&slc_dev->pt_lock);
	return 0;
#else /* CONFIG_OF not defined */
	return -ENOENT;
#endif /* CONFIG_OF */
}

static int lwis_slc_disable(struct lwis_device *lwis_dev)
{
	struct lwis_slc_device *slc_dev;
	struct pt_handle *handle;
	int i = 0;

	if (!lwis_dev) {
		pr_err("LWIS device cannot be NULL\n");
		return -ENODEV;
	}

	slc_dev = container_of(lwis_dev, struct lwis_slc_device, base_dev);

	mutex_lock(&slc_dev->pt_lock);
	if (!slc_dev->partition_handle) {
		mutex_unlock(&slc_dev->pt_lock);
		dev_err(slc_dev->base_dev.dev, "Partition handle is NULL\n");
		return -ENODEV;
	}
	for (i = 0; i < slc_dev->num_pt; i++) {
		if (slc_dev->pt[i].partition_id != PT_PTID_INVALID) {
			dev_info(slc_dev->base_dev.dev,
				 "Closing partition id %d at device shutdown", slc_dev->pt[i].id);
			pt_client_disable(slc_dev->partition_handle, slc_dev->pt[i].id);
			slc_dev->pt[i].partition_id = PT_PTID_INVALID;
			slc_dev->pt[i].fd = -1;
		}
		slc_dev->pt[i].partition_handle = NULL;
	}
	handle = slc_dev->partition_handle;
	slc_dev->partition_handle = NULL;
	slc_dev->num_pt = 0;
	mutex_unlock(&slc_dev->pt_lock);

	pt_client_unregister(handle);
	return 0;
}

int lwis_slc_buffer_alloc(struct lwis_device *lwis_dev, struct lwis_alloc_buffer_info *alloc_info)
{
	struct lwis_slc_device *slc_dev;
	int i = 0, fd, ret = -EINVAL;
	ptid_t partition_id = PT_PTID_INVALID;
	struct file *file;

	if (!lwis_dev) {
		pr_err("LWIS device cannot be NULL\n");
		return -ENODEV;
	}

	slc_dev = container_of(lwis_dev, struct lwis_slc_device, base_dev);

	if (!alloc_info) {
		dev_err(slc_dev->base_dev.dev, "Buffer alloc info is NULL\n");
		return -EINVAL;
	}

	mutex_lock(&slc_dev->pt_lock);
	if (!slc_dev->partition_handle) {
		dev_err(slc_dev->base_dev.dev, "Partition handle is NULL\n");
		ret = -ENODEV;
		goto out_unlock;
	}

	if (slc_dev->num_pt <= 0) {
		dev_err(slc_dev->base_dev.dev, "No valid partitions is found in SLC\n");
		ret = -EINVAL;
		goto out_unlock;
	}

	for (i = 0; i < slc_dev->num_pt; i++) {
		if (slc_dev->pt[i].partition_id == PT_PTID_INVALID &&
		    slc_dev->pt[i].size_kb >= SIZE_TO_KB(alloc_info->size)) {
			partition_id =
				pt_client_enable(slc_dev->partition_handle, slc_dev->pt[i].id);
			if (partition_id == PT_PTID_INVALID) {
				dev_err(lwis_dev->dev, "Failed to enable partition id %d\n",
					slc_dev->pt[i].id);
				ret = -EPROTO;
				goto out_unlock;
			}

			fd = get_unused_fd_flags(O_CLOEXEC);
			if (fd < 0) {
				pt_client_disable(slc_dev->partition_handle, slc_dev->pt[i].id);
				ret = fd;
				goto out_unlock;
			}

			file = anon_inode_getfile("slc_pt_file", &pt_file_ops, &slc_dev->pt[i],
						  O_CLOEXEC);
			if (IS_ERR(file)) {
				put_unused_fd(fd);
				pt_client_disable(slc_dev->partition_handle, slc_dev->pt[i].id);
				dev_err(lwis_dev->dev,
					"Failed to create a new file instance for the partition\n");
				ret = PTR_ERR(file);
				goto out_unlock;
			}

			get_device(slc_dev->base_dev.k_dev);
			slc_dev->pt[i].fd = fd;
			slc_dev->pt[i].owner_file = file;
			slc_dev->pt[i].partition_id = partition_id;
			alloc_info->dma_fd = fd;
			alloc_info->partition_id = slc_dev->pt[i].partition_id;

			if (slc_dev->pt[i].size_kb > SIZE_TO_KB(alloc_info->size)) {
				dev_warn(
					lwis_dev->dev,
					"Size of SLC Partition is more than what was requested\n");
			}
			fd_install(fd, file);
			mutex_unlock(&slc_dev->pt_lock);
			return 0;
		}
	}
	dev_err(lwis_dev->dev,
		"Failed to find valid partition, largest size supported is %zuKB, asking for %zuKB\n",
		slc_dev->pt[slc_dev->num_pt - 1].size_kb, SIZE_TO_KB(alloc_info->size));
	for (i = 0; i < slc_dev->num_pt; i++) {
		dev_err(lwis_dev->dev, "Partition[%d]: size %zuKB is %s\n", i,
			slc_dev->pt[i].size_kb,
			(slc_dev->pt[i].partition_id == PT_PTID_INVALID) ? "NOT in use" : "in use");
	}
out_unlock:
	mutex_unlock(&slc_dev->pt_lock);
	return ret;
}

int lwis_slc_buffer_free(struct lwis_device *lwis_dev, int fd)
{
	struct lwis_slc_device *slc_dev;
	struct file *fp;
	struct slc_partition *slc_pt;
	int ret = 0;

	if (!lwis_dev) {
		pr_err("LWIS device cannot be NULL\n");
		return -ENODEV;
	}

	slc_dev = container_of(lwis_dev, struct lwis_slc_device, base_dev);

	fp = fget(fd);
	if (fp == NULL)
		return -EBADF;

	if (fp->f_op != &pt_file_ops) {
		dev_err(lwis_dev->dev, "SLC file ops is not equal to pt_file_ops\n");
		fput(fp);
		return -EINVAL;
	}

	slc_pt = (struct slc_partition *)fp->private_data;
	if (!slc_pt || slc_pt->slc_dev != slc_dev) {
		dev_err(lwis_dev->dev, "SLC partition does not belong to %s\n", lwis_dev->name);
		fput(fp);
		return -EINVAL;
	}

	mutex_lock(&slc_dev->pt_lock);
	if (slc_pt->owner_file != fp) {
		dev_warn(lwis_dev->dev, "Stale SLC buffer free for fd %d with ptid %d\n", fd,
			 slc_pt->partition_id);
		ret = -EINVAL;
		goto out_unlock;
	}

	if (slc_pt->partition_id != PT_PTID_INVALID && slc_pt->partition_handle &&
	    slc_dev->partition_handle == slc_pt->partition_handle) {
		pt_client_disable(slc_pt->partition_handle, slc_pt->id);
		slc_pt->partition_id = PT_PTID_INVALID;
		slc_pt->fd = -1;
		slc_pt->owner_file = NULL;
	}
out_unlock:
	mutex_unlock(&slc_dev->pt_lock);
	fput(fp);

	return ret;
}

static int lwis_slc_device_probe(struct platform_device *plat_dev)
{
	int ret = 0;
	struct lwis_slc_device *slc_dev;
	struct device *dev = &plat_dev->dev;

	/* Allocate SLC device specific data construct */
	slc_dev = devm_kzalloc(dev, sizeof(struct lwis_slc_device), GFP_KERNEL);
	if (!slc_dev)
		return -ENOMEM;

	mutex_init(&slc_dev->pt_lock);
	slc_dev->base_dev.type = DEVICE_TYPE_SLC;
	slc_dev->base_dev.vops = slc_vops;
	slc_dev->base_dev.plat_dev = plat_dev;
	slc_dev->base_dev.k_dev = &plat_dev->dev;

	/* Call the base device probe function */
	ret = lwis_base_probe(&slc_dev->base_dev);
	if (ret) {
		dev_err(dev, "Error in lwis base probe\n");
		return ret;
	}
	platform_set_drvdata(plat_dev, &slc_dev->base_dev);
	lwis_slc_parse_dt(slc_dev);

	dev_info(slc_dev->base_dev.dev, "SLC Device Probe: Success\n");

	return 0;
}

#ifdef CONFIG_OF
static const struct of_device_id lwis_id_match[] = {
	{ .compatible = LWIS_SLC_DEVICE_COMPAT },
	{},
};
// MODULE_DEVICE_TABLE(of, lwis_id_match);
static struct platform_driver lwis_driver = {
	.probe = lwis_slc_device_probe,
	.driver = {
		.name = LWIS_DRIVER_NAME,
		.owner = THIS_MODULE,
		.of_match_table = lwis_id_match,
	},
};
#else /* CONFIG_OF not defined */
static struct platform_device_id lwis_driver_id[] = {
	{
		.name = LWIS_DRIVER_NAME,
		.driver_data = 0,
	},
	{},
};
MODULE_DEVICE_TABLE(platform, lwis_driver_id);
static struct platform_driver lwis_driver = { .probe = lwis_slc_device_probe,
					      .id_table = lwis_driver_id,
					      .driver = {
						      .name = LWIS_DRIVER_NAME,
						      .owner = THIS_MODULE,
					      } };
#endif /* CONFIG_OF */

/*
 *  lwis_slc_device_init: Init function that will be called by the kernel
 *  initialization routines.
 */
int __init lwis_slc_device_init(void)
{
	int ret = 0;

	pr_info("SLC device initialization\n");

	ret = platform_driver_register(&lwis_driver);
	if (ret)
		pr_err("platform_driver_register failed: %d\n", ret);

	return ret;
}

int lwis_slc_device_deinit(void)
{
	platform_driver_unregister(&lwis_driver);
	return 0;
}
