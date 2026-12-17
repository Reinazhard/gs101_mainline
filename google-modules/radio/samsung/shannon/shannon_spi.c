// SPDX-License-Identifier: GPL-2.0
/*
 * SPI9 first-stage bootloader image loader for Shannon S5123/S5300.
 */

#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/spi/spi.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>

#include "shannon.h"

#define SHANNON_SPI_MAX_IMAGE	SZ_128K
#define SHANNON_SPI_MAX_DEVS	2

struct shannon_spi_dev {
	struct spi_device *spi;
	struct mutex lock;
};

static DEFINE_MUTEX(shannon_spi_list_lock);
static struct shannon_spi_dev shannon_spi_devs[SHANNON_SPI_MAX_DEVS];

static struct shannon_spi_dev *shannon_spi_find(int bus_num)
{
	int i;

	guard(mutex)(&shannon_spi_list_lock);
	for (i = 0; i < SHANNON_SPI_MAX_DEVS; i++) {
		if (shannon_spi_devs[i].spi &&
		    shannon_spi_devs[i].spi->controller->bus_num == bus_num)
			return &shannon_spi_devs[i];
	}
	return NULL;
}

int shannon_spi_load_image(struct shannon_modem *mdm, unsigned long user_arg)
{
	struct shannon_spi_dev *sdev;
	struct spi_transfer xfer = {};
	struct spi_message msg;
	struct cp_image img;
	void *buf;
	int ret;

	sdev = shannon_spi_find(mdm->spi_bus_num);
	if (!sdev) {
		dev_err(mdm->dev, "SPI boot device not found on bus %d\n",
			mdm->spi_bus_num);
		return -ENODEV;
	}

	if (copy_from_user(&img, (const void __user *)user_arg, sizeof(img)))
		return -EFAULT;

	if (!img.size || img.size > SHANNON_SPI_MAX_IMAGE) {
		dev_err(mdm->dev, "invalid SPI boot image size: %u\n", img.size);
		return -EINVAL;
	}

	/* SPI9 runs in PIO/FIFO mode; vzalloc avoids high-order allocation. */
	buf = vzalloc(img.size);
	if (!buf)
		return -ENOMEM;

	if (copy_from_user(buf, u64_to_user_ptr(img.binary), img.size)) {
		vfree(buf);
		return -EFAULT;
	}

	mutex_lock(&sdev->lock);
	if (!sdev->spi) {
		mutex_unlock(&sdev->lock);
		vfree(buf);
		return -ENODEV;
	}

	xfer.tx_buf = buf;
	xfer.len = img.size;
	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);

	dev_info(mdm->dev, "loading CP bootloader (%u bytes) over SPI%d\n",
		 img.size, mdm->spi_bus_num);
	ret = spi_sync(sdev->spi, &msg);
	if (ret)
		dev_err(mdm->dev, "SPI bootloader transfer failed: %d\n", ret);

	mutex_unlock(&sdev->lock);
	vfree(buf);
	return ret;
}

static int shannon_spi_probe(struct spi_device *spi)
{
	int i, ret;

	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret) {
		dev_err(&spi->dev, "spi_setup failed: %d\n", ret);
		return ret;
	}

	guard(mutex)(&shannon_spi_list_lock);
	for (i = 0; i < SHANNON_SPI_MAX_DEVS; i++) {
		if (!shannon_spi_devs[i].spi) {
			mutex_init(&shannon_spi_devs[i].lock);
			shannon_spi_devs[i].spi = spi;
			spi_set_drvdata(spi, &shannon_spi_devs[i]);
			dev_info(&spi->dev, "registered CP boot SPI on bus %d\n",
				 spi->controller->bus_num);
			return 0;
		}
	}

	return -ENOSPC;
}

static void shannon_spi_remove(struct spi_device *spi)
{
	struct shannon_spi_dev *sdev = spi_get_drvdata(spi);

	if (!sdev)
		return;

	guard(mutex)(&shannon_spi_list_lock);
	mutex_lock(&sdev->lock);
	sdev->spi = NULL;
	mutex_unlock(&sdev->lock);
	mutex_destroy(&sdev->lock);
}

static const struct spi_device_id shannon_spi_ids[] = {
	{ "exynos-cp-spi", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, shannon_spi_ids);

static const struct of_device_id shannon_spi_of_match[] = {
	{ .compatible = "samsung,exynos-cp-spi" },
	{ }
};
MODULE_DEVICE_TABLE(of, shannon_spi_of_match);

static struct spi_driver shannon_spi_driver = {
	.probe = shannon_spi_probe,
	.remove = shannon_spi_remove,
	.id_table = shannon_spi_ids,
	.driver = {
		.name = "cpboot_spi",
		.of_match_table = shannon_spi_of_match,
		.suppress_bind_attrs = true,
	},
};

int shannon_spi_register(void)
{
	return spi_register_driver(&shannon_spi_driver);
}

void shannon_spi_unregister(void)
{
	spi_unregister_driver(&shannon_spi_driver);
}
