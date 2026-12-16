// SPDX-License-Identifier: GPL-2.0
/*
 * Platform driver entry point, device-tree parser, and HAL-compatible
 * sysfs interface for Samsung Shannon S5123/S5300 on Google GS101.
 */

#include <linux/dma-mapping.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/string.h>

#include "shannon.h"

#define SHANNON_UL_MAX_COALESCE_US	2000U

static void shannon_read_ctrl_off(struct device_node *np, const char *prop,
				  u32 *out, u32 def)
{
	u32 val;

	if (!of_property_read_u32_index(np, prop, 1, &val))
		*out = val;
	else
		*out = def;
}

static int shannon_parse_dt(struct shannon_modem *mdm)
{
	struct device_node *np = mdm->dev->of_node;
	u32 tmp;

	if (!np)
		return -EINVAL;

	mdm->name = "s5123";
	of_property_read_string(np, "mif,name", &mdm->name);

	mdm->pcie_ch_num = 0;
	if (!of_property_read_u32(np, "pci_ch_num", &tmp))
		mdm->pcie_ch_num = (int)tmp;

	if (of_property_read_u32(np, "pci_db_addr", &mdm->pci_db_addr)) {
		dev_err(mdm->dev, "missing pci_db_addr DT property\n");
		return -EINVAL;
	}

	mdm->spi_bus_num = 9;
	if (!of_property_read_u32(np, "cpboot_spi_bus_num", &tmp))
		mdm->spi_bus_num = (int)tmp;

	if (!of_property_read_u32(np, "mif,cp2ap_active_not_alive", &tmp))
		mdm->cp2ap_active_not_alive = !!tmp;

	mdm->int_ap2cp_msg = 0;
	of_property_read_u32(np, "mif,int_ap2cp_msg", &mdm->int_ap2cp_msg);

	mdm->int_ap2cp_link_ack = 14;
	of_property_read_u32(np, "mif,int_ap2cp_pcie_link_ack",
			     &mdm->int_ap2cp_link_ack);

	mdm->offset_srinfo_ptr = 0x64;
	of_property_read_u32(np, "offset_srinfo_offset",
			     &mdm->offset_srinfo_ptr);

	mdm->offset_cap_ptr = 0x70;
	of_property_read_u32(np, "offset_capability_offset",
			     &mdm->offset_cap_ptr);

	mdm->offset_boot_ind = 0x90;
	of_property_read_u32(np, "offset_boot_indicator",
			     &mdm->offset_boot_ind);

	mdm->srinfo_offset = 0x300;
	of_property_read_u32(np, "srinfo_offset", &mdm->srinfo_offset);

	mdm->srinfo_size = 0x400;
	of_property_read_u32(np, "srinfo_size", &mdm->srinfo_size);

	mdm->cap_offset = 0xA0;
	of_property_read_u32(np, "capability_offset", &mdm->cap_offset);

	shannon_read_ctrl_off(np, "ap2cp_msg", &mdm->off_ap2cp_msg, 2048);
	shannon_read_ctrl_off(np, "cp2ap_msg", &mdm->off_cp2ap_msg, 2052);
	shannon_read_ctrl_off(np, "ap2cp_united_status",
			      &mdm->off_ap2cp_status, 2056);
	shannon_read_ctrl_off(np, "cp2ap_united_status",
			      &mdm->off_cp2ap_status, 2060);
	shannon_read_ctrl_off(np, "ap2cp_kerneltime", &mdm->off_kerneltime,
			      2084);
	shannon_read_ctrl_off(np, "ap2cp_handover_block_info",
			      &mdm->off_handover, 2092);

	mdm->sbi_crash_mask = 0xf;
	of_property_read_u32(np, "sbi_crash_type_mask", &mdm->sbi_crash_mask);
	mdm->sbi_crash_pos = 23;
	of_property_read_u32(np, "sbi_crash_type_pos", &mdm->sbi_crash_pos);

	mdm->sbi_ds_mask = 0x3;
	of_property_read_u32(np, "sbi_ds_det_mask", &mdm->sbi_ds_mask);
	mdm->sbi_ds_pos = 14;
	of_property_read_u32(np, "sbi_ds_det_pos", &mdm->sbi_ds_pos);

	mdm->sbi_kt_sec_mask = 0xfff;
	of_property_read_u32(np, "sbi_ap2cp_kerneltime_sec_mask",
			     &mdm->sbi_kt_sec_mask);
	mdm->sbi_kt_sec_pos = 20;
	of_property_read_u32(np, "sbi_ap2cp_kerneltime_sec_pos",
			     &mdm->sbi_kt_sec_pos);

	mdm->sbi_kt_usec_mask = 0xfffff;
	of_property_read_u32(np, "sbi_ap2cp_kerneltime_usec_mask",
			     &mdm->sbi_kt_usec_mask);
	mdm->sbi_kt_usec_pos = 0;
	of_property_read_u32(np, "sbi_ap2cp_kerneltime_usec_pos",
			     &mdm->sbi_kt_usec_pos);

	mdm->pktproc_cp_base = 0x20000000ULL;
	of_property_read_u64(np, "pktproc_cp_base", &mdm->pktproc_cp_base);

	mdm->dl_info_off = 0x00000000;
	of_property_read_u32(np, "pktproc_dl_info_rgn_offset",
			     &mdm->dl_info_off);
	mdm->dl_desc_off = 0x00001000;
	of_property_read_u32(np, "pktproc_dl_desc_rgn_offset",
			     &mdm->dl_desc_off);
	mdm->dl_buff_off = 0x00100000;
	of_property_read_u32(np, "pktproc_dl_buff_rgn_offset",
			     &mdm->dl_buff_off);
	mdm->dl_buff_size = 0x01B00000;
	of_property_read_u32(np, "pktproc_dl_buff_rgn_size",
			     &mdm->dl_buff_size);
	mdm->dl_max_pkt_size = 2048;
	of_property_read_u32(np, "pktproc_dl_max_packet_size",
			     &mdm->dl_max_pkt_size);

	mdm->ul_info_off = 0x06000000;
	of_property_read_u32(np, "pktproc_ul_info_rgn_offset",
			     &mdm->ul_info_off);
	mdm->ul_desc_off = 0x06001000;
	of_property_read_u32(np, "pktproc_ul_desc_rgn_offset",
			     &mdm->ul_desc_off);
	mdm->ul_buff_off = 0x06021000;
	of_property_read_u32(np, "pktproc_ul_buff_rgn_offset",
			     &mdm->ul_buff_off);
	mdm->ul_buff_size = 0x003DF000;
	of_property_read_u32(np, "pktproc_ul_buff_rgn_size",
			     &mdm->ul_buff_size);
	mdm->ul_max_pkt_size = 2048;
	of_property_read_u32(np, "pktproc_ul_max_packet_size",
			     &mdm->ul_max_pkt_size);

	if (!of_property_read_u32(np, "pktproc_ul_padding_required", &tmp))
		mdm->ul_pad_required = !!tmp;

	return 0;
}

static int shannon_validate_ipc_offsets(struct shannon_modem *mdm)
{
	u32 sz = mdm->ipc_size;

	if (sz < PAGE_SIZE ||
	    mdm->offset_srinfo_ptr > sz - sizeof(u32) ||
	    mdm->offset_cap_ptr > sz - sizeof(u32) ||
	    mdm->offset_boot_ind > sz - sizeof(u32) ||
	    mdm->off_ap2cp_msg > sz - sizeof(u32) ||
	    mdm->off_cp2ap_msg > sz - sizeof(u32) ||
	    mdm->off_ap2cp_status > sz - sizeof(u32) ||
	    mdm->off_cp2ap_status > sz - sizeof(u32) ||
	    mdm->off_kerneltime > sz - sizeof(u32) ||
	    (u64)mdm->off_handover + sizeof(struct t_handover_block_info) > sz ||
	    (u64)mdm->srinfo_offset + mdm->srinfo_size > sz ||
	    (u64)mdm->cap_offset + 16 > sz) {
		dev_err(mdm->dev, "SHMEM_IPC control offsets out of bounds\n");
		return -EINVAL;
	}

	return 0;
}

/* Root sysfs attributes under /sys/devices/platform/cpif/ */
static ssize_t modem_state_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct shannon_modem *mdm = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", shannon_state_str(READ_ONCE(mdm->state)));
}
static DEVICE_ATTR_RO(modem_state);

static ssize_t do_cp_crash_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct shannon_modem *mdm = dev_get_drvdata(dev);
	char msg[CP_CRASH_INFO_SIZE];
	size_t len = min_t(size_t, count, sizeof(msg) - 1);

	memcpy(msg, buf, len);
	msg[len] = '\0';
	strim(msg);

	shannon_trigger_cp_crash(mdm, CRASH_REASON_MIF_FORCED,
				 msg[0] ? msg : "sysfs forced crash");
	return count;
}
static DEVICE_ATTR_WO(do_cp_crash);

static ssize_t s5100_wake_lock_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct shannon_modem *mdm = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", mdm->pcie_ws->active ? 1 : 0);
}

static ssize_t s5100_wake_lock_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct shannon_modem *mdm = dev_get_drvdata(dev);
	long val;

	if (kstrtol(buf, 0, &val))
		return -EINVAL;

	if (val)
		__pm_stay_awake(mdm->pcie_ws);
	else
		__pm_relax(mdm->pcie_ws);

	return count;
}
static DEVICE_ATTR_RW(s5100_wake_lock);

static ssize_t s5100_wrst_wake_lock_show(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	struct shannon_modem *mdm = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", mdm->wrst_ws->active ? 1 : 0);
}

static ssize_t s5100_wrst_wake_lock_store(struct device *dev,
					  struct device_attribute *attr,
					  const char *buf, size_t count)
{
	struct shannon_modem *mdm = dev_get_drvdata(dev);
	long val;

	if (kstrtol(buf, 0, &val))
		return -EINVAL;

	if (val)
		__pm_stay_awake(mdm->wrst_ws);
	else
		__pm_relax(mdm->wrst_ws);

	return count;
}
static DEVICE_ATTR_RW(s5100_wrst_wake_lock);

static ssize_t ul_coalesce_us_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct shannon_modem *mdm = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(mdm->ul_coalesce_us));
}

static ssize_t ul_coalesce_us_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct shannon_modem *mdm = dev_get_drvdata(dev);
	u32 val;

	if (kstrtou32(buf, 0, &val) || val > SHANNON_UL_MAX_COALESCE_US)
		return -EINVAL;

	WRITE_ONCE(mdm->ul_coalesce_us, val);
	return count;
}
static DEVICE_ATTR_RW(ul_coalesce_us);

static struct attribute *shannon_root_attrs[] = {
	&dev_attr_modem_state.attr,
	&dev_attr_do_cp_crash.attr,
	&dev_attr_s5100_wake_lock.attr,
	&dev_attr_s5100_wrst_wake_lock.attr,
	&dev_attr_ul_coalesce_us.attr,
	NULL,
};

static const struct attribute_group shannon_root_group = {
	.attrs = shannon_root_attrs,
};

/* /sys/devices/platform/cpif/modem/{power_stats,pcie_event_stats} */
static ssize_t power_stats_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct shannon_modem *mdm = dev_get_drvdata(dev);
	unsigned long flags;
	u64 count, duration, last_entry, last_exit;

	spin_lock_irqsave(&mdm->stats_lock, flags);
	count = mdm->pwr_stats.count;
	duration = mdm->pwr_stats.duration_usec;
	last_entry = mdm->pwr_stats.last_entry_usec;
	last_exit = mdm->pwr_stats.last_exit_usec;
	if (mdm->pwr_stats.suspended) {
		u64 now_usec = ktime_to_us(ktime_get_boottime());

		if (now_usec >= last_entry)
			duration += now_usec - last_entry;
	}
	spin_unlock_irqrestore(&mdm->stats_lock, flags);

	return sysfs_emit(buf,
			  "SLEEP:\n"
			  " count: 0x%llx\n"
			  " duration_usec: 0x%llx\n"
			  " last_entry_timestamp_usec: 0x%llx\n"
			  " last_exit_timestamp_usec: 0x%llx\n",
			  count, duration, last_entry, last_exit);
}
static DEVICE_ATTR_RO(power_stats);

static ssize_t pcie_event_stats_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct shannon_modem *mdm = dev_get_drvdata(dev);
	int len = 0;
	int i;

	len += sysfs_emit_at(buf, len, "Total linkdown retries: %u\n",
			     mdm->linkdown_cnt_all);
	len += sysfs_emit_at(buf, len, "Total CPL timeout retries: %u\n",
			     mdm->cto_cnt_all);
	len += sysfs_emit_at(buf, len, "Previous linkdown retries: %u\n",
			     mdm->linkdown_retry);
	len += sysfs_emit_at(buf, len, "Previous CPL timeout retries: %u\n",
			     mdm->cto_retry);
	len += sysfs_emit_at(buf, len, "Previous %d linkdown retries:",
			     SHANNON_PCIE_HIST_LEN);
	for (i = 0; i < SHANNON_PCIE_HIST_LEN; i++)
		len += sysfs_emit_at(buf, len, " %u", mdm->linkdown_hist[i]);
	len += sysfs_emit_at(buf, len,
			     "\nTotal linkdown retries recorded: %u\n",
			     mdm->linkdown_hist_cnt);
	len += sysfs_emit_at(buf, len, "Previous %d CPL timeout retries:",
			     SHANNON_PCIE_HIST_LEN);
	for (i = 0; i < SHANNON_PCIE_HIST_LEN; i++)
		len += sysfs_emit_at(buf, len, " %u", mdm->cto_hist[i]);
	len += sysfs_emit_at(buf, len,
			     "\nTotal CPL timeout retries recorded: %u\n",
			     mdm->cto_hist_cnt);

	return len;
}
static DEVICE_ATTR_RO(pcie_event_stats);

static struct attribute *shannon_modem_attrs[] = {
	&dev_attr_power_stats.attr,
	&dev_attr_pcie_event_stats.attr,
	NULL,
};

static const struct attribute_group shannon_modem_group = {
	.name = "modem",
	.attrs = shannon_modem_attrs,
};

/* /sys/devices/platform/cpif/sim/ds_detect */
static ssize_t ds_detect_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct shannon_modem *mdm = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(mdm->ds_detect));
}

static ssize_t ds_detect_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct shannon_modem *mdm = dev_get_drvdata(dev);
	int val;

	if (kstrtoint(buf, 0, &val) || val < 1 || val > 2)
		return -EINVAL;

	WRITE_ONCE(mdm->ds_detect, val);
	return count;
}
static DEVICE_ATTR_RW(ds_detect);

static struct attribute *shannon_sim_attrs[] = {
	&dev_attr_ds_detect.attr,
	NULL,
};

static const struct attribute_group shannon_sim_group = {
	.name = "sim",
	.attrs = shannon_sim_attrs,
};

/* /sys/devices/platform/cpif/toe/status */
static ssize_t status_show(struct device *dev,
			   struct device_attribute *attr, char *buf)
{
	struct shannon_modem *mdm = dev_get_drvdata(dev);

	return sysfs_emit(buf, "hal_ready:%d ifaces_num:%u dev_support:0\n",
			  mdm->clat_hal_ready ? 1 : 0, mdm->clat_ifaces_num);
}
static DEVICE_ATTR_RO(status);

static struct attribute *shannon_toe_attrs[] = {
	&dev_attr_status.attr,
	NULL,
};

static const struct attribute_group shannon_toe_group = {
	.name = "toe",
	.attrs = shannon_toe_attrs,
};

static const struct attribute_group *shannon_dev_groups[] = {
	&shannon_root_group,
	&shannon_modem_group,
	&shannon_sim_group,
	&shannon_toe_group,
	NULL,
};

static int shannon_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct shannon_modem *mdm;
	int ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(36));
	if (ret) {
		dev_err(dev, "dma_set_mask_and_coherent failed: %d\n", ret);
		return ret;
	}

	mdm = devm_kzalloc(dev, sizeof(*mdm), GFP_KERNEL);
	if (!mdm)
		return -ENOMEM;

	mdm->dev = dev;
	platform_set_drvdata(pdev, mdm);

	ret = shannon_parse_dt(mdm);
	if (ret)
		return ret;

	ret = shannon_shm_init(mdm);
	if (ret)
		return ret;

	ret = shannon_validate_ipc_offsets(mdm);
	if (ret)
		goto err_shm;

	ret = shannon_pm_init(mdm);
	if (ret)
		goto err_shm;

	ret = shannon_ipc_init(mdm);
	if (ret)
		goto err_pm;

	ret = shannon_pktproc_setup(mdm);
	if (ret)
		goto err_pm;

	ret = shannon_net_init(mdm);
	if (ret)
		goto err_pktproc;

	ret = shannon_cdevs_init(mdm);
	if (ret)
		goto err_net;

	dev_info(dev, "Shannon %s modem driver initialized (%u cdevs)\n",
		 mdm->name, mdm->num_cdevs);
	return 0;

err_net:
	shannon_net_cleanup(mdm);
err_pktproc:
	shannon_pktproc_cleanup(mdm);
err_pm:
	shannon_pm_cleanup(mdm);
err_shm:
	shannon_shm_cleanup(mdm);
	return ret;
}

static void shannon_remove(struct platform_device *pdev)
{
	struct shannon_modem *mdm = platform_get_drvdata(pdev);

	if (!mdm)
		return;

	shannon_power_off(mdm);
	shannon_pcie_unregister_ep(mdm);
	shannon_cdevs_cleanup(mdm);
	shannon_net_cleanup(mdm);
	shannon_pktproc_cleanup(mdm);
	shannon_pm_cleanup(mdm);
	shannon_shm_cleanup(mdm);
}

static void shannon_shutdown(struct platform_device *pdev)
{
	struct shannon_modem *mdm = platform_get_drvdata(pdev);

	if (!mdm)
		return;

	WRITE_ONCE(mdm->device_reboot, true);
	shannon_power_off(mdm);
}

static const struct dev_pm_ops shannon_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(shannon_suspend_noirq, shannon_resume_noirq)
};

static const struct of_device_id shannon_of_match[] = {
	{ .compatible = "samsung,exynos-cp" },
	{ }
};
MODULE_DEVICE_TABLE(of, shannon_of_match);

static struct platform_driver shannon_platform_driver = {
	.probe = shannon_probe,
	.remove = shannon_remove,
	.shutdown = shannon_shutdown,
	.driver = {
		.name = "cp_interface",
		.of_match_table = shannon_of_match,
		.pm = pm_ptr(&shannon_pm_ops),
		.dev_groups = shannon_dev_groups,
		.suppress_bind_attrs = true,
	},
};

static int __init shannon_driver_init(void)
{
	int ret;

	ret = shannon_spi_register();
	if (ret)
		return ret;

	ret = platform_driver_register(&shannon_platform_driver);
	if (ret) {
		shannon_spi_unregister();
		return ret;
	}

	return 0;
}

static void __exit shannon_driver_exit(void)
{
	platform_driver_unregister(&shannon_platform_driver);
	shannon_spi_unregister();
}

module_init(shannon_driver_init);
module_exit(shannon_driver_exit);

MODULE_DESCRIPTION("Samsung Shannon S5123/S5300 modem interface driver");
MODULE_LICENSE("GPL");
