// SPDX-License-Identifier: GPL-2.0
/*
 * PCIe Ch0 endpoint, BAR0 doorbell, MSI, and link recovery for Shannon S5123.
 */

#include <linux/io.h>
#include <linux/irq.h>
#include <linux/pci.h>
#include <linux/pm.h>
#include <linux/slab.h>

#include "shannon.h"

#define SHANNON_PCIE_MAX_RETRIES	10

static irqreturn_t shannon_msi_msg_irq(int irq, void *data)
{
	struct shannon_modem *mdm = data;

	if (likely(mdm->napi_enabled))
		napi_schedule(&mdm->napi);

	return IRQ_HANDLED;
}

static irqreturn_t shannon_msi_status_irq(int irq, void *data)
{
	struct shannon_modem *mdm = data;
	u32 status;

	if (READ_ONCE(mdm->state) != STATE_ONLINE)
		return IRQ_HANDLED;

	status = shannon_ipc_read_cp2ap_status(mdm);
	shannon_net_update_flowctrl(mdm, SHANNON_TX_STOP_CP_FLOW,
				    !!(status & SHM_FLOWCTL_BIT));

	return IRQ_HANDLED;
}

void shannon_pcie_l1ss_ctrl(struct shannon_modem *mdm, bool enable)
{
	exynos_pcie_rc_l1ss_ctrl(enable ? 1 : 0, PCIE_L1SS_CTRL_MODEM_IF,
				 mdm->pcie_ch_num);
}

int shannon_pcie_ring_doorbell(struct shannon_modem *mdm, u32 int_num,
			       bool verify)
{
	struct pci_dev *pdev = mdm->pdev;
	int ch = mdm->pcie_ch_num;
	u32 reg;
	u16 cmd;

	if (unlikely(!mdm->doorbell_addr || !pdev))
		return -EFAULT;

	if (unlikely(exynos_pcie_rc_get_cpl_timeout_state(ch)))
		return 0;

	if (!verify) {
		dma_wmb();
		writel_relaxed(int_num, mdm->doorbell_addr);
		return 0;
	}

	if (exynos_pcie_rc_chk_link_status(ch) == 0) {
		dev_err_ratelimited(mdm->dev, "doorbell 0x%x dropped: link down\n",
				    int_num);
		goto trigger_recovery;
	}

	iowrite32(int_num, mdm->doorbell_addr);
	reg = ioread32(mdm->doorbell_addr);
	if (unlikely(reg == 0xffffffffU)) {
		pci_read_config_word(pdev, PCI_COMMAND, &cmd);
		if (cmd != 0xffffU &&
		    (!(cmd & PCI_COMMAND_MEMORY) || !(cmd & PCI_COMMAND_MASTER))) {
			pci_set_master(pdev);
			cmd |= PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER;
			pci_write_config_word(pdev, PCI_COMMAND, cmd);
			iowrite32(int_num, mdm->doorbell_addr);
			reg = ioread32(mdm->doorbell_addr);
		}
		if (reg == 0xffffffffU) {
			dev_err_ratelimited(mdm->dev,
					    "doorbell 0x%x failed (reg=0x%x cmd=0x%04x)\n",
					    int_num, reg, cmd);
			goto trigger_recovery;
		}
	}

	return 0;

trigger_recovery:
	if (!exynos_pcie_rc_get_cpl_timeout_state(ch) &&
	    !exynos_pcie_rc_get_sudden_linkdown_state(ch))
		exynos_pcie_rc_force_linkdown_work(ch);
	return -EIO;
}

void shannon_pcie_first_save_state(struct shannon_modem *mdm)
{
	struct pci_dev *pdev = mdm->pdev;
	struct pci_saved_state *saved;

	if (!pdev || exynos_pcie_rc_chk_link_status(mdm->pcie_ch_num) == 0)
		return;

	pci_save_state(pdev);
	saved = pci_store_saved_state(pdev);
	if (saved) {
		kfree(mdm->pci_saved);
		mdm->pci_saved = saved;
	}
}

void shannon_pcie_save_state(struct shannon_modem *mdm)
{
	struct pci_dev *pdev = mdm->pdev;
	struct pci_saved_state *saved;

	if (!pdev || exynos_pcie_rc_chk_link_status(mdm->pcie_ch_num) == 0)
		return;

	shannon_pcie_l1ss_ctrl(mdm, false);
	pci_clear_master(pdev);
	pci_save_state(pdev);

	/*
	 * Snapshot the live post-RTOS config once into mdm->pci_saved as the
	 * backup across AP deep suspend; normal CP sleeps reuse pdev's
	 * internal saved state without per-sleep kmalloc/kfree churn.
	 */
	if (unlikely(!mdm->pci_saved ||
		     (!mdm->pci_rtos_saved &&
		      READ_ONCE(mdm->state) == STATE_ONLINE))) {
		saved = pci_store_saved_state(pdev);
		if (saved) {
			kfree(mdm->pci_saved);
			mdm->pci_saved = saved;
			if (READ_ONCE(mdm->state) == STATE_ONLINE)
				mdm->pci_rtos_saved = true;
		}
	}

	if (pci_is_enabled(pdev))
		pci_disable_device(pdev);

	pci_wake_from_d3(pdev, false);
	pci_set_power_state(pdev, PCI_D3hot);
}

void shannon_pcie_restore_state(struct shannon_modem *mdm, bool boot_on)
{
	struct pci_dev *pdev = mdm->pdev;
	u32 val;
	int ret;

	if (!pdev || exynos_pcie_rc_chk_link_status(mdm->pcie_ch_num) == 0)
		return;

	pci_set_power_state(pdev, PCI_D0);
	if (likely(pdev->state_saved)) {
		pci_restore_state(pdev);
	} else if (mdm->pci_saved) {
		pci_load_saved_state(pdev, mdm->pci_saved);
		pci_restore_state(pdev);
	}

	pci_enable_wake(pdev, PCI_D0, 0);
	ret = pci_enable_device(pdev);
	if (ret)
		dev_err(mdm->dev, "pci_enable_device failed after linkup: %d\n", ret);

	pci_set_master(pdev);

	pci_read_config_dword(pdev, PCI_BASE_ADDRESS_0, &val);
	if ((val & PCI_BASE_ADDRESS_MEM_MASK) != mdm->db_bar0_val) {
		pci_write_config_dword(pdev, PCI_BASE_ADDRESS_0, mdm->db_bar0_val);
		pci_write_config_dword(pdev, PCI_BASE_ADDRESS_1, 0);
	}

	shannon_pcie_l1ss_ctrl(mdm, !boot_on);
}

int shannon_pcie_request_msis(struct shannon_modem *mdm)
{
	struct pci_dev *pdev = mdm->pdev;
	int ret;

	if (!pdev)
		return -ENODEV;

	if (mdm->msi_requested)
		return 0;

	ret = pci_alloc_irq_vectors_affinity(pdev, SHANNON_MSI_COUNT,
					     SHANNON_MSI_COUNT, PCI_IRQ_MSI,
					     NULL);
	if (ret < SHANNON_MSI_COUNT) {
		dev_err(mdm->dev, "failed to allocate %d MSI vectors: %d\n",
			SHANNON_MSI_COUNT, ret);
		return ret < 0 ? ret : -ENOSPC;
	}

	mdm->msi_irq_base = pdev->irq;

	ret = request_irq(mdm->msi_irq_base, shannon_msi_msg_irq, IRQF_SHARED,
			  "mif_cp2ap_msg", mdm);
	if (ret) {
		dev_err(mdm->dev, "request_irq(msi0 %d) failed: %d\n",
			mdm->msi_irq_base, ret);
		goto err_alloc;
	}

	ret = request_irq(mdm->msi_irq_base + 1, shannon_msi_status_irq,
			  IRQF_SHARED, "mif_cp2ap_status", mdm);
	if (ret) {
		dev_err(mdm->dev, "request_irq(msi1 %d) failed: %d\n",
			mdm->msi_irq_base + 1, ret);
		goto err_msi0;
	}

	mdm->msi_requested = true;
	mdm->msi_enabled = true;
	return 0;

err_msi0:
	free_irq(mdm->msi_irq_base, mdm);
err_alloc:
	pci_free_irq_vectors(pdev);
	return ret;
}

void shannon_pcie_free_msis(struct shannon_modem *mdm)
{
	if (!mdm->msi_requested || !mdm->pdev)
		return;

	shannon_pcie_set_msi_irq(mdm, false);
	free_irq(mdm->msi_irq_base + 1, mdm);
	free_irq(mdm->msi_irq_base, mdm);
	pci_free_irq_vectors(mdm->pdev);
	mdm->msi_requested = false;
}

void shannon_pcie_set_msi_irq(struct shannon_modem *mdm, bool enable)
{
	if (!mdm->msi_requested)
		return;

	if (enable && !mdm->msi_enabled) {
		enable_irq(mdm->msi_irq_base);
		enable_irq(mdm->msi_irq_base + 1);
		mdm->msi_enabled = true;
	} else if (!enable && mdm->msi_enabled) {
		disable_irq(mdm->msi_irq_base);
		disable_irq(mdm->msi_irq_base + 1);
		mdm->msi_enabled = false;
	}
}

static void shannon_pcie_event_cb(struct exynos_pcie_notify *noti)
{
	struct pci_dev *pdev = noti->user;
	struct shannon_modem *mdm = pdev ? pci_get_drvdata(pdev) : NULL;
	int event = noti->event;

	if (!mdm)
		return;

	if (event & EXYNOS_PCIE_EVENT_LINKDOWN) {
		if (!READ_ONCE(mdm->link_up)) {
			exynos_pcie_set_perst_gpio(mdm->pcie_ch_num, 0);
			return;
		}
		mdm->linkdown_cnt_all++;
		if (mdm->linkdown_retry++ < SHANNON_PCIE_MAX_RETRIES) {
			dev_warn(mdm->dev, "PCIe linkdown retry %u/%u\n",
				 mdm->linkdown_retry, SHANNON_PCIE_MAX_RETRIES);
			queue_work(mdm->wq, &mdm->wakeup_work);
		} else {
			dev_err(mdm->dev, "PCIe linkdown retries exhausted\n");
			exynos_pcie_rc_dump_all_status(mdm->pcie_ch_num);
			shannon_trigger_cp_crash(mdm, CRASH_REASON_PCIE_LINKDOWN_ERROR,
						 "PCIe linkdown error");
		}
	} else if (event & EXYNOS_PCIE_EVENT_CPL_TIMEOUT) {
		mdm->cto_cnt_all++;
		if (mdm->cto_retry++ < SHANNON_PCIE_MAX_RETRIES) {
			dev_warn(mdm->dev, "PCIe CTO retry %u/%u\n",
				 mdm->cto_retry, SHANNON_PCIE_MAX_RETRIES);
			queue_work(mdm->wq, &mdm->wakeup_work);
		} else {
			dev_err(mdm->dev, "PCIe CTO retries exhausted\n");
			exynos_pcie_rc_dump_all_status(mdm->pcie_ch_num);
			shannon_trigger_cp_crash(mdm, CRASH_REASON_PCIE_CPL_TIMEOUT_ERROR,
						 "PCIe completion timeout");
		}
	} else if (event & EXYNOS_PCIE_EVENT_LINKDOWN_RECOVERY_FAIL) {
		dev_err(mdm->dev, "PCIe linkdown recovery failed\n");
		shannon_trigger_cp_crash(mdm, CRASH_REASON_PCIE_LINKDOWN_RECOVERY_FAILURE,
					 "PCIe linkdown recovery failure");
	}
}

static int shannon_pcie_probe(struct pci_dev *pdev,
			      const struct pci_device_id *ent)
{
	struct shannon_modem *mdm = container_of(pdev->driver,
						 struct shannon_modem, pci_drv);
	resource_size_t bar0_start, bar0_len;
	int ret;

	mdm->pdev = pdev;
	pci_set_drvdata(pdev, mdm);

	ret = pci_enable_device(pdev);
	if (ret) {
		dev_err(&pdev->dev, "pci_enable_device failed: %d\n", ret);
		return ret;
	}

	bar0_start = pci_resource_start(pdev, 0);
	bar0_len = pci_resource_len(pdev, 0);
	if (!bar0_start || mdm->pci_db_addr < bar0_start ||
	    (u64)mdm->pci_db_addr + SZ_4 > (u64)bar0_start + bar0_len) {
		dev_err(&pdev->dev,
			"doorbell 0x%x outside assigned BAR0 [%pa+%pa]\n",
			mdm->pci_db_addr, &bar0_start, &bar0_len);
		pci_disable_device(pdev);
		return -EINVAL;
	}

	mdm->db_bar0_val = (u32)bar0_start;

	mdm->doorbell_addr = devm_ioremap(&pdev->dev, mdm->pci_db_addr, SZ_4);
	if (!mdm->doorbell_addr) {
		dev_err(&pdev->dev, "failed to map BAR0 doorbell\n");
		pci_disable_device(pdev);
		return -ENOMEM;
	}

	pci_set_master(pdev);

	mdm->pcie_event.events = EXYNOS_PCIE_EVENT_LINKDOWN |
				 EXYNOS_PCIE_EVENT_CPL_TIMEOUT |
				 EXYNOS_PCIE_EVENT_LINKDOWN_RECOVERY_FAIL;
	mdm->pcie_event.user = pdev;
	mdm->pcie_event.mode = EXYNOS_PCIE_TRIGGER_CALLBACK;
	mdm->pcie_event.callback = shannon_pcie_event_cb;
	exynos_pcie_register_event(&mdm->pcie_event);

	return 0;
}

static void shannon_pcie_remove(struct pci_dev *pdev)
{
	struct shannon_modem *mdm = pci_get_drvdata(pdev);

	if (!mdm)
		return;

	exynos_pcie_deregister_event(&mdm->pcie_event);
	kfree(mdm->pci_saved);
	mdm->pci_saved = NULL;
	mdm->pci_rtos_saved = false;
	mdm->doorbell_addr = NULL;
	mdm->pdev = NULL;
	if (pci_is_enabled(pdev))
		pci_disable_device(pdev);
}

static int shannon_pcie_pm_suspend(struct device *dev)
{
	return 0;
}

static int shannon_pcie_pm_suspend_noirq(struct device *dev)
{
	struct pci_dev *pdev = to_pci_dev(dev);

	/*
	 * Link power and PCI config state are managed by the CP sleep/wake
	 * state machine. Mark state_saved so pci_pm_suspend_noirq() does not
	 * issue config reads over a powered-off link or force D3 during
	 * voice-call PCIe-on sleep.
	 */
	pdev->state_saved = true;
	return 0;
}

static int shannon_pcie_pm_resume_noirq(struct device *dev)
{
	return 0;
}

static int shannon_pcie_pm_resume(struct device *dev)
{
	return 0;
}

static const struct dev_pm_ops shannon_pcie_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(shannon_pcie_pm_suspend, shannon_pcie_pm_resume)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(shannon_pcie_pm_suspend_noirq,
				  shannon_pcie_pm_resume_noirq)
};

static const struct pci_device_id shannon_pci_ids[] = {
	{ PCI_DEVICE(PCI_VENDOR_ID_SAMSUNG, PCI_ANY_ID) },
	{ }
};
MODULE_DEVICE_TABLE(pci, shannon_pci_ids);

int shannon_pcie_register_ep(struct shannon_modem *mdm)
{
	if (mdm->pcie_registered)
		return 0;

	mdm->pci_drv.name = "shannon_pcie";
	mdm->pci_drv.id_table = shannon_pci_ids;
	mdm->pci_drv.probe = shannon_pcie_probe;
	mdm->pci_drv.remove = shannon_pcie_remove;
	mdm->pci_drv.driver.pm = pm_sleep_ptr(&shannon_pcie_pm_ops);

	return pci_register_driver(&mdm->pci_drv);
}

void shannon_pcie_unregister_ep(struct shannon_modem *mdm)
{
	if (!mdm->pcie_registered)
		return;

	shannon_pcie_free_msis(mdm);
	pci_unregister_driver(&mdm->pci_drv);
	mdm->pcie_registered = false;
}
