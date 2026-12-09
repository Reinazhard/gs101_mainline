/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Google LWIS Anchorage Platform-Specific Functions
 *
 * Copyright (c) 2020 Google, LLC
 */

#ifndef LWIS_PLATFORM_ANCHORAGE_H_
#define LWIS_PLATFORM_ANCHORAGE_H_

#include <linux/mutex.h>
#include <soc/google/exynos_pm_qos.h>

struct lwis_platform {
	struct mutex qos_lock;
	struct exynos_pm_qos_request pm_qos_int_cam;
	struct exynos_pm_qos_request pm_qos_int;
	struct exynos_pm_qos_request pm_qos_cam;
	struct exynos_pm_qos_request pm_qos_mem;
	struct exynos_pm_qos_request pm_qos_tnr;
	bool bts_scenario_active;
	/* struct exynos_pm_qos_request pm_qos_hpg; */
};

#endif /* LWIS_PLATFORM_ANCHORAGE_H_ */
