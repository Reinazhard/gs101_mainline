// SPDX-License-Identifier: GPL-2.0
/*
 * Shannon CP thermal zone platform driver for GS101.
 * Exposes the 9 DT-configured baseband/RF thermal zones and accepts
 * millidegree Celsius updates pushed by userspace RIL via cp_temp.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

#define SHANNON_MAX_CP_SENSORS	9

struct shannon_cp_sensor {
	struct thermal_zone_device *tzd;
	bool valid;
	int temp;
};

struct shannon_cp_thermal {
	u32 num_sensors;
	struct shannon_cp_sensor sensors[SHANNON_MAX_CP_SENSORS];
};

static ssize_t cp_temp_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct shannon_cp_thermal *tm = dev_get_drvdata(dev);
	struct shannon_cp_sensor *s;
	int trigger, temp;
	u32 index;

	if (!tm)
		return -EINVAL;

	if (sscanf(buf, "%u %d %d", &index, &trigger, &temp) != 3)
		return -EINVAL;

	if (index >= tm->num_sensors)
		return -EINVAL;

	s = &tm->sensors[index];
	WRITE_ONCE(s->temp, temp);
	if (!READ_ONCE(s->valid)) {
		WRITE_ONCE(s->valid, true);
		if (s->tzd)
			thermal_zone_device_enable(s->tzd);
	}

	if (trigger && s->tzd)
		thermal_zone_device_update(s->tzd, THERMAL_EVENT_UNSPECIFIED);

	return count;
}
static DEVICE_ATTR_WO(cp_temp);

static struct attribute *shannon_cp_temp_attrs[] = {
	&dev_attr_cp_temp.attr,
	NULL,
};
ATTRIBUTE_GROUPS(shannon_cp_temp);

static int shannon_cp_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct shannon_cp_sensor *s = thermal_zone_device_priv(tz);

	if (!s || !READ_ONCE(s->valid))
		return -EINVAL;

	*temp = READ_ONCE(s->temp);
	return 0;
}

static const struct thermal_zone_device_ops shannon_cp_tz_ops = {
	.get_temp = shannon_cp_get_temp,
};

static int shannon_thermal_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct shannon_cp_thermal *tm;
	unsigned int i;
	int ret;

	tm = devm_kzalloc(dev, sizeof(*tm), GFP_KERNEL);
	if (!tm)
		return -ENOMEM;

	ret = of_property_read_u32(dev->of_node, "num_sensors", &tm->num_sensors);
	if (ret || !tm->num_sensors || tm->num_sensors > SHANNON_MAX_CP_SENSORS) {
		dev_err(dev, "invalid num_sensors in DT\n");
		return -EINVAL;
	}

	platform_set_drvdata(pdev, tm);

	for (i = 0; i < tm->num_sensors; i++) {
		struct thermal_zone_device *tzd;

		tzd = devm_thermal_of_zone_register(dev, i, &tm->sensors[i],
						    &shannon_cp_tz_ops);
		if (IS_ERR(tzd)) {
			dev_warn(dev, "failed to register CP thermal zone %u: %ld\n",
				 i, PTR_ERR(tzd));
			continue;
		}
		tm->sensors[i].tzd = tzd;
		thermal_zone_device_disable(tzd);
	}

	return 0;
}

static const struct of_device_id shannon_thermal_of_match[] = {
	{ .compatible = "google,gs101-cp-thermal" },
	{ }
};
MODULE_DEVICE_TABLE(of, shannon_thermal_of_match);

static struct platform_driver shannon_thermal_driver = {
	.probe = shannon_thermal_probe,
	.driver = {
		.name = "gs101-cp-thermal-zone",
		.of_match_table = shannon_thermal_of_match,
		.dev_groups = shannon_cp_temp_groups,
	},
};
module_platform_driver(shannon_thermal_driver);

MODULE_DESCRIPTION("Samsung Shannon CP Thermal Zone Driver");
MODULE_LICENSE("GPL");
