// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6359 LDO-driven linear/ERM vibrator driver for MediaTek AIDL vibrator HAL
 */

#include <linux/hrtimer.h>
#include <linux/ktime.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#define VIBRATOR_MAX_DURATION_MS	10000U
#define VIBRATOR_DEFAULT_DURATION_MS	30U

struct mt6359_vibrator {
	struct led_classdev cdev;
	struct regulator *vdd;
	struct hrtimer timer;
	struct work_struct work;
	struct mutex lock;
	unsigned int duration_ms;
	bool state_req;
	bool target_on;
	bool enabled;
};

static struct mt6359_vibrator *to_mt6359_vib(struct device *dev)
{
	return container_of(dev_get_drvdata(dev), struct mt6359_vibrator, cdev);
}

static int mt6359_vib_set_hw(struct mt6359_vibrator *vib, bool on)
{
	int ret = 0;

	mutex_lock(&vib->lock);
	if (on == vib->enabled)
		goto out_unlock;

	if (on)
		ret = regulator_enable(vib->vdd);
	else
		ret = regulator_disable(vib->vdd);

	if (!ret)
		vib->enabled = on;

out_unlock:
	mutex_unlock(&vib->lock);
	return ret;
}

static void mt6359_vib_work(struct work_struct *work)
{
	struct mt6359_vibrator *vib = container_of(work, struct mt6359_vibrator, work);

	mt6359_vib_set_hw(vib, READ_ONCE(vib->target_on));
}

static enum hrtimer_restart mt6359_vib_timer_cb(struct hrtimer *timer)
{
	struct mt6359_vibrator *vib = container_of(timer, struct mt6359_vibrator, timer);

	WRITE_ONCE(vib->target_on, false);
	schedule_work(&vib->work);
	return HRTIMER_NORESTART;
}

static void mt6359_vib_start_timed(struct mt6359_vibrator *vib, unsigned int ms)
{
	hrtimer_cancel(&vib->timer);
	ms = clamp(ms, 1U, VIBRATOR_MAX_DURATION_MS);
	WRITE_ONCE(vib->target_on, true);
	schedule_work(&vib->work);
	hrtimer_start(&vib->timer, ms_to_ktime(ms), HRTIMER_MODE_REL);
}

static void mt6359_vib_stop(struct mt6359_vibrator *vib)
{
	hrtimer_cancel(&vib->timer);
	WRITE_ONCE(vib->target_on, false);
	schedule_work(&vib->work);
}

static int mt6359_vib_brightness_set(struct led_classdev *cdev,
				     enum led_brightness value)
{
	struct mt6359_vibrator *vib = container_of(cdev, struct mt6359_vibrator, cdev);

	hrtimer_cancel(&vib->timer);
	cancel_work_sync(&vib->work);
	WRITE_ONCE(vib->target_on, value != LED_OFF);
	return mt6359_vib_set_hw(vib, value != LED_OFF);
}

static ssize_t state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mt6359_vibrator *vib = to_mt6359_vib(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(vib->state_req) ? 1 : 0);
}

static ssize_t state_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t len)
{
	struct mt6359_vibrator *vib = to_mt6359_vib(dev);
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;

	WRITE_ONCE(vib->state_req, val != 0);
	if (!val)
		mt6359_vib_stop(vib);

	return len;
}
static DEVICE_ATTR_RW(state);

static ssize_t duration_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mt6359_vibrator *vib = to_mt6359_vib(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(vib->duration_ms));
}

static ssize_t duration_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t len)
{
	struct mt6359_vibrator *vib = to_mt6359_vib(dev);
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;

	if (val)
		WRITE_ONCE(vib->duration_ms, min(val, VIBRATOR_MAX_DURATION_MS));

	return len;
}
static DEVICE_ATTR_RW(duration);

static ssize_t activate_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct mt6359_vibrator *vib = to_mt6359_vib(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(vib->target_on) ? 1 : 0);
}

static ssize_t activate_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t len)
{
	struct mt6359_vibrator *vib = to_mt6359_vib(dev);
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;

	if (val)
		mt6359_vib_start_timed(vib, READ_ONCE(vib->duration_ms));
	else
		mt6359_vib_stop(vib);

	return len;
}
static DEVICE_ATTR_RW(activate);

static struct attribute *mt6359_vib_attrs[] = {
	&dev_attr_state.attr,
	&dev_attr_duration.attr,
	&dev_attr_activate.attr,
	NULL,
};
ATTRIBUTE_GROUPS(mt6359_vib);

static int mt6359_vib_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6359_vibrator *vib;

	vib = devm_kzalloc(dev, sizeof(*vib), GFP_KERNEL);
	if (!vib)
		return -ENOMEM;

	vib->vdd = devm_regulator_get(dev, "vibr");
	if (IS_ERR(vib->vdd))
		return dev_err_probe(dev, PTR_ERR(vib->vdd), "failed to get vibr regulator\n");

	mutex_init(&vib->lock);
	INIT_WORK(&vib->work, mt6359_vib_work);
	hrtimer_setup(&vib->timer, mt6359_vib_timer_cb, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	vib->duration_ms = VIBRATOR_DEFAULT_DURATION_MS;

	vib->cdev.name = "vibrator";
	vib->cdev.max_brightness = LED_FULL;
	vib->cdev.brightness_set_blocking = mt6359_vib_brightness_set;
	vib->cdev.groups = mt6359_vib_groups;

	platform_set_drvdata(pdev, vib);

	return devm_led_classdev_register(dev, &vib->cdev);
}

static void mt6359_vib_remove(struct platform_device *pdev)
{
	struct mt6359_vibrator *vib = platform_get_drvdata(pdev);

	hrtimer_cancel(&vib->timer);
	cancel_work_sync(&vib->work);
	mt6359_vib_set_hw(vib, false);
}

static const struct of_device_id mt6359_vib_of_match[] = {
	{ .compatible = "mediatek,vibrator" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6359_vib_of_match);

static struct platform_driver mt6359_vib_driver = {
	.driver = {
		.name = "mt6359-vibrator",
		.of_match_table = mt6359_vib_of_match,
	},
	.probe = mt6359_vib_probe,
	.remove = mt6359_vib_remove,
};
module_platform_driver(mt6359_vib_driver);

MODULE_DESCRIPTION("MT6359 LDO vibrator driver");
MODULE_LICENSE("GPL");
