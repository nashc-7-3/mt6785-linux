// SPDX-License-Identifier: GPL-2.0-only
/* RMX3085 F.12 mono AW88264 (AW882xx ID 1852), 48 kHz I2S3. */
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <sound/soc.h>

#define AW_ID		0x00
#define AW_SYSST	0x01
#define AW_SYSINT	0x02
#define AW_SYSCTRL	0x04
#define AW_PWDN		BIT(0)
#define AW_SYSCTRL2	0x05
#define AW_MUTE		BIT(4)
#define AW_I2SCTRL	0x06
#define AW_I2SCFG1	0x07
#define AW_TXEN		BIT(0)
#define AW_VOLUME	0x0c
#define AW_TEMP		0x13
#define AW_VCALB	0x56
#define AW_EFRH		0x78
#define AW_EFRM1	0x7a
#define AW_LOCK		(BIT(4) | BIT(0))
/* Supply, boost overcurrent, output overcurrent and thermal faults. */
#define AW_FAULT	(BIT(14) | BIT(11) | BIT(3) | BIT(1))
#define AW_PROFILE	"aw88264/aw882xx_spk_reg.bin"
#define AW_PROFILE_CRC	0x7c9c3144U
#define AW_PROFILE_SIZE	144
#define AW_QUIET	15 /* 90 dB attenuation in 6 dB steps */
#define AW_PLAY		0  /* Match the stock DSP profile gain (reg 0x0c = 0x0064). */

struct aw88264 {
	struct device *dev;
	struct regmap *map;
	struct gpio_desc *reset;
	struct mutex lock;
	struct delayed_work monitor;
	u8 profile[AW_PROFILE_SIZE];
	unsigned int start_fails;
	bool loaded;
	bool active;
	bool fault;
};

static int aw88264_profile(struct aw88264 *aw)
{
	const struct firmware *fw;
	int ret;

	if (aw->fault)
		return -EIO;
	if (aw->loaded)
		return 0;
	/* Android mounts vendor after boot. Never wait for a userspace helper. */
	ret = request_firmware_direct(&fw, AW_PROFILE, aw->dev);
	if (ret)
		return ret;
	if (fw->size != sizeof(aw->profile) ||
	    (crc32_le(~0U, fw->data, fw->size) ^ ~0U) != AW_PROFILE_CRC) {
		dev_err(aw->dev, "rejecting unexpected RMX3085 speaker profile\n");
		aw->fault = true;
		ret = -EINVAL;
	} else {
		memcpy(aw->profile, fw->data, fw->size);
		aw->loaded = true;
	}
	release_firmware(fw);
	return ret;
}

static int aw88264_identify(struct aw88264 *aw)
{
	unsigned int id = 0;
	int attempt, ret;

	gpiod_set_value_cansleep(aw->reset, 1);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(aw->reset, 0);
	usleep_range(2000, 2500);
	/* The F.12 driver allows up to five chip-ID reads after reset. */
	for (attempt = 0; attempt < 5; ++attempt) {
		if (attempt)
			usleep_range(5000, 5500);
		ret = regmap_read(aw->map, AW_ID, &id);
		if (!ret && id == 0x1852)
			return 0;
		if (ret == -ETIMEDOUT)
			return ret;
	}
	if (!ret)
		dev_warn(aw->dev, "unexpected speaker chip ID %#x\n", id);
	return ret ?: -ENODEV;
}

static int aw88264_configure(struct aw88264 *aw)
{
	unsigned int trim_i, trim_v, offset;
	int ret;

	ret = aw88264_identify(aw);
	if (ret)
		return ret;
	ret = regmap_set_bits(aw->map, AW_SYSCTRL2, AW_MUTE);
	if (ret)
		return ret;
	for (offset = 0; offset < sizeof(aw->profile); offset += 4) {
		u16 reg = get_unaligned_le16(aw->profile + offset);
		u16 value = get_unaligned_le16(aw->profile + offset + 2);

		/* File words are little endian, register transfers big endian. */
		if (reg < 3 || reg > 0x70)
			return -EINVAL;
		switch (reg) {
		case AW_SYSCTRL:
			value |= AW_PWDN;
			break;
		case AW_SYSCTRL2:
			value |= AW_MUTE;
			break;
		case AW_I2SCTRL:
			if ((value & 0xcf) != 0xc8) /* 32-bit slots, 48 kHz */
				return -EINVAL;
			break;
		case AW_I2SCFG1:
			value &= ~AW_TXEN; /* No feedback data line on this board. */
			break;
		case AW_VOLUME:
			value = (value & 0xff) | (AW_QUIET << 12);
			break;
		case AW_VCALB:
			continue;
		}
		ret = regmap_write(aw->map, reg, value);
		if (ret)
			return ret;
	}

	ret = regmap_read(aw->map, AW_EFRM1, &trim_i);
	if (ret)
		return ret;
	ret = regmap_read(aw->map, AW_EFRH, &trim_v);
	if (ret)
		return ret;
	return regmap_write(aw->map, AW_VCALB,
			    8192 * (1000 + sign_extend32(trim_i, 9)) /
			    (1000 + sign_extend32(trim_v, 9)));
}

static int aw88264_check(struct aw88264 *aw)
{
	unsigned int status, temp;
	int deg, ret;

	ret = regmap_read(aw->map, AW_SYSST, &status);
	if (ret)
		return ret;
	if ((status & (AW_FAULT | AW_LOCK)) != AW_LOCK) {
		dev_warn(aw->dev, "speaker status fault: sysst=%#x\n", status);
		return -EIO;
	}
	ret = regmap_read(aw->map, AW_TEMP, &temp);
	if (ret)
		return ret;
	deg = sign_extend32(temp, 9);
	if (deg >= 80) {
		dev_warn(aw->dev, "speaker over-temperature: %d C\n", deg);
		return -ERANGE;
	}
	return 0;
}

static void aw88264_stop(struct aw88264 *aw)
{
	int step;

	if (aw->active && !aw->fault) {
		for (step = AW_PLAY + 1; step <= AW_QUIET; step++) {
			if (regmap_update_bits(aw->map, AW_VOLUME, 0xff00, step << 12))
				break;
			usleep_range(1400, 1600);
		}
	}
	regmap_set_bits(aw->map, AW_SYSCTRL2, AW_MUTE);
	regmap_set_bits(aw->map, AW_SYSCTRL, AW_PWDN);
	gpiod_set_value_cansleep(aw->reset, 1);
	aw->active = false;
}

static void aw88264_monitor(struct work_struct *work)
{
	struct aw88264 *aw = container_of(to_delayed_work(work), struct aw88264, monitor);
	int ret;

	guard(mutex)(&aw->lock);
	if (!aw->active)
		return;
	ret = aw88264_check(aw);
	if (ret) {
		/* Stop cleanly to protect hardware without permanently bricking speaker on transient glitches. */
		dev_err(aw->dev, "speaker fault %d, stopping playback\n", ret);
		aw88264_stop(aw);
		return;
	}
	schedule_delayed_work(&aw->monitor, msecs_to_jiffies(500));
}

static int aw88264_start(struct aw88264 *aw)
{
	unsigned int status;
	int step, ret;

	ret = aw88264_profile(aw);
	if (ret)
		return ret;
	ret = aw88264_configure(aw);
	if (ret)
		return ret;
	ret = regmap_clear_bits(aw->map, AW_SYSCTRL, AW_PWDN);
	if (ret)
		return ret;
	usleep_range(2000, 2500);
	ret = regmap_read_poll_timeout(aw->map, AW_SYSST, status,
				       (status & AW_LOCK) == AW_LOCK, 2000, 30000);
	if (ret)
		return ret;
	ret = aw88264_check(aw);
	if (ret)
		return ret;
	ret = regmap_read(aw->map, AW_SYSINT, &status);
	if (ret)
		return ret;
	ret = regmap_clear_bits(aw->map, AW_SYSCTRL2, AW_MUTE);
	if (ret)
		return ret;
	for (step = AW_QUIET - 1; step >= AW_PLAY; step--) {
		ret = regmap_update_bits(aw->map, AW_VOLUME, 0xff00, step << 12);
		if (ret)
			return ret;
		usleep_range(1400, 1600);
	}
	aw->start_fails = 0;
	aw->active = true;
	schedule_delayed_work(&aw->monitor, msecs_to_jiffies(500));
	return 0;
}

static int aw88264_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *k, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct aw88264 *aw = snd_soc_component_get_drvdata(component);
	int ret;

	guard(mutex)(&aw->lock);
	if (event == SND_SOC_DAPM_PRE_PMD) {
		cancel_delayed_work(&aw->monitor);
		if (aw->active)
			aw88264_stop(aw);
		return 0;
	}
	if (aw->active)
		return 0;
	ret = aw88264_start(aw);
	if (ret) {
		/* Hold reset on error; only permanently latch off after repeated start failures. */
		gpiod_set_value_cansleep(aw->reset, 1);
		if (++aw->start_fails >= 5) {
			aw->fault = true;
			dev_err(aw->dev, "speaker start failed (%d) %u times, disabling\n",
				ret, aw->start_fails);
		} else {
			dev_warn(aw->dev, "speaker start failed (%d), held in reset\n", ret);
		}
	}
	return ret;
}

static int aw88264_available(struct snd_kcontrol *k, struct snd_ctl_elem_value *value)
{
	struct snd_soc_component *component = snd_kcontrol_chip(k);
	struct aw88264 *aw = snd_soc_component_get_drvdata(component);

	guard(mutex)(&aw->lock);
	value->value.integer.value[0] = !aw88264_profile(aw);
	return 0;
}

static const struct snd_kcontrol_new aw88264_controls[] = {
	SOC_SINGLE_BOOL_EXT_ACC("AW88264 Available", 0, aw88264_available, NULL,
				SNDRV_CTL_ELEM_ACCESS_READ | SNDRV_CTL_ELEM_ACCESS_VOLATILE),
};

static const struct snd_soc_dapm_widget aw88264_widgets[] = {
	SND_SOC_DAPM_AIF_IN_E("AW88264 RX", "AW88264 Playback", 0, SND_SOC_NOPM, 0, 0,
			      aw88264_event, SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("AW88264 Speaker"),
};

static const struct snd_soc_dapm_route aw88264_routes[] = {
	{ "AW88264 Speaker", NULL, "AW88264 RX" },
};

static const struct snd_soc_component_driver aw88264_component = {
	.controls = aw88264_controls,
	.num_controls = ARRAY_SIZE(aw88264_controls),
	.dapm_widgets = aw88264_widgets,
	.num_dapm_widgets = ARRAY_SIZE(aw88264_widgets),
	.dapm_routes = aw88264_routes,
	.num_dapm_routes = ARRAY_SIZE(aw88264_routes),
};

static struct snd_soc_dai_driver aw88264_dai = {
	.name = "aw88264-aif",
	.playback = {
		.stream_name = "AW88264 Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S32_LE,
	},
};

static const struct regmap_config aw88264_map = {
	.reg_bits = 8,
	.val_bits = 16,
	.val_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = AW_EFRM1,
};

static int aw88264_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct i2c_client *amp = client;
	struct aw88264 *aw;
	int ret;

	aw = devm_kzalloc(dev, sizeof(*aw), GFP_KERNEL);
	if (!aw)
		return -ENOMEM;
	aw->dev = dev;
	mutex_init(&aw->lock);
	INIT_DELAYED_WORK(&aw->monitor, aw88264_monitor);
	i2c_set_clientdata(client, aw);
	aw->map = devm_regmap_init_i2c(client, &aw88264_map);
	if (IS_ERR(aw->map))
		return PTR_ERR(aw->map);
	aw->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(aw->reset))
		return dev_err_probe(dev, PTR_ERR(aw->reset), "no reset line\n");
	ret = aw88264_identify(aw);
	gpiod_set_value_cansleep(aw->reset, 1);
	/* The RMX3085 F.12 overlay describes both address straps for the
	 * mono speaker. They share one reset line and one audio route.
	 */
	if ((ret == -ENXIO || ret == -ETIMEDOUT) && client->addr == 0x34) {
		dev_info(dev, "Speaker address %#x unavailable (%d), trying 0x35\n",
			 client->addr, ret);
		amp = devm_i2c_new_dummy_device(dev, client->adapter, 0x35);
		if (IS_ERR(amp))
			return dev_err_probe(dev, PTR_ERR(amp), "Cannot reserve alternate speaker address\n");
		aw->map = devm_regmap_init_i2c(amp, &aw88264_map);
		if (IS_ERR(aw->map))
			return PTR_ERR(aw->map);
		ret = aw88264_identify(aw);
		gpiod_set_value_cansleep(aw->reset, 1);
	}
	if (ret)
		return dev_err_probe(dev, ret, "AW88264 not detected\n");
	dev_info(dev, "AW88264 mono speaker detected (1852) at %#x\n", amp->addr);
	return devm_snd_soc_register_component(dev, &aw88264_component, &aw88264_dai, 1);
}

static void aw88264_shutdown(struct i2c_client *client)
{
	struct aw88264 *aw = i2c_get_clientdata(client);

	mutex_lock(&aw->lock);
	if (aw->active)
		aw88264_stop(aw);
	aw->fault = true;
	mutex_unlock(&aw->lock);
	cancel_delayed_work_sync(&aw->monitor);
}

static const struct of_device_id aw88264_ids[] = {
	{ .compatible = "realme,rmx3085-aw88264" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw88264_ids);

static struct i2c_driver aw88264_driver = {
	.driver = {
		.name = "aw88264",
		.of_match_table = aw88264_ids,
	},
	.probe = aw88264_probe,
	.remove = aw88264_shutdown,
	.shutdown = aw88264_shutdown,
};
module_i2c_driver(aw88264_driver);

MODULE_DESCRIPTION("Realme 8 Awinic AW88264 speaker amplifier");
MODULE_FIRMWARE(AW_PROFILE);
MODULE_LICENSE("GPL");
