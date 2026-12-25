// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal read-only I2C driver for Oplus/Realme RMX3085 (20730) external fuel
 * gauge (bq27541 / bq27411 / zy0602 / zy0603) at 0x55 on i2c7.
 *
 * Register maps and device-type detection match the official vendor driver
 * oplus_bq27541.{c,h}. Never writes flash/data memory, never unseals/resets.
 * Exposes readings to mt6359_gauge so Android keeps using the existing
 * mt6359_fg power_supply node with no competing BATTERY supply or SELinux churn.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>

#include "oplus_bq27541_ro.h"

#define BQ_REG_CNTL			0x00
#define BQ_SUBCMD_DEVICE_TYPE		0x0001
#define BQ_SUBCMD_FW_VER		0x0002

#define DEV_TYPE_BQ27541		0x0541
#define DEV_TYPE_BQ27411		0x0421
#define DEV_TYPE_BQ28Z610		0xffa5
#define DEV_TYPE_ZY0602			0x0602
#define DEV_TYPE_ZY0603			0xa5ff

#define ZERO_C_IN_TENTH_KELVIN		2731
#define CACHE_TTL_JIFFIES		HZ

struct bq_regs {
	u8 temp;
	u8 volt;
	u8 flags;
	u8 rm;
	u8 fcc;
	u8 ai;
	u8 soc;
};

struct oplus_bq_ro {
	struct i2c_client *client;
	struct mutex lock;
	struct bq_regs regs;
	u16 dev_type;
	u16 fw_ver;
	struct oplus_bq27541_data cache;
	unsigned long cache_jiffies;
	bool cache_valid;
};

static struct oplus_bq_ro *g_bq;
static DEFINE_MUTEX(g_bq_ptr_lock);

static int bq_read_word(struct i2c_client *client, u8 reg, u16 *val)
{
	int ret, tries;

	for (tries = 0; tries < 3; tries++) {
		ret = i2c_smbus_read_word_data(client, reg);
		if (ret >= 0) {
			*val = (u16)ret;
			return 0;
		}
		usleep_range(5000, 6000);
	}
	return ret;
}

static int bq_read_subcmd(struct i2c_client *client, u16 subcmd, u16 *val)
{
	int ret;

	ret = i2c_smbus_write_word_data(client, BQ_REG_CNTL, subcmd);
	if (ret < 0)
		return ret;
	usleep_range(100, 200);
	return bq_read_word(client, BQ_REG_CNTL, val);
}

static int bq_sample_locked(struct oplus_bq_ro *bq, struct oplus_bq27541_data *out)
{
	u16 raw_soc = 0, raw_volt = 0, raw_temp = 0, raw_ai = 0;
	u16 raw_rm = 0, raw_fcc = 0;
	int ret, temp_dc;

	ret = bq_read_word(bq->client, bq->regs.soc, &raw_soc);
	if (ret)
		return ret;
	ret = bq_read_word(bq->client, bq->regs.volt, &raw_volt);
	if (ret)
		return ret;
	if (raw_soc > 100 || raw_volt < 2800 || raw_volt > 4600)
		return -ERANGE;

	memset(out, 0, sizeof(*out));
	out->soc = raw_soc;
	out->volt_uv = (int)raw_volt * 1000;

	if (!bq_read_word(bq->client, bq->regs.ai, &raw_ai))
		out->curr_ua = (int)(s16)raw_ai * 1000;

	if (!bq_read_word(bq->client, bq->regs.temp, &raw_temp)) {
		temp_dc = (int)raw_temp - ZERO_C_IN_TENTH_KELVIN;
		if (temp_dc >= -100 && temp_dc <= 600) {
			out->temp_dc = temp_dc;
			out->temp_valid = true;
		}
	}

	if (!bq_read_word(bq->client, bq->regs.fcc, &raw_fcc) &&
	    raw_fcc >= 1000 && raw_fcc <= 8000) {
		out->fcc_uah = (int)raw_fcc * 1000;
		out->fcc_valid = true;
	}

	if (!bq_read_word(bq->client, bq->regs.rm, &raw_rm) && raw_rm <= 8000) {
		out->rm_uah = (int)raw_rm * 1000;
		out->rm_valid = true;
	}

	return 0;
}

int oplus_bq27541_ro_read(struct oplus_bq27541_data *out)
{
	struct oplus_bq_ro *bq;
	int ret;

	mutex_lock(&g_bq_ptr_lock);
	bq = g_bq;
	if (!bq) {
		mutex_unlock(&g_bq_ptr_lock);
		return -ENODEV;
	}
	mutex_lock(&bq->lock);
	mutex_unlock(&g_bq_ptr_lock);

	if (bq->cache_valid &&
	    time_before(jiffies, bq->cache_jiffies + CACHE_TTL_JIFFIES)) {
		*out = bq->cache;
		mutex_unlock(&bq->lock);
		return 0;
	}

	ret = bq_sample_locked(bq, out);
	if (!ret) {
		bq->cache = *out;
		bq->cache_jiffies = jiffies;
		bq->cache_valid = true;
	}
	mutex_unlock(&bq->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(oplus_bq27541_ro_read);

static int oplus_bq27541_ro_probe(struct i2c_client *client)
{
	struct oplus_bq_ro *bq;
	struct oplus_bq27541_data d;
	u16 dev_type = 0, fw_ver = 0, flags = 0;
	u16 fcc_alt = 0;
	int ret;

	bq = devm_kzalloc(&client->dev, sizeof(*bq), GFP_KERNEL);
	if (!bq)
		return -ENOMEM;

	bq->client = client;
	mutex_init(&bq->lock);
	i2c_set_clientdata(client, bq);

	ret = bq_read_subcmd(client, BQ_SUBCMD_DEVICE_TYPE, &dev_type);
	if (ret) {
		dev_warn(&client->dev, "failed to read DEVICE_TYPE: %d\n", ret);
		return ret;
	}
	bq_read_subcmd(client, BQ_SUBCMD_FW_VER, &fw_ver);

	bq->dev_type = dev_type;
	bq->fw_ver = fw_ver;

	if (dev_type == DEV_TYPE_BQ27411) {
		bq->regs.temp = 0x02;
		bq->regs.volt = 0x04;
		bq->regs.flags = 0x06;
		bq->regs.rm = 0x0c;
		bq->regs.fcc = 0x2c;
		bq->regs.ai = 0x10;
		bq->regs.soc = 0x1c;
	} else {
		bq->regs.temp = 0x06;
		bq->regs.volt = 0x08;
		bq->regs.flags = 0x0a;
		bq->regs.rm = 0x10;
		bq->regs.fcc = 0x12;
		bq->regs.ai = (dev_type == DEV_TYPE_BQ28Z610 ||
			       dev_type == DEV_TYPE_ZY0603) ? 0x0c : 0x14;
		bq->regs.soc = 0x2c;
	}

	bq_read_word(client, bq->regs.flags, &flags);
	if (dev_type == DEV_TYPE_BQ27411)
		bq_read_word(client, 0x0e, &fcc_alt);

	ret = bq_sample_locked(bq, &d);
	if (ret) {
		dev_warn(&client->dev,
			 "dev_type=0x%04x fw=0x%04x flags=0x%04x sample failed: %d\n",
			 dev_type, fw_ver, flags, ret);
		return ret;
	}

	bq->cache = d;
	bq->cache_jiffies = jiffies;
	bq->cache_valid = true;

	mutex_lock(&g_bq_ptr_lock);
	g_bq = bq;
	mutex_unlock(&g_bq_ptr_lock);

	dev_info(&client->dev,
		 "oplus_bq27541_ro: dev_type=0x%04x fw=0x%04x soc=%d%% volt=%dmV cur=%dmA temp=%d.%dC(%d) rm=%dmAh fcc=%dmAh fcc0e=%u flags=0x%04x\n",
		 dev_type, fw_ver, d.soc, d.volt_uv / 1000, d.curr_ua / 1000,
		 d.temp_dc / 10, abs(d.temp_dc % 10), d.temp_valid,
		 d.rm_uah / 1000, d.fcc_uah / 1000, fcc_alt, flags);
	return 0;
}

static void oplus_bq27541_ro_remove(struct i2c_client *client)
{
	struct oplus_bq_ro *bq = i2c_get_clientdata(client);

	mutex_lock(&g_bq_ptr_lock);
	if (g_bq == bq)
		g_bq = NULL;
	mutex_unlock(&g_bq_ptr_lock);
}

static const struct of_device_id oplus_bq27541_ro_of_match[] = {
	{ .compatible = "oplus,bq27541-battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, oplus_bq27541_ro_of_match);

static const struct i2c_device_id oplus_bq27541_ro_id[] = {
	{ "bq27541-battery", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, oplus_bq27541_ro_id);

static struct i2c_driver oplus_bq27541_ro_driver = {
	.driver = {
		.name = "oplus-bq27541-ro",
		.of_match_table = oplus_bq27541_ro_of_match,
	},
	.probe = oplus_bq27541_ro_probe,
	.remove = oplus_bq27541_ro_remove,
	.id_table = oplus_bq27541_ro_id,
};
module_i2c_driver(oplus_bq27541_ro_driver);

MODULE_DESCRIPTION("Read-only Oplus/RMX3085 BQ27541/BQ27411 fuel gauge driver");
MODULE_LICENSE("GPL");
