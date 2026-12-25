// SPDX-License-Identifier: GPL-2.0-only
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>

#define FAN53870_PRODUCT_ID 0x00
#define FAN53870_ENABLE 0x03
#define FAN53870_VOUT_BASE 0x04
#define FAN53870_ID 0x01

static const struct regulator_ops fan53870_ops = {
	.list_voltage = regulator_list_voltage_linear_range,
	.map_voltage = regulator_map_voltage_linear_range,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
};

/*
 * Selector values are from the RMX3085 stock fan53870 driver in
 * drivers/misc/mediatek/pmic/pmic_ldo_set/fan53870.c.
 */
static const struct linear_range fan53870_digital[] = {
	REGULATOR_LINEAR_RANGE(800000, 0x63, 0xbb, 8000),
};

static const struct linear_range fan53870_analog[] = {
	REGULATOR_LINEAR_RANGE(1500000, 0x10, 0xf1, 8000),
};

#define FAN53870_LDO(_num, _ranges) {				\
	.name = "ldo" #_num,					\
	.of_match = "ldo" #_num,					\
	.regulators_node = "regulators",				\
	.id = _num - 1,						\
	.ops = &fan53870_ops,					\
	.type = REGULATOR_VOLTAGE,				\
	.owner = THIS_MODULE,					\
	.n_voltages = 256,					\
	.linear_ranges = _ranges,				\
	.n_linear_ranges = ARRAY_SIZE(_ranges),			\
	.vsel_reg = FAN53870_VOUT_BASE + _num - 1,		\
	.vsel_mask = 0xff,					\
	.enable_reg = FAN53870_ENABLE,				\
	.enable_mask = BIT(_num - 1),				\
}

static const struct regulator_desc fan53870_ldos[] = {
	FAN53870_LDO(1, fan53870_digital),
	FAN53870_LDO(2, fan53870_digital),
	FAN53870_LDO(3, fan53870_analog),
	FAN53870_LDO(4, fan53870_analog),
	FAN53870_LDO(5, fan53870_analog),
	FAN53870_LDO(6, fan53870_analog),
	FAN53870_LDO(7, fan53870_analog),
};

static const struct regmap_config fan53870_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x0e,
};

static int fan53870_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct regulator_config config = { .dev = dev };
	struct gpio_desc *enable;
	unsigned int id;
	int ret;

	enable = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_HIGH);
	if (IS_ERR(enable))
		return dev_err_probe(dev, PTR_ERR(enable), "cannot enable regulator chip\n");
	if (enable)
		usleep_range(1000, 2000);

	config.regmap = devm_regmap_init_i2c(client, &fan53870_regmap);
	if (IS_ERR(config.regmap))
		return PTR_ERR(config.regmap);

	ret = regmap_read(config.regmap, FAN53870_PRODUCT_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read product ID\n");
	if (id != FAN53870_ID)
		return dev_err_probe(dev, -ENODEV, "unexpected product ID %#x\n", id);

	struct device_node *regulators __free(device_node) =
		of_get_child_by_name(dev->of_node, "regulators");

	for (unsigned int i = 0; i < ARRAY_SIZE(fan53870_ldos); i++) {
		const struct regulator_desc *desc = &fan53870_ldos[i];
		struct device_node *node __free(device_node) =
			of_get_available_child_by_name(regulators, desc->of_match);
		const struct linear_range *range = desc->linear_ranges;
		struct regulator_dev *rdev;
		unsigned int en = 0, vsel = 0;

		if (!node)
			continue;

		/*
		 * Disabled LDOs can hold reset selectors below min_sel (e.g. 0x00),
		 * which makes regulator_list_voltage_linear_range() fail with
		 * -EINVAL during machine_constraints_voltage(). Seed min_sel before
		 * registering so core applies the DT constraint voltage cleanly.
		 */
		ret = regmap_read(config.regmap, FAN53870_ENABLE, &en);
		if (ret)
			return dev_err_probe(dev, ret, "cannot read enable state\n");

		if (!(en & desc->enable_mask)) {
			ret = regmap_read(config.regmap, desc->vsel_reg, &vsel);
			if (ret)
				return dev_err_probe(dev, ret, "cannot read %s voltage\n",
						     desc->name);
			vsel &= desc->vsel_mask;
			if (vsel < range->min_sel || vsel > range->max_sel) {
				ret = regmap_update_bits(config.regmap, desc->vsel_reg,
							 desc->vsel_mask, range->min_sel);
				if (ret)
					return dev_err_probe(dev, ret,
							     "cannot initialize %s voltage\n",
							     desc->name);
			}
		}

		rdev = devm_regulator_register(dev, desc, &config);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev), "cannot register %s\n",
					     desc->name);
	}

	return 0;
}

static const struct of_device_id fan53870_of_match[] = {
	{ .compatible = "onnn,fan53870" },
	{ }
};
MODULE_DEVICE_TABLE(of, fan53870_of_match);

static struct i2c_driver fan53870_driver = {
	.probe = fan53870_probe,
	.driver = {
		.name = "fan53870",
		.of_match_table = fan53870_of_match,
	},
};
module_i2c_driver(fan53870_driver);

MODULE_DESCRIPTION("ON Semiconductor FAN53870 regulator driver");
MODULE_LICENSE("GPL");
