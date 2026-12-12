// SPDX-License-Identifier: GPL-2.0-only
/*
 * es8328-i2c.c  --  ES8328 ALSA SoC I2C Audio driver
 *
 * Copyright 2014 Sutajio Ko-Usagi PTE LTD
 *
 * Author: Sean Cross <xobs@kosagi.com>
 */

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/regmap.h>

#include <sound/soc.h>

#include "es8328.h"

static const enum es8328_type es8328_type_es8328 = ES8328_TYPE_ES8328;
static const enum es8328_type es8328_type_es8388 = ES8328_TYPE_ES8388;

static const struct i2c_device_id es8328_id[] = {
	{ .name = "es8328", .driver_data = (kernel_ulong_t)&es8328_type_es8328 },
	{ .name = "es8388", .driver_data = (kernel_ulong_t)&es8328_type_es8388 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, es8328_id);

static const struct of_device_id es8328_of_match[] = {
	{ .compatible = "everest,es8328", .data = &es8328_type_es8328 },
	{ .compatible = "everest,es8388", .data = &es8328_type_es8388 },
	{ }
};
MODULE_DEVICE_TABLE(of, es8328_of_match);

static int es8328_i2c_probe(struct i2c_client *i2c)
{
	const enum es8328_type *type = i2c_get_match_data(i2c);

	return es8328_probe(&i2c->dev,
			    devm_regmap_init_i2c(i2c, &es8328_regmap_config),
			    type ? *type : ES8328_TYPE_ES8328);
}

static struct i2c_driver es8328_i2c_driver = {
	.driver = {
		.name		= "es8328",
		.of_match_table = es8328_of_match,
	},
	.probe = es8328_i2c_probe,
	.id_table = es8328_id,
};

module_i2c_driver(es8328_i2c_driver);

MODULE_DESCRIPTION("ASoC ES8328 audio CODEC I2C driver");
MODULE_AUTHOR("Sean Cross <xobs@kosagi.com>");
MODULE_LICENSE("GPL");
