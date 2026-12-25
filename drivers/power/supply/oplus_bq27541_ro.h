/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __OPLUS_BQ27541_RO_H__
#define __OPLUS_BQ27541_RO_H__

struct oplus_bq27541_data {
	int soc;	/* 0..100 % */
	int volt_uv;	/* uV */
	int curr_ua;	/* uA, positive = charging */
	int temp_dc;	/* 0.1 deg C */
	int rm_uah;	/* uAh */
	int fcc_uah;	/* uAh */
	bool temp_valid;
	bool rm_valid;
	bool fcc_valid;
};

int oplus_bq27541_ro_read(struct oplus_bq27541_data *out);

#endif /* __OPLUS_BQ27541_RO_H__ */
