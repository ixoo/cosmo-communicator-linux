/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MD1_DATA_H
#define MD1_DATA_H

#include <linux/err.h>

struct platform_device;
struct regmap;
struct md1_data;

/* the largest packet either side may send, and the buffer for one */
#define MD1_DATA_BUF	3584
#define MD1_DATA_MTU	(MD1_DATA_BUF - 16)

struct md1_data *md1_data_probe(struct platform_device *pdev,
				struct regmap *infra);
void md1_data_remove(struct md1_data *data);
void md1_data_reset(struct md1_data *data);
int md1_data_start(struct md1_data *data);
void md1_data_stop(struct md1_data *data);
void md1_data_clear(struct md1_data *data);
void md1_data_suspend(struct md1_data *data);
void md1_data_restore(struct md1_data *data);
void md1_data_resume(struct md1_data *data);

#endif
