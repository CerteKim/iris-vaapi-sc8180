/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef IRIS_SC8180X_H
#define IRIS_SC8180X_H
#include <linux/types.h>
struct device;
struct iris_core;
struct platform_device;
bool iris_sc8180x_device(struct device *dev);
int iris_sc8180x_probe(struct platform_device *pdev);
int iris_sc8180x_suspend(struct device *dev);
int iris_sc8180x_system_suspend(struct device *dev);
void iris_sc8180x_system_resume(struct device *dev);
int iris_sc8180x_boot_if_needed(struct iris_core *core);
void iris_sc8180x_remove(struct platform_device *pdev);
#endif
