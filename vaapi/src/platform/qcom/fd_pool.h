// SPDX-License-Identifier: GPL-2.0-or-later
#ifndef IRIS_FD_POOL_H
#define IRIS_FD_POOL_H

#include <stdbool.h>

char *iris_fd_pool_device(void);
int iris_fd_pool_supports(const char *device, unsigned int output,
			  unsigned int capture, bool recycle);
int iris_fd_pool_take(const char *device, bool exported_output);
bool iris_fd_pool_cpu_output2(unsigned int output, unsigned int capture,
			      unsigned int width, unsigned int height);
bool iris_fd_pool_ubwc_output(unsigned int output, unsigned int capture,
			      unsigned int width, unsigned int height);
int iris_fd_pool_export_mode(int fd);
void iris_fd_pool_set_export_mode(int fd, int mode);
bool iris_fd_pool_export_enabled(int fd);
void iris_fd_pool_mark_exported(int fd);
void iris_fd_pool_release(int fd, bool reusable);

#endif
