// SPDX-License-Identifier: GPL-2.0-or-later
#ifndef IRIS_FD_POOL_H
#define IRIS_FD_POOL_H

#include <stdbool.h>

char *iris_fd_pool_device(void);
int iris_fd_pool_supports(const char *device, unsigned int output,
			  unsigned int capture, bool recycle);
int iris_fd_pool_take(const char *device);
void iris_fd_pool_release(int fd, bool reusable);

#endif
