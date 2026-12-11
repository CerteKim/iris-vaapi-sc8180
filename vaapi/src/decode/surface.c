// SPDX-License-Identifier: GPL-2.0-or-later
/* Display-level surface registry: stable exportable backings, stream-epoch
 * invalidation and the metadata exported through vaDeriveImage/vaExportSurface.
 *
 * Surfaces belong to the VA display, not to a decode context, so they outlive
 * the engine that decoded into them and may be recycled across seeks. */

#define _GNU_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>

#include "decode_internal.h"
#include "sc8180x_bringup.h"
#include "vpp/vpp.h"
#include <drm.h>
#include <msm_drm.h>

/* Unique identity for every backing and Vulkan capture key. */
uint64_t g_buffer_serial;

#ifndef MFD_CLOEXEC
#define MFD_CLOEXEC	0x0001U
#endif

/* Diagnostic frame counter for VPU_FRAME_STAMP: every decoded frame written
 * into a backing gets a unique serial painted as a barcode so the seek
 * harness can prove which driver frame the compositor is displaying. */
static uint64_t g_frame_stamp;

static int
dma_heap_alloc(int heap_fd, unsigned int size)
{
	struct dma_heap_allocation_data data;

	memset(&data, 0, sizeof(data));
	data.len = size;
	data.fd = 0;
	data.fd_flags = O_RDWR | O_CLOEXEC;
	if (ioctl(heap_fd, DMA_HEAP_IOCTL_ALLOC, &data) < 0)
		return -1;
	return data.fd;
}

/* Fallback backing for when /dev/dma_heap/system is not accessible (root
 * only): an anonymous memfd is mmappable and readable by local tests and the
 * ffmpeg CPU readback path, but is NOT a DRM buffer and cannot be imported by
 * EGL/GPU clients like Chrome. */
static int
memfd_alloc(unsigned int size)
{
	int fd = (int)syscall(SYS_memfd_create, "vpu-surface", MFD_CLOEXEC);

	if (fd < 0)
		return -1;
	if (ftruncate(fd, size) < 0) {
		close(fd);
		return -1;
	}
	return fd;
}

static int
dma_buf_cpu_sync(int fd, uint64_t flags)
{
	struct dma_buf_sync sync = { .flags = flags };
	int ret;

	do {
		ret = ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
	} while (ret < 0 && errno == EINTR);
	return ret;
}

static void
fill_black_span(uint8_t *map, size_t luma_size, size_t off, size_t len,
		unsigned int fourcc)
{
	if (off < luma_size) {
		size_t y_len = luma_size - off;

		if (y_len > len)
			y_len = len;
		if (fourcc == VPU_PIXEL_FORMAT_P010) {
			uint8_t *p = map + off;
			size_t i = 0;

			if (((uintptr_t)p & 7) == 0) {
				uint64_t *q = (uint64_t *)p;
				size_t n64 = y_len / 8;

				for (; i < n64; i++)
					q[i] = 0x1000100010001000ULL;
				i *= 8;
			}
			for (; i + 1 < y_len; i += 2) {
				uint16_t v = 64U << 6;

				memcpy(p + i, &v, 2);
			}
		} else {
			memset(map + off, 16, y_len);
		}
		off += y_len;
		len -= y_len;
	}
	if (len) {
		if (fourcc == VPU_PIXEL_FORMAT_P010) {
			uint8_t *p = map + off;
			size_t i = 0;

			if (((uintptr_t)p & 7) == 0) {
				uint64_t *q = (uint64_t *)p;
				size_t n64 = len / 8;

				for (; i < n64; i++)
					q[i] = 0x8000800080008000ULL;
				i *= 8;
			}
			for (; i + 1 < len; i += 2) {
				uint16_t v = 512U << 6;

				memcpy(p + i, &v, 2);
			}
		} else {
			memset(map + off, 128, len);
		}
	}
}

static int
surface_fill_black_parallel(struct vpu_surfaces *surfs, int fd, void *map,
			    unsigned int pitch, unsigned int height,
			    unsigned int fourcc);

static int
surface_fill_black(int fd, void *map, unsigned int pitch,
		   unsigned int height, unsigned int fourcc)
{
	return surface_fill_black_parallel(NULL, fd, map, pitch, height, fourcc);
}

static int
surface_is_rgb32(unsigned int fourcc)
{
	switch (fourcc) {
	case VA_FOURCC_BGRA:
	case VA_FOURCC_BGRX:
	case VA_FOURCC_RGBA:
	case VA_FOURCC_RGBX:
	case VA_FOURCC_ARGB:
	case VA_FOURCC_XRGB:
	case VA_FOURCC_ABGR:
	case VA_FOURCC_XBGR:
		return 1;
	default:
		return 0;
	}
}

unsigned int
surface_pitch(unsigned int width, unsigned int fourcc)
{
	if (surface_is_rgb32(fourcc))
		return ALIGN_TO(width * 4u, 256);
	unsigned int bytes = fourcc == VPU_PIXEL_FORMAT_P010 ? 2 : 1;
	unsigned int alignment = fourcc == VPU_PIXEL_FORMAT_P010 ? 256 : 128;

	return ALIGN_TO(width * bytes, alignment);
}

/* Stage100: END the CPU cache transaction before releasing consumers. A failed
 * generation is cancelled, never advertised as a successful image. */
int
surface_cancel_write(struct vpu_platform_session *session, struct vpu_surface *s)
{
 int ret=0, terminal=0;
 if(s->write_started && dma_buf_cpu_sync(s->bfd,DMA_BUF_SYNC_END|DMA_BUF_SYNC_WRITE)<0)
  ret=-errno;
 s->write_started=0;
 s->present_gpu_write=0;
 if(s->fence_token) {
  terminal=vpu_platform_session_cancel_surface_fence(session,s->fence_token);
  if(!terminal)s->fence_token=0;
 }
 s->decoded=0;s->present_write_failed=1;
 return ret?ret:terminal;
}

/* The kernel checks token order for the lifetime of the V4L2 file. A file
 * can span several VA contexts, each with its own picture sequence.
 */
static _Atomic uint64_t present_token;

int
surface_begin_present_write(struct vpu_platform_session *session,
			    struct vpu_surface *s, int gpu_write)
{
	uint64_t previous, token;
	int ret;

	if (s->present_write_failed)
		return -EIO;
	if (s->write_started || s->fence_token)
		return -EBUSY;

	previous = atomic_load_explicit(&present_token, memory_order_relaxed);
	do {
		if (previous == UINT64_MAX)
			return -EOVERFLOW;
		token = previous + 1;
	} while (!atomic_compare_exchange_weak_explicit(&present_token, &previous, token,
						       memory_order_relaxed, memory_order_relaxed));

	/* The kernel attaches our fence while snapshotting previous readers
	 * and waits those dependencies before returning. Device writes use
	 * that same fence without entering a CPU cache transaction. */
	if (!gpu_write) {
		if (dma_buf_cpu_sync(s->bfd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE) < 0) {
			s->present_write_failed = 1;
			return -errno;
		}
		s->write_started = 1;
	}
	s->present_gpu_write = gpu_write;
	ret = vpu_platform_session_attach_surface_fence(session, s->bfd, token);
	if (ret) {
		DBG("[surf] present fence attach failed token=%llu ret=%d\n",
		    (unsigned long long)token, ret);
		surface_cancel_write(session, s);
		return ret;
	}
	s->fence_token = token;
	return 0;
}

int
surface_finish_write(struct vpu_platform_session *session, struct vpu_surface *s)
{
	int ret = 0;

	if (vpu_sc8180x_present()) {
		if (s->present_write_failed || !s->fence_token ||
		    (!s->write_started && !s->present_gpu_write))
			return -EIO;
		if (s->write_started &&
		    dma_buf_cpu_sync(s->bfd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE) < 0) {
			ret = -errno;
			surface_cancel_write(session, s);
			return ret;
		}
		s->write_started = 0;
		s->present_gpu_write = 0;
		ret = vpu_platform_session_signal_surface_fence(session, s->fence_token);
		if (ret) {
			surface_cancel_write(session, s);
			return ret;
		}
		s->fence_token = 0;
		return 0;
	}
	if (s->write_started &&
	    dma_buf_cpu_sync(s->bfd,
			     DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE) < 0)
		ret = -errno;
	s->write_started = 0;
	if (s->fence_token) {
		int signal_ret = vpu_platform_session_signal_surface_fence(session,
							 s->fence_token);

		s->fence_token = 0;
		if (!ret && signal_ret)
			ret = signal_ret;
	}
	return ret;
}

void
surface_begin_write(struct vpu_platform_session *session, struct vpu_surface *s,
		    uint64_t token)
{
	if (s->write_started || s->fence_token)
		surface_finish_write(session, s);
	if (dma_buf_cpu_sync(s->bfd,
			     DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE) < 0)
		return;
	s->write_started = 1;
	if (!vpu_platform_session_attach_surface_fence(session, s->bfd, token)) {
		s->fence_token = token;
	} else {
		dma_buf_cpu_sync(s->bfd,
				 DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
		s->write_started = 0;
	}
}

void
surface_begin_device_write(struct vpu_platform_session *session, struct vpu_surface *s,
			   uint64_t token)
{
	if (s->write_started || s->fence_token)
		surface_finish_write(session, s);
	if (!vpu_platform_session_attach_surface_fence(session, s->bfd, token))
		s->fence_token = token;
}

static void surface_stamp(struct vpu_surface *s, uint64_t serial);

/* Record that @s now holds a valid frame decoded in the current stream epoch.
 * Every successful decode path must call this so the registry knows both that
 * the surface is presentable and which surface to repeat when a stale surface
 * is later handed to the compositor. */
void
surfaces_mark_decoded(struct vpu_decode_ctx *ctx, struct vpu_surface *s)
{
 if(vpu_sc8180x_present() && (s->present_write_failed || s->write_started || s->fence_token))return;
 if(vpu_sc8180x_reorder())pthread_mutex_lock(&ctx->surfs->owner_mutex);
	s->decoded = 1;
	s->queued = 1;
	s->owner = ctx;
	if (ctx->surfs) {
		uint64_t serial = __atomic_add_fetch(&g_frame_stamp, 1,
						     __ATOMIC_RELAXED) + 1;

		s->epoch = ctx->surfs->epoch;
		ctx->surfs->last_frame = s->id;
		ctx->surfs->last_frame_epoch = ctx->surfs->epoch;
		surface_stamp(s, serial);
		DBG("[stamp] serial=%llu target=%u epoch=%llu\n",
		    (unsigned long long)serial, s->id,
		    (unsigned long long)ctx->surfs->epoch);
	}
 if(vpu_sc8180x_reorder())pthread_mutex_unlock(&ctx->surfs->owner_mutex);
}

static int
frame_stamp_enabled(void)
{
	static int value = -1;

	if (value < 0)
		value = getenv("VPU_FRAME_STAMP") != NULL;
	return value;
}

/* Diagnostic: paint the low 16 bits of @serial as a barcode across the top
 * eighth of the luma plane (16 cells, bit 1 -> Y=235, bit 0 -> Y=16) so the
 * seek harness can read back which driver frame the compositor displays. */
static void
surface_stamp(struct vpu_surface *s, uint64_t serial)
{
	unsigned int cell = s->sw / 16;
	unsigned int rows = s->sh / 8 ? s->sh / 8 : 1;
	unsigned int pitch = surface_pitch(s->sw, s->fourcc);
	int sync;

	if (vpu_sc8180x_present() || !cell || !frame_stamp_enabled())
		return;
	sync = dma_buf_cpu_sync(s->bfd,
			       DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE) == 0;
	for (unsigned int b = 0; b < 16; b++) {
		uint8_t val = (serial >> b) & 1 ? 235 : 16;

		for (unsigned int y = 0; y < rows; y++)
			memset((uint8_t *)s->bmap + (size_t)y * pitch + b * cell,
			       val, cell);
	}
	if (sync)
		(void)dma_buf_cpu_sync(s->bfd,
				       DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
}

struct vpu_surface *
surfs_find(struct vpu_surfaces *t, VASurfaceID id)
{
	int i;
 struct vpu_surface *found=NULL;
	if (!t)
		return NULL;
 if(vpu_sc8180x_reorder())pthread_mutex_lock(&t->owner_mutex);
	for (i = 0; i < t->n; i++)
		if (t->s[i].id == id){found=&t->s[i];break;}
 if(vpu_sc8180x_reorder())pthread_mutex_unlock(&t->owner_mutex);
 return found;
}

struct vpu_surface *
find_surface(struct vpu_decode_ctx *ctx, VASurfaceID id)
{
	return surfs_find(ctx->surfs, id);
}

/* Firmware may leave OUTPUT2 padding undefined. Preserve the byte layout
 * produced by the regular CAPTURE path, including zeroed padding. */
enum { VPU_COPY_MAX_WORKERS = 3, VPU_COPY_CHUNK_ROWS = 32 };

struct vpu_copy_pool {
	pthread_mutex_t dispatch_mu;
	pthread_mutex_t mu;
	pthread_cond_t cv_start, cv_done;
	pthread_t th[VPU_COPY_MAX_WORKERS];
	uint64_t cpu_mask;
	int nworkers;
	int gen;
	int done_cnt;
	int stop;
	int fill_mode;
	uint8_t *dst_y, *dst_uv;
	const uint8_t *src_y, *src_uv;
	unsigned int pitch, y_rows, uv_rows;
	unsigned int fill_fourcc;
	size_t fill_luma_size, fill_total_size;
	_Atomic unsigned int next_row;
};

static void
copy_pool_run_chunks(struct vpu_copy_pool *p)
{
	if (p->fill_mode) {
		size_t chunk = (size_t)VPU_COPY_CHUNK_ROWS * p->pitch;
		unsigned int total_chunks = (unsigned int)((p->fill_total_size + chunk - 1) / chunk);

		for (;;) {
			unsigned int idx = atomic_fetch_add_explicit(&p->next_row, 1, memory_order_relaxed);
			size_t off, len;

			if (idx >= total_chunks)
				break;
			off = (size_t)idx * chunk;
			len = p->fill_total_size - off;
			if (len > chunk)
				len = chunk;
			fill_black_span(p->dst_y, p->fill_luma_size, off, len, p->fill_fourcc);
		}
		return;
	}
	unsigned int total_rows = p->y_rows + p->uv_rows;

	for (;;) {
		unsigned int r = atomic_fetch_add_explicit(&p->next_row,
					VPU_COPY_CHUNK_ROWS, memory_order_relaxed);
		unsigned int end;

		if (r >= total_rows)
			break;
		end = r + VPU_COPY_CHUNK_ROWS;
		if (end > total_rows)
			end = total_rows;
		if (r < p->y_rows) {
			unsigned int y_end = end < p->y_rows ? end : p->y_rows;
			size_t off = (size_t)r * p->pitch;
			size_t len = (size_t)(y_end - r) * p->pitch;

			memcpy(p->dst_y + off, p->src_y + off, len);
		}
		if (end > p->y_rows) {
			unsigned int uv_start = r > p->y_rows ? r - p->y_rows : 0;
			unsigned int uv_end = end - p->y_rows;
			size_t off = (size_t)uv_start * p->pitch;
			size_t len = (size_t)(uv_end - uv_start) * p->pitch;

			memcpy(p->dst_uv + off, p->src_uv + off, len);
		}
	}
}

static void
apply_cpu_mask(uint64_t mask)
{
	cpu_set_t cs;

	if (!mask)
		return;
	CPU_ZERO(&cs);
	for (unsigned int cpu = 0; cpu < 64; cpu++) {
		if (mask & (1ULL << cpu))
			CPU_SET(cpu, &cs);
	}
	(void)pthread_setaffinity_np(pthread_self(), sizeof(cs), &cs);
}

static unsigned int
popcount64(uint64_t x)
{
	unsigned int n = 0;

	while (x) {
		x &= x - 1;
		n++;
	}
	return n;
}

static int
read_sysfs_u64(const char *path, uint64_t *out)
{
	char buf[32];
	int fd = open(path, O_RDONLY | O_CLOEXEC);
	ssize_t n;
	char *end;

	if (fd < 0)
		return -1;
	n = read(fd, buf, sizeof(buf) - 1);
	close(fd);
	if (n <= 0)
		return -1;
	buf[n] = '\0';
	*out = strtoull(buf, &end, 10);
	return end != buf ? 0 : -1;
}

static void
detect_cpu_clusters(struct vpu_surfaces *t)
{
	const char *env;
	uint64_t scores[64] = {0};
	uint64_t max_score = 0, min_score = UINT64_MAX;
	unsigned int found = 0;

	if (!t)
		return;
	env = getenv("VPU_CPU_AFFINITY");
	if (env && !strcmp(env, "0"))
		return;
	for (unsigned int cpu = 0; cpu < 64; cpu++) {
		char path[96];
		uint64_t val = 0;

		snprintf(path, sizeof(path),
			 "/sys/devices/system/cpu/cpu%u/cpu_capacity", cpu);
		if (read_sysfs_u64(path, &val) != 0 || !val) {
			snprintf(path, sizeof(path),
				 "/sys/devices/system/cpu/cpu%u/cpufreq/cpuinfo_max_freq",
				 cpu);
			if (read_sysfs_u64(path, &val) != 0 || !val)
				continue;
		}
		scores[cpu] = val;
		if (val > max_score)
			max_score = val;
		if (val < min_score)
			min_score = val;
		found++;
	}
	if (found < 2 || max_score <= min_score)
		return;
	uint64_t threshold = max_score * 3 / 4;

	for (unsigned int cpu = 0; cpu < 64; cpu++) {
		if (!scores[cpu])
			continue;
		if (scores[cpu] >= threshold)
			t->big_cpu_mask |= 1ULL << cpu;
		else
			t->little_cpu_mask |= 1ULL << cpu;
	}
}

static void *
copy_pool_worker(void *arg)
{
	struct vpu_copy_pool *p = arg;
	int my_gen = 0;

	apply_cpu_mask(p->cpu_mask);
	for (;;) {
		pthread_mutex_lock(&p->mu);
		while (!p->stop && p->gen == my_gen)
			pthread_cond_wait(&p->cv_start, &p->mu);
		if (p->stop) {
			pthread_mutex_unlock(&p->mu);
			return NULL;
		}
		my_gen = p->gen;
		pthread_mutex_unlock(&p->mu);

		copy_pool_run_chunks(p);

		pthread_mutex_lock(&p->mu);
		p->done_cnt++;
		if (p->done_cnt == p->nworkers)
			pthread_cond_signal(&p->cv_done);
		pthread_mutex_unlock(&p->mu);
	}
}

static unsigned int
copy_pool_thread_count(const struct vpu_surfaces *t)
{
	const char *env = getenv("VPU_COPY_THREADS");

	if (env && *env) {
		char *end;
		unsigned long val = strtoul(env, &end, 10);

		if (!*end && val >= 1 && val <= VPU_COPY_MAX_WORKERS + 1)
			return (unsigned int)val;
	}
	if (t && popcount64(t->big_cpu_mask) >= 4)
		return 4;
	return 3;
}

static struct vpu_copy_pool *
copy_pool_get(struct vpu_surfaces *t)
{
	struct vpu_copy_pool *p;
	unsigned int total_threads;
	int nw;

	if (!t)
		return NULL;
	pthread_mutex_lock(&t->owner_mutex);
	if (t->copy_pool || t->copy_pool_tried) {
		p = t->copy_pool;
		pthread_mutex_unlock(&t->owner_mutex);
		return p;
	}
	t->copy_pool_tried = 1;
	total_threads = copy_pool_thread_count(t);
	if (total_threads <= 1) {
		pthread_mutex_unlock(&t->owner_mutex);
		return NULL;
	}
	p = calloc(1, sizeof(*p));
	if (!p) {
		pthread_mutex_unlock(&t->owner_mutex);
		return NULL;
	}
	p->cpu_mask = t->big_cpu_mask;
	pthread_mutex_init(&p->dispatch_mu, NULL);
	pthread_mutex_init(&p->mu, NULL);
	pthread_cond_init(&p->cv_start, NULL);
	pthread_cond_init(&p->cv_done, NULL);
	nw = (int)total_threads - 1;
	for (int i = 0; i < nw; i++) {
		if (pthread_create(&p->th[i], NULL, copy_pool_worker, p) == 0)
			p->nworkers++;
	}
	if (!p->nworkers) {
		pthread_cond_destroy(&p->cv_done);
		pthread_cond_destroy(&p->cv_start);
		pthread_mutex_destroy(&p->mu);
		pthread_mutex_destroy(&p->dispatch_mu);
		free(p);
		p = NULL;
	}
	t->copy_pool = p;
	pthread_mutex_unlock(&t->owner_mutex);
	return p;
}

static void
copy_pool_destroy(struct vpu_copy_pool *p)
{
	if (!p)
		return;
	pthread_mutex_lock(&p->mu);
	p->stop = 1;
	pthread_cond_broadcast(&p->cv_start);
	pthread_mutex_unlock(&p->mu);
	for (int i = 0; i < p->nworkers; i++)
		pthread_join(p->th[i], NULL);
	pthread_cond_destroy(&p->cv_done);
	pthread_cond_destroy(&p->cv_start);
	pthread_mutex_destroy(&p->mu);
	pthread_mutex_destroy(&p->dispatch_mu);
	free(p);
}

void
surfaces_copy_pool_destroy(struct vpu_surfaces *t)
{
	if (!t || !t->copy_pool)
		return;
	copy_pool_destroy(t->copy_pool);
	t->copy_pool = NULL;
}

static void
copy_output2_both_planes(struct vpu_surfaces *surfs,
			 uint8_t *dst_y, size_t y_cap,
			 uint8_t *dst_uv, size_t uv_cap,
			 unsigned int pitch,
			 const uint8_t *src_y, const uint8_t *src_uv,
			 unsigned int rows)
{
	unsigned int uv_rows = (rows + 1) / 2;
	struct vpu_copy_pool *p = (size_t)pitch * rows >= 4u * 1024u * 1024u ?
		copy_pool_get(surfs) : NULL;

	if (p && pthread_mutex_trylock(&p->dispatch_mu) == 0) {
		p->fill_mode = 0;
		p->dst_y = dst_y;
		p->dst_uv = dst_uv;
		p->src_y = src_y;
		p->src_uv = src_uv;
		p->pitch = pitch;
		p->y_rows = rows;
		p->uv_rows = uv_rows;
		atomic_store_explicit(&p->next_row, 0, memory_order_relaxed);
		pthread_mutex_lock(&p->mu);
		p->done_cnt = 0;
		p->gen++;
		pthread_cond_broadcast(&p->cv_start);
		pthread_mutex_unlock(&p->mu);

		int cur_cpu = sched_getcpu();
		if (!p->cpu_mask || p->nworkers < 3 || cur_cpu < 0 ||
		    cur_cpu >= 64 || (p->cpu_mask & (1ULL << cur_cpu)))
			copy_pool_run_chunks(p);

		pthread_mutex_lock(&p->mu);
		while (p->done_cnt < p->nworkers)
			pthread_cond_wait(&p->cv_done, &p->mu);
		pthread_mutex_unlock(&p->mu);
		pthread_mutex_unlock(&p->dispatch_mu);
	} else {
		memcpy(dst_y, src_y, (size_t)pitch * rows);
		memcpy(dst_uv, src_uv, (size_t)pitch * uv_rows);
	}
	memset(dst_y + (size_t)pitch * rows, 0, y_cap - (size_t)pitch * rows);
	memset(dst_uv + (size_t)pitch * uv_rows, 0, uv_cap - (size_t)pitch * uv_rows);
}

static int
surface_fill_black_parallel(struct vpu_surfaces *surfs, int fd, void *map,
			    unsigned int pitch, unsigned int height,
			    unsigned int fourcc)
{
	size_t luma_size = (size_t)pitch * ALIGN_TO(height, 32);
	size_t total_size = luma_size * 3 / 2;
	int sync_started;
	struct vpu_copy_pool *p;

	sync_started = dma_buf_cpu_sync(fd,
		DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE) == 0;
	if (vpu_sc8180x_present() && !sync_started)
		return -errno;
	p = (surfs && total_size >= 4u * 1024u * 1024u) ? copy_pool_get(surfs) : NULL;
	if (p && pthread_mutex_trylock(&p->dispatch_mu) == 0) {
		p->fill_mode = 1;
		p->dst_y = map;
		p->pitch = pitch;
		p->fill_fourcc = fourcc;
		p->fill_luma_size = luma_size;
		p->fill_total_size = total_size;
		atomic_store_explicit(&p->next_row, 0, memory_order_relaxed);
		pthread_mutex_lock(&p->mu);
		p->done_cnt = 0;
		p->gen++;
		pthread_cond_broadcast(&p->cv_start);
		pthread_mutex_unlock(&p->mu);

		int cur_cpu = sched_getcpu();
		if (!p->cpu_mask || p->nworkers < 3 || cur_cpu < 0 ||
		    cur_cpu >= 64 || (p->cpu_mask & (1ULL << cur_cpu)))
			copy_pool_run_chunks(p);

		pthread_mutex_lock(&p->mu);
		while (p->done_cnt < p->nworkers)
			pthread_cond_wait(&p->cv_done, &p->mu);
		pthread_mutex_unlock(&p->mu);
		pthread_mutex_unlock(&p->dispatch_mu);
	} else {
		fill_black_span(map, luma_size, 0, total_size, fourcc);
	}
	if (sync_started && dma_buf_cpu_sync(fd,
			DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE) < 0 &&
	    vpu_sc8180x_present())
		return -errno;
	return 0;
}

static void copy_output2_plane(uint8_t *dst, size_t capacity, unsigned int pitch,
			      const uint8_t *src, unsigned int src_pitch, unsigned int width, unsigned int rows)
{
	if (pitch == src_pitch && width == pitch) {
		memcpy(dst, src, (size_t)pitch * rows);
	} else {
		for (unsigned int row = 0; row < rows; row++) {
			memcpy(dst + (size_t)row * pitch, src + (size_t)row * src_pitch, width);
			memset(dst + (size_t)row * pitch + width, 0, pitch - width);
		}
	}
	memset(dst + (size_t)pitch * rows, 0, capacity - (size_t)pitch * rows);
}

int
surface_copy(struct vpu_decode_ctx *ctx, struct vpu_surface *s,
	     const void *src, size_t size, bool cpu_output2)
{
	int sync_started = s->write_started;
	int ret = 0;
	uint64_t start;
	unsigned int pitch, width, height;
	unsigned int dst_pitch = surface_pitch(s->sw, s->fourcc);
	unsigned int row_bytes = s->sw * (s->fourcc == VPU_PIXEL_FORMAT_P010 ? 2 : 1);
	int rectangular;

 if(vpu_sc8180x_present() && (!src || s->present_write_failed || !s->write_started || !s->fence_token))return -EIO;
	vpu_platform_session_capture_layout(ctx->session, &pitch, &width, &height);
	/* Firmware-owned storage has undefined padding. Do not expose it
	 * through the stable VA backing, even when both strides match. */
	rectangular = pitch != dst_pitch || ALIGN_TO(height, 32) != ALIGN_TO(s->sh, 32) ||
		      (ctx->codec == VPU_CODEC_VP9 && s->fourcc == VPU_PIXEL_FORMAT_NV12 &&
		       vpu_sc_output2_test(ctx->width, ctx->height));
	unsigned int src_scanlines = ALIGN_TO(height, 32);
	unsigned int sample_bytes = s->fourcc == VPU_PIXEL_FORMAT_P010 ? 2 : 1;

	if (cpu_output2 && (!src || (s->fourcc != VPU_PIXEL_FORMAT_NV12 && s->fourcc != VPU_PIXEL_FORMAT_P010) ||
	    !width || !height || pitch < width * sample_bytes || row_bytes > dst_pitch ||
	    !s->sw || s->sw > width || !s->sh || s->sh > height ||
	    size < (size_t)pitch * src_scanlines * 3 / 2 ||
	    (size_t)dst_pitch * ALIGN_TO(s->sh, 32) * 3 / 2 > s->bsize))
		return -EINVAL;
	if (!cpu_output2 && rectangular && (!src || s->sw > width || s->sh > height ||
	    row_bytes > pitch || row_bytes > dst_pitch ||
	    (size_t)pitch * ALIGN_TO(height, 32) * 3 / 2 > size ||
	    (size_t)dst_pitch * ALIGN_TO(s->sh, 32) * 3 / 2 > s->bsize))
		return -EINVAL;
	if (!cpu_output2 && !rectangular && size > s->bsize)
		return -E2BIG;
	/* The backing is imported by Chrome's GPU process while this process
	 * updates it through an mmap.  DMA_BUF_IOCTL_SYNC supplies the required
	 * ownership/cache transition on non-coherent ARM systems; without it,
	 * 4K frames can be sampled with stale cache lines and appear torn or
	 * partially corrupted.  memfd fallback buffers do not support this
	 * ioctl and remain ordinary coherent CPU mappings. */
	if (!sync_started && dma_buf_cpu_sync(s->bfd,
				    DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE) == 0) {
		s->write_started = 1;
		sync_started = 1;
	} else if (!sync_started && errno != ENOTTY && errno != EINVAL) {
		return -errno;
	}

	start = ctx->stats_enabled ? vpu_monotonic_ns() : 0;
	if (cpu_output2) {
		size_t y_size = (size_t)dst_pitch * ALIGN_TO(s->sh, 32);
		size_t src_y_size = (size_t)pitch * src_scanlines;
		unsigned int rows = s->sh < height ? s->sh : height;

		if (dst_pitch == pitch && row_bytes == dst_pitch) {
			copy_output2_both_planes(ctx->surfs, s->bmap, y_size,
						 (uint8_t *)s->bmap + y_size,
						 s->bsize - y_size, dst_pitch,
						 src,
						 (const uint8_t *)src + src_y_size,
						 rows);
		} else {
			copy_output2_plane(s->bmap, y_size, dst_pitch, src, pitch, row_bytes, rows);
			copy_output2_plane((uint8_t *)s->bmap + y_size, s->bsize - y_size,
					   dst_pitch, (const uint8_t *)src + src_y_size,
					   pitch, row_bytes, (rows + 1) / 2);
		}
	} else if (rectangular) {
		const uint8_t *in = src;
		uint8_t *out = s->bmap;

		for (unsigned int y = 0; y < s->sh; y++)
			memcpy(out + y * dst_pitch, in + y * pitch, row_bytes);
		in += (size_t)pitch * ALIGN_TO(height, 32);
		out += (size_t)dst_pitch * ALIGN_TO(s->sh, 32);
		for (unsigned int y = 0; y < (s->sh + 1) / 2; y++)
			memcpy(out + y * dst_pitch, in + y * pitch, row_bytes);
	} else {
		memcpy(s->bmap, src, size);
	}
	s->initialized = 1;
	s->own_layout = cpu_output2 || rectangular;
	if (ctx->stats_enabled) {
		ctx->stats_copy_ns += vpu_monotonic_ns() - start;
		ctx->stats_copy_bytes += size;
		ctx->stats_copy_frames++;
	}

	if (sync_started) {
		start = ctx->stats_enabled ? vpu_monotonic_ns() : 0;
		ret = surface_finish_write(ctx->session, s);
		if (ctx->stats_enabled)
			ctx->stats_sync_ns += vpu_monotonic_ns() - start;
	}
	return ret;
}

/* Copy one backing into another (same linear layout).  Both mappings are
 * cache-synchronised for the transfer; memfd fallbacks reject the ioctl and
 * are simply coherent CPU mappings. */
static int
surface_backing_copy(struct vpu_surface *dst, struct vpu_surface *src)
{
	size_t size = (size_t)surface_pitch(dst->sw, dst->fourcc) *
		      ALIGN_TO(dst->sh, 32) * 3 / 2;
	int src_sync, dst_sync;

	if (size > dst->bsize || size > src->bsize)
		return 0;
	src_sync = dma_buf_cpu_sync(src->bfd,
				   DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ) == 0;
	dst_sync = dma_buf_cpu_sync(dst->bfd,
				   DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE) == 0;
	memcpy(dst->bmap, src->bmap, size);
	if (dst_sync)
		(void)dma_buf_cpu_sync(dst->bfd,
				       DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE);
	if (src_sync)
		(void)dma_buf_cpu_sync(src->bfd,
				       DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ);
	return 1;
}

/* Abandon the current stream: bump the display-level epoch and drop the
 * repeat-last-frame source.  Surfaces written in the old epoch are now stale
 * and will be backfilled lazily if the client presents them without decoding
 * into them first. */
void
surfs_begin_epoch(struct vpu_surfaces *t)
{
	if (!t)
		return;
	t->epoch++;
	if (!t->epoch)
		t->epoch = 1;
	t->last_frame = 0;
	t->last_frame_epoch = 0;
	DBG("[epoch] begin -> %llu\n", (unsigned long long)t->epoch);
}

/* Make a stale surface presentable: repeat the newest frame of the current
 * epoch when one exists, otherwise neutral black.  This is the last line of
 * defence against a client (Chrome reusing its frame pool across per-seek
 * context recreation) sampling pre-seek pixels. */
static void
surfs_backfill_stale(struct vpu_surfaces *t, struct vpu_surface *dst)
{
	struct vpu_surface *src = NULL;
	unsigned int pitch = surface_pitch(dst->sw, dst->fourcc);
	int copied = 0;

	if (t->last_frame_epoch == t->epoch) {
		src = surfs_find(t, t->last_frame);
		if (src && src != dst && src->epoch == t->epoch && src->decoded &&
		    src->fourcc == dst->fourcc && src->bsize == dst->bsize &&
		    surface_pitch(src->sw, src->fourcc) == pitch &&
		    ALIGN_TO(src->sh, 32) == ALIGN_TO(dst->sh, 32))
			copied = surface_backing_copy(dst, src);
	}
	if (!copied)
		surface_fill_black(dst->bfd, dst->bmap, pitch,
				   ALIGN_TO(dst->sh, 32), dst->fourcc);
	dst->epoch = t->epoch;
	dst->decoded = 1;
	dst->initialized = 1;
	DBG("[stale] backfill id=%u %s\n", dst->id,
	    copied ? "last-frame" : "black");
}

/* Retain only VP9 sessions whose reference surfaces still exist. */
int
vpu_decode_retain_vp9(struct vpu_decode_ctx *ctx)
{
	if (!ctx || ctx->codec != VPU_CODEC_VP9 || !ctx->dec_started ||
	    ctx->eos_sent || ctx->fatal_error || ctx->direct_capture || !ctx->surfs)
		return 0;
	for (int i = 0; i < ctx->surfs->n; i++)
		if (ctx->surfs->s[i].owner == ctx)
			return 1;
	return 0;
}

struct vpu_decode_ctx *
vpu_decode_vp9_predecessor(struct vpu_decode_ctx *ctx,
			   const VADecPictureParameterBufferVP9 *pic)
{
	struct vpu_decode_ctx *owner = NULL;
	unsigned int refs[] = { pic->pic_fields.bits.last_ref_frame,
		pic->pic_fields.bits.golden_ref_frame, pic->pic_fields.bits.alt_ref_frame };

	if (ctx->codec != VPU_CODEC_VP9 || ctx->dec_open || ctx->direct_capture ||
	    !pic->pic_fields.bits.frame_type || pic->pic_fields.bits.intra_only)
		return NULL;
	for (unsigned int i = 0; i < ARRAY_SIZE(refs); i++) {
		struct vpu_surface *s = find_surface(ctx, pic->reference_frames[refs[i]]);

		if (!s || !s->owner || (owner && owner != s->owner))
			return NULL;
		owner = s->owner;
	}
	if (!vpu_decode_retain_vp9(owner) || owner->pixel_format != ctx->pixel_format ||
	    ctx->width > owner->width || ctx->height > owner->height)
		return NULL;
	return owner;
}

/* ---- Display-level surface registry ---- */

/* Cached coherent GEM is real DMA-BUF storage on kernels without DMA heaps.
 * Never substitute a plain memfd for a browser-importable surface.
 */
static int msm_surface_alloc(int fd, unsigned int size)
{
	struct drm_msm_gem_new allocation = { .size = size, .flags = 0x080000 };
	struct drm_prime_handle prime = { .flags = DRM_CLOEXEC | DRM_RDWR, .fd = -1 };
	struct drm_gem_close release = {0};
	if (fd < 0) { errno = ENODEV; return -1; }
	if (ioctl(fd, DRM_IOCTL_MSM_GEM_NEW, &allocation) < 0) {
		if (errno != EINVAL && errno != EOPNOTSUPP) return -1;
		allocation.flags = MSM_BO_WC;
		if (ioctl(fd, DRM_IOCTL_MSM_GEM_NEW, &allocation) < 0) return -1;
	}
	prime.handle = allocation.handle;
	release.handle = allocation.handle;
	int ret = ioctl(fd, DRM_IOCTL_PRIME_HANDLE_TO_FD, &prime);
	int saved = errno;
	if (ioctl(fd, DRM_IOCTL_GEM_CLOSE, &release) < 0) {
		if (prime.fd >= 0) close(prime.fd);
		return -1;
	}
	if (ret < 0) { errno = saved; return -1; }
	return prime.fd;
}

enum {
	VPU_PREWARM_WORKERS = 2,
	VPU_PREWARM_SPARES = 4,
	VPU_PREWARM_IDLE_SEC = 15,
};

struct vpu_prewarm_entry {
	int fd;
	void *map;
	unsigned int size, pitch, aligned_h, fourcc;
};

struct vpu_prewarm {
	pthread_mutex_t mu;
	pthread_cond_t cv;
	pthread_t th[VPU_PREWARM_WORKERS];
	int nworkers;
	uint64_t cpu_mask;
	int render_fd;
	int stop;
	int active;
	unsigned int gen;
	unsigned int inflight;
	unsigned int want_size, want_pitch, want_aligned_h, want_fourcc;
	unsigned int count;
	unsigned int hits, misses;
	struct timespec idle_deadline;
	struct vpu_prewarm_entry spares[VPU_PREWARM_SPARES];
};

static void
prewarm_clear_locked(struct vpu_prewarm *pw)
{
	for (unsigned int i = 0; i < pw->count; i++) {
		munmap(pw->spares[i].map, pw->spares[i].size);
		close(pw->spares[i].fd);
	}
	pw->count = 0;
}

static void *
prewarm_worker(void *arg)
{
	struct vpu_prewarm *pw = arg;

	apply_cpu_mask(pw->cpu_mask);
	pthread_mutex_lock(&pw->mu);
	while (!pw->stop) {
		if (pw->active && pw->want_size &&
		    pw->count + pw->inflight < VPU_PREWARM_SPARES) {
			unsigned int gen = pw->gen;
			unsigned int sz = pw->want_size;
			unsigned int pitch = pw->want_pitch;
			unsigned int ah = pw->want_aligned_h;
			unsigned int fourcc = pw->want_fourcc;
			int rfd = pw->render_fd;
			int bfd;
			void *map;

			pw->inflight++;
			pthread_mutex_unlock(&pw->mu);
			bfd = msm_surface_alloc(rfd, sz);
			if (bfd < 0) {
				pthread_mutex_lock(&pw->mu);
				pw->inflight--;
				pw->active = 0;
				continue;
			}
			map = mmap(NULL, sz, PROT_READ | PROT_WRITE, MAP_SHARED, bfd, 0);
			if (map == MAP_FAILED) {
				close(bfd);
				pthread_mutex_lock(&pw->mu);
				pw->inflight--;
				pw->active = 0;
				continue;
			}
			if (surface_fill_black(bfd, map, pitch, ah, fourcc) != 0) {
				munmap(map, sz);
				close(bfd);
				pthread_mutex_lock(&pw->mu);
				pw->inflight--;
				pw->active = 0;
				continue;
			}
			pthread_mutex_lock(&pw->mu);
			pw->inflight--;
			if (!pw->stop && pw->active && pw->gen == gen &&
			    pw->count < VPU_PREWARM_SPARES) {
				struct vpu_prewarm_entry *e = &pw->spares[pw->count++];

				e->fd = bfd;
				e->map = map;
				e->size = sz;
				e->pitch = pitch;
				e->aligned_h = ah;
				e->fourcc = fourcc;
			} else {
				munmap(map, sz);
				close(bfd);
			}
			continue;
		}
		if (pw->count > 0) {
			struct timespec deadline = pw->idle_deadline;

			if (pthread_cond_timedwait(&pw->cv, &pw->mu, &deadline) == ETIMEDOUT) {
				struct timespec now;

				clock_gettime(CLOCK_MONOTONIC, &now);
				if (now.tv_sec > pw->idle_deadline.tv_sec ||
				    (now.tv_sec == pw->idle_deadline.tv_sec &&
				     now.tv_nsec >= pw->idle_deadline.tv_nsec)) {
					prewarm_clear_locked(pw);
					pw->active = 0;
				}
			}
		} else {
			pthread_cond_wait(&pw->cv, &pw->mu);
		}
	}
	pthread_mutex_unlock(&pw->mu);
	return NULL;
}

static struct vpu_prewarm *
prewarm_get(struct vpu_surfaces *t)
{
	const char *env;
	pthread_condattr_t ca;
	struct vpu_prewarm *pw;
	int dup_fd;

	if (!t || t->render_fd < 0)
		return NULL;
	if (t->prewarm || t->prewarm_tried)
		return t->prewarm;
	t->prewarm_tried = 1;
	env = getenv("VPU_PREWARM_SURFACES");
	if (env && !strcmp(env, "0"))
		return NULL;
	dup_fd = fcntl(t->render_fd, F_DUPFD_CLOEXEC, 0);
	if (dup_fd < 0)
		return NULL;
	pw = calloc(1, sizeof(*pw));
	if (!pw) {
		close(dup_fd);
		return NULL;
	}
	pw->render_fd = dup_fd;
	pw->cpu_mask = t->little_cpu_mask;
	pthread_mutex_init(&pw->mu, NULL);
	pthread_condattr_init(&ca);
	pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
	pthread_cond_init(&pw->cv, &ca);
	pthread_condattr_destroy(&ca);
	for (int i = 0; i < VPU_PREWARM_WORKERS; i++) {
		if (pthread_create(&pw->th[i], NULL, prewarm_worker, pw) == 0)
			pw->nworkers++;
	}
	if (!pw->nworkers) {
		pthread_cond_destroy(&pw->cv);
		pthread_mutex_destroy(&pw->mu);
		close(dup_fd);
		free(pw);
		return NULL;
	}
	t->prewarm = pw;
	return pw;
}

static void
prewarm_destroy(struct vpu_surfaces *t)
{
	struct vpu_prewarm *pw;

	if (!t || !t->prewarm)
		return;
	pw = t->prewarm;
	t->prewarm = NULL;
	pthread_mutex_lock(&pw->mu);
	pw->stop = 1;
	pthread_cond_broadcast(&pw->cv);
	pthread_mutex_unlock(&pw->mu);
	for (int i = 0; i < pw->nworkers; i++)
		pthread_join(pw->th[i], NULL);
	prewarm_clear_locked(pw);
	if (getenv("VPU_VAAPI_STATS"))
		fprintf(stderr, "[vpu-prewarm] hits=%u misses=%u\n",
			pw->hits, pw->misses);
	pthread_cond_destroy(&pw->cv);
	pthread_mutex_destroy(&pw->mu);
	close(pw->render_fd);
	free(pw);
}

static int
prewarm_take(struct vpu_surfaces *t, unsigned int size, unsigned int pitch,
	     unsigned int aligned_h, unsigned int fourcc, int *fd_out, void **map_out)
{
	struct vpu_prewarm *pw = prewarm_get(t);
	int hit = 0;

	if (!pw)
		return 0;
	pthread_mutex_lock(&pw->mu);
	if (pw->want_size != size || pw->want_pitch != pitch ||
	    pw->want_aligned_h != aligned_h || pw->want_fourcc != fourcc) {
		prewarm_clear_locked(pw);
		pw->gen++;
		pw->want_size = size;
		pw->want_pitch = pitch;
		pw->want_aligned_h = aligned_h;
		pw->want_fourcc = fourcc;
	}
	if (pw->count > 0) {
		struct vpu_prewarm_entry e = pw->spares[--pw->count];

		*fd_out = e.fd;
		*map_out = e.map;
		hit = 1;
		pw->hits++;
	} else {
		pw->misses++;
	}
	clock_gettime(CLOCK_MONOTONIC, &pw->idle_deadline);
	pw->idle_deadline.tv_sec += VPU_PREWARM_IDLE_SEC;
	pw->active = (t->n + 1 < VPU_MAX_SURFACES - 2);
	pthread_cond_broadcast(&pw->cv);
	pthread_mutex_unlock(&pw->mu);
	return hit;
}

void vpu_surfaces_set_render_fd(struct vpu_surfaces *t, int fd)
{
	if (t) t->render_fd = fd;
}

struct vpu_surfaces *
vpu_surfaces_create(void)
{
	struct vpu_surfaces *t = calloc(1, sizeof(*t));
	if (t) {
  pthread_mutexattr_t attr;
  t->render_fd=-1;pthread_mutexattr_init(&attr);
  pthread_mutexattr_settype(&attr,PTHREAD_MUTEX_RECURSIVE);
  pthread_mutex_init(&t->owner_mutex,&attr);pthread_mutexattr_destroy(&attr);
  detect_cpu_clusters(t);
 }

	if (t) {
		if (vpu_sc8180x_present()) {
			if (!getenv("VPU_DISABLE_UBWC") && !vpu_sc_output2_export() &&
			    !getenv("VPU_TEST_BOOK_S_OUTPUT2"))
				t->vk_copy = vpu_vk_copy_shared_get();
		} else if (getenv("VPU_VULKAN_COPY")) {
			t->vk_copy = vpu_vk_copy_create();
		}
	}
	return t;
}

void
vpu_surfaces_destroy(struct vpu_surfaces *t)
{
	int i;

	if (!t)
		return;
	for (i = 0; i < t->n; i++) {
		struct vpu_surface *s = &t->s[i];

		if (s->owner)
			pthread_mutex_lock(&s->owner->mutex);
		if (s->owner)
			(void)finish_vk_surface(s->owner, s->id, 1);
		if (s->owner) {
			if (s->owner->vk_copy != t->vk_copy)
				vpu_vk_copy_forget(s->owner->vk_copy, s->backing_serial);
			vpu_gles_copy_forget(s->owner->gles_copy, s->backing_serial);
		}
		vpu_vk_copy_forget(t->vk_copy, s->backing_serial);
		vpu_vpp_forget(s->backing_serial);
		if (s->owner && s->owner->dec_open &&
		    (s->write_started || s->fence_token))
			(vpu_sc8180x_present()?surface_cancel_write(s->owner->session,s):surface_finish_write(s->owner->session,s));
		munmap(t->s[i].bmap, t->s[i].bsize);
		close(t->s[i].bfd);
		if (s->owner)
			pthread_mutex_unlock(&s->owner->mutex);
	}
	prewarm_destroy(t);
	surfaces_copy_pool_destroy(t);
	vpu_vk_copy_destroy(t->vk_copy);
 pthread_mutex_destroy(&t->owner_mutex);
	free(t);
}

static int
surfaces_alloc_impl(struct vpu_surfaces *t, VASurfaceID id,
		 unsigned int width, unsigned int height, unsigned int fourcc)
{
	struct vpu_surface *s;
	unsigned int size, pitch = surface_pitch(width, fourcc), aligned_h = ALIGN_TO(height, 32);
	int heap, bfd = -1, prewarmed = 0, is_dmabuf = 1;
	void *map = MAP_FAILED;

	if (!t || t->n >= VPU_MAX_SURFACES)
		return -1;

	/* Stable, exportable backing buffer independent of any V4L2 session.
	 * Prefer a real DMA-heap buffer so the exported fd can be imported by
	 * GPU clients (Chrome/EGL); fall back to a plain memfd when the heap
	 * node is root-only, which keeps local tests and CPU readback working.
	 * Size with the negotiated linear NV12/P010 layout (128-byte
	 * NV12 stride, 256-byte P010 stride, 32-aligned luma height). */
	size = surface_is_rgb32(fourcc) ?
	       (pitch * aligned_h) : (pitch * aligned_h * 3 / 2);
	/* V4L2's NV12 allocation includes final page padding (e.g. VGA).
	 * Retain that capacity in the stable PRIME backing as well. */
	if (vpu_sc8180x_flexible())
		size = ALIGN_TO(size, 4096);
	DBG("[surf] id=%u size=%u w=%u h=%u fourcc=%#x\n",
	    id, size, width, height, fourcc);
	heap = open("/dev/dma_heap/system", O_RDWR);
	if (heap >= 0) {
		bfd = dma_heap_alloc(heap, size);
		close(heap);
	} else {
		if (vpu_sc8180x_bringup()) {
			if (!surface_is_rgb32(fourcc) && size >= 5u * 1024u * 1024u &&
			    prewarm_take(t, size, pitch, aligned_h, fourcc, &bfd, &map)) {
				prewarmed = 1;
			} else {
				bfd = msm_surface_alloc(t->render_fd, size);
			}
			DBG("[surf] MSM PRIME backing fd=%d size=%u prewarm=%d\n", bfd, size, prewarmed);
		} else {
		fprintf(stderr, "[surf] dma_heap unavailable (%s); "
			"using memfd backing (not GPU-importable)\n",
			strerror(errno));
		bfd = memfd_alloc(size);
		is_dmabuf = 0;
		}
	}
	if (bfd < 0) {
		perror("[surf] alloc backing");
		return -1;
	}
	if (!prewarmed) {
		map = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, bfd, 0);
		if (map == MAP_FAILED) {
			perror("[surf] mmap");
			close(bfd);
			return -1;
		}
	}

	s = &t->s[t->n++];
	memset(s, 0, sizeof(*s));
	s->id = id;
	s->bfd = bfd;
	s->bmap = map;
	s->bsize = size;
	s->sw = width;
	s->sh = height;
	s->fourcc = fourcc;
	s->is_dmabuf = is_dmabuf;
	s->initialized = prewarmed;
	s->epoch = t->epoch;
	s->backing_serial = __atomic_add_fetch(&g_buffer_serial, 1,
					       __ATOMIC_RELAXED);
	return 0;
}

int
vpu_surfaces_import_dmabuf(struct vpu_surfaces *t, VASurfaceID id,
			   unsigned int width, unsigned int height,
			   unsigned int fourcc, int fd, unsigned int size,
			   unsigned int pitch0, unsigned int offset0,
			   unsigned int pitch1, unsigned int offset1,
			   uint64_t modifier)
{
	struct vpu_surface *s;
	int dup_fd;

	if (!t || fd < 0 || !width || !height || !size)
		return -1;
	if (vpu_sc8180x_reorder())
		pthread_mutex_lock(&t->owner_mutex);
	if (t->n >= VPU_MAX_SURFACES) {
		if (vpu_sc8180x_reorder())
			pthread_mutex_unlock(&t->owner_mutex);
		return -1;
	}
	dup_fd = fcntl(fd, F_DUPFD_CLOEXEC, 0);
	if (dup_fd < 0) {
		if (vpu_sc8180x_reorder())
			pthread_mutex_unlock(&t->owner_mutex);
		return -1;
	}
	s = &t->s[t->n++];
	memset(s, 0, sizeof(*s));
	s->id = id;
	s->bfd = dup_fd;
	s->bmap = NULL;
	s->bsize = size;
	s->sw = width;
	s->sh = height;
	s->fourcc = fourcc;
	s->external = 1;
	s->is_dmabuf = 1;
	s->ext_pitch[0] = pitch0;
	s->ext_offset[0] = offset0;
	s->ext_pitch[1] = pitch1 ? pitch1 : pitch0;
	s->ext_offset[1] = offset1;
	s->ext_modifier = modifier;
	s->initialized = 1;
	s->decoded = 1;
	s->epoch = t->epoch;
	s->backing_serial = __atomic_add_fetch(&g_buffer_serial, 1,
					       __ATOMIC_RELAXED);
	if (vpu_sc8180x_reorder())
		pthread_mutex_unlock(&t->owner_mutex);
	return 0;
}

int
vpu_surfaces_get_encode_info(struct vpu_surfaces *t, VASurfaceID id,
			     struct vpu_surface_encode_info *out)
{
	int i;

	if (!t || !out)
		return -1;
	for (i = 0; i < t->n; i++) {
		struct vpu_surface *s = &t->s[i];
		unsigned int pitch, w, h;

		if (s->id != id)
			continue;
		memset(out, 0, sizeof(*out));
		out->fd = s->bfd;
		out->is_dmabuf = s->is_dmabuf;
		out->map = s->bmap;
		out->size = s->bsize;
		out->width = s->sw;
		out->height = s->sh;
		out->fourcc = s->fourcc;
		out->serial = s->backing_serial;
		if (s->external) {
			out->pitch[0] = s->ext_pitch[0];
			out->offset[0] = s->ext_offset[0];
			out->pitch[1] = s->ext_pitch[1];
			out->offset[1] = s->ext_offset[1];
			out->modifier = s->ext_modifier;
		} else {
			surface_layout(s, &pitch, &w, &h);
			out->pitch[0] = pitch;
			out->offset[0] = 0;
			out->pitch[1] = pitch;
			out->offset[1] = pitch * h;
			out->modifier = 0;
		}
		return 0;
	}
	return -1;
}

int
vpu_surfaces_alloc(struct vpu_surfaces *t,VASurfaceID id,unsigned int width,unsigned int height,unsigned int fourcc)
{
 int ret;
 if(vpu_sc8180x_reorder() && t)pthread_mutex_lock(&t->owner_mutex);
 ret=surfaces_alloc_impl(t,id,width,height,fourcc);
 if(vpu_sc8180x_reorder() && t)pthread_mutex_unlock(&t->owner_mutex);
 return ret;
}

void
vpu_surfaces_free(struct vpu_surfaces *t, VASurfaceID id)
{
	int i;

	if (!t)
		return;
	for (i = 0; i < t->n; i++) {
		struct vpu_surface *s = &t->s[i];

		if (s->id != id)
			continue;
		if (s->owner)
			pthread_mutex_lock(&s->owner->mutex);
		if (s->owner)
			(void)finish_vk_surface(s->owner, s->id, 1);
		if (s->owner) {
			if (s->owner->vk_copy != t->vk_copy)
				vpu_vk_copy_forget(s->owner->vk_copy, s->backing_serial);
			vpu_gles_copy_forget(s->owner->gles_copy, s->backing_serial);
		}
		vpu_vk_copy_forget(t->vk_copy, s->backing_serial);
		vpu_vpp_forget(s->backing_serial);
		if (s->owner && s->owner->dec_open &&
		    (s->write_started || s->fence_token))
			(vpu_sc8180x_present()?surface_cancel_write(s->owner->session,s):surface_finish_write(s->owner->session,s));
		if (s->bmap && s->bmap != MAP_FAILED)
			munmap(s->bmap, s->bsize);
		close(s->bfd);
		if (s->owner)
			pthread_mutex_unlock(&s->owner->mutex);
		t->s[i] = t->s[t->n - 1];
		t->n--;
		return;
	}
}

/* Actual NV12 layout of @s: what its owning engine negotiated for CAPTURE,
 * or the aligned coded size before a session exists.  Export/derive must
 * describe buffers with these values, never with assumptions, or clients
 * read garbled rows. */
void
surface_layout(const struct vpu_surface *s, unsigned int *pitch,
	       unsigned int *width, unsigned int *height)
{
	unsigned int p = surface_pitch(s->sw, s->fourcc);
	unsigned int w = s->sw;
	unsigned int h = ALIGN_TO(s->sh, 32);

	if (!s->own_layout && s->owner && s->owner->dec_open) {
		unsigned int negotiated_pitch = 0;
		unsigned int negotiated_width = 0;
		unsigned int negotiated_height = 0;

		vpu_platform_session_capture_layout(s->owner->session, &negotiated_pitch,
					   &negotiated_width,
					   &negotiated_height);
		if (negotiated_pitch && negotiated_width && negotiated_height) {
			p = negotiated_pitch;
			w = negotiated_width;
			h = negotiated_height;
		}
	}
	*pitch = p;
	*width = w;
	*height = h;
}

static int
surface_initialize(struct vpu_surfaces *t, struct vpu_surface *s)
{
	unsigned int pitch, width, height;

	if (s->initialized)
		return 0;
	if (surface_is_rgb32(s->fourcc)) {
		if (s->bmap && s->bmap != MAP_FAILED)
			memset(s->bmap, 0, s->bsize);
		s->initialized = 1;
		return 0;
	}
	surface_layout(s, &pitch, &width, &height);
	int ret = surface_fill_black_parallel(t, s->bfd, s->bmap, pitch, height, s->fourcc);
	if (ret)
		return ret;
	s->initialized = 1;
	return 0;
}

int
vpu_surfaces_sync(struct vpu_surfaces *t, VASurfaceID id)
{
 if(vpu_sc8180x_reorder()) {
  struct vpu_decode_ctx *owner;
  int result;
  pthread_mutex_lock(&t->owner_mutex);
  struct vpu_surface *surface=surfs_find(t,id);
  if(!surface){pthread_mutex_unlock(&t->owner_mutex);return -EINVAL;}
  if(vpu_sc8180x_present() && surface->present_write_failed){pthread_mutex_unlock(&t->owner_mutex);return -EIO;}
  if(!surface->queued || surface->decoded){pthread_mutex_unlock(&t->owner_mutex);return 0;}
  owner=surface->owner;
  if(!owner){pthread_mutex_unlock(&t->owner_mutex);return -EIO;}
  pthread_mutex_lock(&owner->lifetime_mutex);owner->sync_refs++;pthread_mutex_unlock(&owner->lifetime_mutex);
  pthread_mutex_unlock(&t->owner_mutex);
  result=vpu_decode_sync(owner,id);
  pthread_mutex_lock(&owner->lifetime_mutex);
  if(!--owner->sync_refs)pthread_cond_broadcast(&owner->lifetime_changed);
  pthread_mutex_unlock(&owner->lifetime_mutex);
  return result;
 }

	struct vpu_surface *s = surfs_find(t, id);

	/* Never-queued and already-decoded surfaces succeed without
	 * draining anything: Chrome syncs freshly allocated pool surfaces
	 * before exporting them and must not get spurious timeouts. */
	if (!s)
		return -EINVAL;
	/* A surface that has not been decoded into during the current stream
	 * epoch still holds pre-seek pixels.  Backfill it with the newest frame
	 * of this epoch (or black) before the client can present it. */
	if (s->epoch != t->epoch) {
		surfs_backfill_stale(t, s);
		return 0;
	}
	if (!s->queued || s->decoded)
		return 0;
	/* Drain whichever engine queued this picture; with one engine per
	 * context that is exactly the context still holding the stream. */
	if (s->owner) {
		int r = vpu_decode_sync(s->owner, id);

		DBG("[surfs_sync] id=%u -> engine sync r=%d\n", id, r);
		return r;
	}
	return 0;
}

int
vpu_surfaces_ready(struct vpu_surfaces *t, VASurfaceID id)
{
	struct vpu_surface *s = surfs_find(t, id);

	if(vpu_sc8180x_reorder()) {
  pthread_mutex_lock(&t->owner_mutex);int ready=s?s->decoded:0;pthread_mutex_unlock(&t->owner_mutex);return ready;
 }
	return s ? s->decoded : 0;
}

int
vpu_surfaces_valid(struct vpu_surfaces *t, VASurfaceID id)
{
	return surfs_find(t, id) != NULL;
}

int
vpu_surfaces_export(struct vpu_surfaces *t, VASurfaceID id, int *fd,
		  unsigned int *pitch, unsigned int *size,
		  unsigned int *width, unsigned int *height,
		  unsigned int *fourcc)
{
	struct vpu_surface *s = surfs_find(t, id);
	int exported_fd;
	unsigned int p, w, h;

	if (!s)
		return -1;
 if(vpu_sc8180x_present()) {
  if(vpu_surfaces_sync(t,id))return -1;
  if(s->present_write_failed || s->write_started || s->fence_token || (s->generation && !s->decoded))return -1;
 }
	/* VA surface contents are not observable until export/derive/get-image.
	 * Keep decode-only pools lazy so allocating dozens of 4K P010 surfaces
	 * does not write gigabytes of neutral-black pixels that no client reads. */
	if(surface_initialize(t, s))return -EIO;
	surface_layout(s, &p, &w, &h);
	/* vaExportSurfaceHandle transfers ownership of every returned object
	 * fd to the caller.  Keep the driver's backing fd private: Chrome
	 * closes the exported fd after importing it, and returning s->bfd
	 * directly caused a double-close/FD-reuse crash in the GPU process. */
	exported_fd = fcntl(s->bfd, F_DUPFD_CLOEXEC, 0);
	if (exported_fd < 0)
		return -1;
	/* If this backing is reused for a later picture, legacy Adreno may have
	 * imported it before the new reservation fence was attached. */
	s->exported = 1;
	*fd = exported_fd;
	*pitch = p;
	*size = s->bsize;
	*width = w;
	*height = h;
	*fourcc = s->fourcc;
	return 0;
}

static int
surfaces_buffer(struct vpu_surfaces *t, VASurfaceID id, void **mem,
		unsigned int *pitch, unsigned int *size,
		unsigned int *width, unsigned int *height,
		unsigned int *fourcc, int initialize)
{
	struct vpu_surface *s = surfs_find(t, id);
	unsigned int p, w, h;

	if (!s)
		return -1;
	if (initialize)
		if(surface_initialize(t, s))return -EIO;
	surface_layout(s, &p, &w, &h);
	*mem = s->bmap;
	*pitch = p;
	*size = s->bsize;
	*width = w;
	*height = h;
	*fourcc = s->fourcc;
	return 0;
}

int
vpu_surfaces_buffer(struct vpu_surfaces *t, VASurfaceID id, void **mem,
		  unsigned int *pitch, unsigned int *size,
		  unsigned int *width, unsigned int *height,
		  unsigned int *fourcc)
{
	return surfaces_buffer(t, id, mem, pitch, size, width, height, fourcc, 1);
}

int
vpu_surfaces_peek_buffer(struct vpu_surfaces *t, VASurfaceID id, void **mem,
		  unsigned int *pitch, unsigned int *size,
		  unsigned int *width, unsigned int *height,
		  unsigned int *fourcc)
{
	return surfaces_buffer(t, id, mem, pitch, size, width, height, fourcc, 0);
}
