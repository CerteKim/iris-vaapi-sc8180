// SPDX-License-Identifier: GPL-2.0-or-later
#include "gles_copy.h"

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl32.h>
#include <GLES2/gl2ext.h>
#include <drm_fourcc.h>
#include <errno.h>
#include <fcntl.h>
#include <gbm.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

enum { WIDTH = 3840, HEIGHT = 2160, SCANLINES = 2176, MAX_IMPORTS = 192 };

struct plane {
	EGLImageKHR image;
	GLuint texture;
};

struct imported_nv12 {
	uint64_t key;
	struct plane planes[2];
};

struct vpu_gles_copy {
	int fd, submission_fd;
	struct gbm_device *gbm;
	EGLDisplay display;
	EGLContext context;
	PFNEGLCREATEIMAGEKHRPROC create_image;
	PFNEGLDESTROYIMAGEKHRPROC destroy_image;
	PFNGLEGLIMAGETARGETTEXTURE2DOESPROC bind_image;
	GLuint fb[2];
	struct imported_nv12 images[MAX_IMPORTS];
};

struct saved_context {
	EGLDisplay display;
	EGLContext context;
	EGLSurface draw, read;
	EGLenum api;
};

static int use_context(struct vpu_gles_copy *copy, struct saved_context *save)
{
	*save = (struct saved_context){
		.display = eglGetCurrentDisplay(), .context = eglGetCurrentContext(),
		.draw = eglGetCurrentSurface(EGL_DRAW), .read = eglGetCurrentSurface(EGL_READ),
		.api = eglQueryAPI(),
	};
	if (eglBindAPI(EGL_OPENGL_ES_API) &&
	    eglMakeCurrent(copy->display, EGL_NO_SURFACE, EGL_NO_SURFACE, copy->context))
		return 0;
	(void)eglBindAPI(save->api);
	return -EIO;
}

static int restore_context(struct vpu_gles_copy *copy, const struct saved_context *save)
{
	if (!eglMakeCurrent(copy->display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT) ||
	    !eglBindAPI(save->api))
		return -EIO;
	if (save->context != EGL_NO_CONTEXT &&
	    !eglMakeCurrent(save->display, save->draw, save->read, save->context))
		return -EIO;
	return 0;
}

/* Use a native wait so the private copy context uses explicit synchronization.
 * The caller has already waited old surface users at fence attachment and
 * the copy must not wait on the new Iris fence that it will complete. */
static int enable_explicit_sync(struct vpu_gles_copy *copy)
{
	PFNEGLCREATESYNCKHRPROC create = (PFNEGLCREATESYNCKHRPROC)eglGetProcAddress("eglCreateSyncKHR");
	PFNEGLDESTROYSYNCKHRPROC destroy = (PFNEGLDESTROYSYNCKHRPROC)eglGetProcAddress("eglDestroySyncKHR");
	PFNEGLDUPNATIVEFENCEFDANDROIDPROC export =
		(PFNEGLDUPNATIVEFENCEFDANDROIDPROC)eglGetProcAddress("eglDupNativeFenceFDANDROID");
	PFNEGLWAITSYNCKHRPROC wait = (PFNEGLWAITSYNCKHRPROC)eglGetProcAddress("eglWaitSyncKHR");
	EGLint args[] = { EGL_SYNC_NATIVE_FENCE_FD_ANDROID, -1, EGL_NONE };
	EGLSyncKHR sync;
	GLuint color;
	int fd, ret;

	if (!create || !destroy || !export || !wait)
		return -ENOTSUP;
	glBindFramebuffer(GL_DRAW_FRAMEBUFFER, copy->fb[0]);
	glGenRenderbuffers(1, &color);
	glBindRenderbuffer(GL_RENDERBUFFER, color);
	glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, 1, 1);
	glFramebufferRenderbuffer(GL_DRAW_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
				  GL_RENDERBUFFER, color);
	glClear(GL_COLOR_BUFFER_BIT);
	glDeleteRenderbuffers(1, &color);
	if (glGetError() != GL_NO_ERROR)
		return -EIO;
	sync = create(copy->display, EGL_SYNC_NATIVE_FENCE_ANDROID, NULL);
	if (sync == EGL_NO_SYNC_KHR)
		return -EIO;
	glFlush();
	fd = export(copy->display, sync);
	destroy(copy->display, sync);
	if (fd < 0)
		return -EIO;
	args[1] = fd;
	sync = create(copy->display, EGL_SYNC_NATIVE_FENCE_ANDROID, args);
	if (sync == EGL_NO_SYNC_KHR) {
		close(fd);
		return -EIO;
	}
	ret = wait(copy->display, sync, 0) == EGL_TRUE ? 0 : -EIO;
	destroy(copy->display, sync);
	return ret;
}

static void destroy_copy(struct vpu_gles_copy *copy);

static struct vpu_gles_copy *create_copy(int render_fd)
{
	static const EGLint attrs[] = { EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE };
	struct saved_context previous;
	struct vpu_gles_copy *copy = calloc(1, sizeof(*copy));
	const char *renderer;
	EGLenum api;
	int ret;

	if (!copy)
		return NULL;
	struct stat expected, opened;
	copy->submission_fd = -1;
	copy->fd = open("/dev/dri/renderD128", O_RDWR | O_CLOEXEC);
	if (copy->fd < 0 || fstat(render_fd, &expected) || fstat(copy->fd, &opened) ||
	    !S_ISCHR(opened.st_mode) || expected.st_rdev != opened.st_rdev) {
		fprintf(stderr, "[private-render] independent open failed errno=%d\n", errno);
		goto fail;
	}
	fprintf(stderr, "[private-render] independent open succeeded\n");
	if (copy->fd < 0)
		goto fail;
	copy->gbm = gbm_create_device(copy->fd);
	if (!copy->gbm)
		goto fail;
	copy->display = eglGetPlatformDisplay(EGL_PLATFORM_GBM_KHR, copy->gbm, NULL);
	if (copy->display == EGL_NO_DISPLAY || !eglInitialize(copy->display, NULL, NULL))
		goto fail;
	api = eglQueryAPI();
	if (!eglBindAPI(EGL_OPENGL_ES_API))
		goto fail;
	copy->context = eglCreateContext(copy->display, (EGLConfig)0, EGL_NO_CONTEXT, attrs);
	(void)eglBindAPI(api);
	if (copy->context == EGL_NO_CONTEXT || use_context(copy, &previous))
		goto fail;
	renderer = (const char *)glGetString(GL_RENDERER);
	copy->create_image = (PFNEGLCREATEIMAGEKHRPROC)eglGetProcAddress("eglCreateImageKHR");
	copy->destroy_image = (PFNEGLDESTROYIMAGEKHRPROC)eglGetProcAddress("eglDestroyImageKHR");
	copy->bind_image = (PFNGLEGLIMAGETARGETTEXTURE2DOESPROC)eglGetProcAddress("glEGLImageTargetTexture2DOES");
	glGenFramebuffers(2, copy->fb);
	ret = renderer && strstr(renderer, "FD680") && copy->create_image &&
		copy->destroy_image && copy->bind_image ? enable_explicit_sync(copy) : -ENOTSUP;
	if (restore_context(copy, &previous) || ret)
		goto fail;
	fprintf(stderr, "vpu-vaapi: prepared EGL context on FD680\n");
	return copy;
fail:
	fprintf(stderr, "vpu-vaapi: FD680 EGL transfer init failed (EGL %#x)\n", eglGetError());
	destroy_copy(copy);
	return NULL;
}

static void delete_image(struct vpu_gles_copy *copy, struct imported_nv12 *entry)
{
	for (unsigned int i = 0; i < 2; i++) {
		glDeleteTextures(1, &entry->planes[i].texture);
		if (entry->planes[i].image)
			copy->destroy_image(copy->display, entry->planes[i].image);
	}
	memset(entry, 0, sizeof(*entry));
}

static struct imported_nv12 *import_image(struct vpu_gles_copy *copy, uint64_t key, int fd)
{
	struct imported_nv12 *entry = NULL;

	for (unsigned int i = 0; i < MAX_IMPORTS; i++) {
		if (copy->images[i].key == key)
			return &copy->images[i];
		if (!copy->images[i].key && !entry)
			entry = &copy->images[i];
	}
	if (!entry)
		return NULL;
	for (unsigned int i = 0; i < 2; i++) {
		const EGLint attr[] = {
			EGL_WIDTH, i ? WIDTH / 2 : WIDTH,
			EGL_HEIGHT, i ? HEIGHT / 2 : HEIGHT,
			EGL_LINUX_DRM_FOURCC_EXT, i ? DRM_FORMAT_GR88 : DRM_FORMAT_R8,
			EGL_DMA_BUF_PLANE0_FD_EXT, fd,
			EGL_DMA_BUF_PLANE0_OFFSET_EXT, i ? WIDTH * SCANLINES : 0,
			EGL_DMA_BUF_PLANE0_PITCH_EXT, WIDTH,
			EGL_DMA_BUF_PLANE0_MODIFIER_LO_EXT, 0,
			EGL_DMA_BUF_PLANE0_MODIFIER_HI_EXT, 0,
			EGL_NONE,
		};
		struct plane *plane = &entry->planes[i];

		plane->image = copy->create_image(copy->display, EGL_NO_CONTEXT,
						  EGL_LINUX_DMA_BUF_EXT, NULL, attr);
		if (plane->image == EGL_NO_IMAGE_KHR)
			goto fail;
		glGenTextures(1, &plane->texture);
		glBindTexture(GL_TEXTURE_2D, plane->texture);
		copy->bind_image(GL_TEXTURE_2D, plane->image);
		if (glGetError() != GL_NO_ERROR)
			goto fail;
	}
	entry->key = key;
	return entry;
fail:
	delete_image(copy, entry);
	return NULL;
}

int vpu_gles_submit_enabled(void)
{
	const char *enabled = getenv("VPU_TEST_GPU_SUBMIT");
	const char *implicit = getenv("disable_explicit_sync_heuristic");
	return enabled && !strcmp(enabled, "1") && implicit && !strcmp(implicit, "true");
}

int vpu_gles_take_fence(struct vpu_gles_copy *copy)
{
	int fd = copy->submission_fd;
	copy->submission_fd = -1;
	return fd;
}

int vpu_gles_copy_nv12(struct vpu_gles_copy *copy, uint64_t input_key, int input_fd,
		       uint64_t output_key, int output_fd)
{
	struct imported_nv12 *input, *output;
	struct saved_context previous;
	int ret = -EIO;

	if (!input_key || !output_key || use_context(copy, &previous))
		return -EINVAL;
	input = import_image(copy, input_key, input_fd);
	output = import_image(copy, output_key, output_fd);
	if (!input || !output)
		goto out;

	glBindFramebuffer(GL_READ_FRAMEBUFFER, copy->fb[0]);
	glBindFramebuffer(GL_DRAW_FRAMEBUFFER, copy->fb[1]);
	for (unsigned int i = 0; i < 2; i++) {
		int w = i ? WIDTH / 2 : WIDTH;
		int h = i ? HEIGHT / 2 : HEIGHT;

		glFramebufferTexture2D(GL_READ_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D,
				       input->planes[i].texture, 0);
		glFramebufferTexture2D(GL_DRAW_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D,
				       output->planes[i].texture, 0);
		if (glCheckFramebufferStatus(GL_READ_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE ||
		    glCheckFramebufferStatus(GL_DRAW_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
			goto out;
		glBlitFramebuffer(0, 0, w, h, 0, 0, w, h, GL_COLOR_BUFFER_BIT, GL_NEAREST);
	}
	ret = glGetError() == GL_NO_ERROR ? 0 : -EIO;
out:
	/* Finish any submitted work before the caller signals or cancels its fence. */
	if (!ret && vpu_gles_submit_enabled()) {
		PFNEGLCREATESYNCKHRPROC create = (void *)eglGetProcAddress("eglCreateSyncKHR");
		PFNEGLDESTROYSYNCKHRPROC destroy = (void *)eglGetProcAddress("eglDestroySyncKHR");
		PFNEGLDUPNATIVEFENCEFDANDROIDPROC get_fd = (void *)eglGetProcAddress("eglDupNativeFenceFDANDROID");
		EGLSyncKHR sync = create(copy->display, EGL_SYNC_NATIVE_FENCE_ANDROID, NULL);
		glFlush();
		if (sync != EGL_NO_SYNC_KHR) {
			copy->submission_fd = get_fd(copy->display, sync);
			destroy(copy->display, sync);
		}
		if (copy->submission_fd < 0)
			glFinish();
	} else {
		glFinish();
	}
	if (restore_context(copy, &previous))
		ret = -EIO;
	return ret;
}

void vpu_gles_copy_forget(struct vpu_gles_copy *copy, uint64_t key)
{
	struct saved_context previous;

	if (!copy || !key)
		return;
	for (unsigned int i = 0; i < MAX_IMPORTS; i++) {
		if (copy->images[i].key != key)
			continue;
		if (!use_context(copy, &previous)) {
			delete_image(copy, &copy->images[i]);
			(void)restore_context(copy, &previous);
		}
		return;
	}
}

static void destroy_copy(struct vpu_gles_copy *copy)
{
	struct saved_context previous;

	if (!copy)
		return;
	if (copy->context && !use_context(copy, &previous)) {
		for (unsigned int i = 0; i < MAX_IMPORTS; i++)
			if (copy->images[i].key)
				delete_image(copy, &copy->images[i]);
		glDeleteFramebuffers(2, copy->fb);
		(void)restore_context(copy, &previous);
	}
	if (copy->context)
		eglDestroyContext(copy->display, copy->context);
	if (copy->display)
		eglTerminate(copy->display);
	if (copy->gbm)
		gbm_device_destroy(copy->gbm);
	if (copy->fd >= 0)
		close(copy->fd);
	free(copy);
}

/* Chrome probes VA capabilities while preparing the GPU process, then
 * terminates that VADisplay. Keep one private context for the decode display.
 * The Book S firmware path has a single active session. */
static pthread_mutex_t prepared_lock = PTHREAD_MUTEX_INITIALIZER;
static struct vpu_gles_copy *prepared;
static dev_t prepared_device;
static int in_use, tried_prepare;

void vpu_gles_copy_prepare(int render_fd)
{
	struct stat info;

	pthread_mutex_lock(&prepared_lock);
	if (!tried_prepare && !fstat(render_fd, &info) && S_ISCHR(info.st_mode)) {
		tried_prepare = 1;
		prepared = create_copy(render_fd);
		prepared_device = info.st_rdev;
	}
	pthread_mutex_unlock(&prepared_lock);
}

struct vpu_gles_copy *vpu_gles_copy_take(int render_fd)
{
	struct vpu_gles_copy *copy = NULL;
	struct stat info;

	pthread_mutex_lock(&prepared_lock);
	if (prepared && !in_use && !fstat(render_fd, &info) &&
	    S_ISCHR(info.st_mode) && info.st_rdev == prepared_device) {
		in_use = 1;
		copy = prepared;
		fprintf(stderr, "vpu-vaapi: GLES DMA-BUF transfer enabled on FD680\n");
	}
	pthread_mutex_unlock(&prepared_lock);
	return copy;
}

void vpu_gles_copy_return(struct vpu_gles_copy *copy)
{
	struct saved_context previous;

	if (!copy)
		return;
	pthread_mutex_lock(&prepared_lock);
	if (use_context(copy, &previous))
		goto failed;
	glBindFramebuffer(GL_FRAMEBUFFER, 0);
	glDeleteFramebuffers(2, copy->fb);
	glGenFramebuffers(2, copy->fb);
	glBindTexture(GL_TEXTURE_2D, 0);
	for (unsigned int i = 0; i < MAX_IMPORTS; i++)
		if (copy->images[i].key)
			delete_image(copy, &copy->images[i]);
	if (restore_context(copy, &previous))
		goto failed;
	in_use = 0;
	pthread_mutex_unlock(&prepared_lock);
	return;
failed:
	prepared = NULL;
	pthread_mutex_unlock(&prepared_lock);
	destroy_copy(copy);
}

__attribute__((destructor))
static void release_prepared_copy(void)
{
	destroy_copy(prepared);
}
