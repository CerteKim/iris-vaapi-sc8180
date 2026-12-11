// SPDX-License-Identifier: GPL-2.0-or-later
/* Hardware VAEntrypointVideoProc (VPP) backend on Adreno FD680 (GLES3 +
 * EGL_EXT_image_dma_buf_import_modifiers) with per-surface EGLImage/GLuint
 * LRU cache and native NV12_UBWC (DRM_FORMAT_MOD_QCOM_COMPRESSED) sampling.
 * Supports zero-copy RGB32 <-> NV12 CSC (BT.601/BT.709) and bilinear
 * scaling/crop for Chrome VaapiVideoEncodeAccelerator & FFmpeg scale_vaapi. */

#define _GNU_SOURCE

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl3.h>
#include <GLES2/gl2ext.h>
#include <drm_fourcc.h>
#include <errno.h>
#include <fcntl.h>
#include <gbm.h>
#include <linux/dma-buf.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include "vpp.h"

#ifndef DRM_FORMAT_MOD_QCOM_COMPRESSED
#define DRM_FORMAT_MOD_QCOM_COMPRESSED fourcc_mod_code(QCOM, 1)
#endif
#ifndef EGL_DMA_BUF_PLANE0_MODIFIER_LO_EXT
#define EGL_DMA_BUF_PLANE0_MODIFIER_LO_EXT 0x3443
#define EGL_DMA_BUF_PLANE0_MODIFIER_HI_EXT 0x3444
#define EGL_DMA_BUF_PLANE1_MODIFIER_LO_EXT 0x3445
#define EGL_DMA_BUF_PLANE1_MODIFIER_HI_EXT 0x3446
#endif

#define VPP_CACHE_SLOTS 64

struct vpp_cached_surf {
	uint64_t serial;
	uint64_t modifier;
	uint64_t last_used;
	unsigned int fourcc;
	unsigned int width;
	unsigned int height;
	unsigned int pitch[2];
	unsigned int offset[2];
	int is_external_oes;
	EGLImageKHR img[2];
	GLuint tex[2];
};

struct vpu_vpp_gl {
	pthread_mutex_t lock;
	int fd;
	struct gbm_device *gbm;
	EGLDisplay display;
	EGLContext context;
	PFNEGLCREATEIMAGEKHRPROC create_image;
	PFNEGLDESTROYIMAGEKHRPROC destroy_image;
	PFNGLEGLIMAGETARGETTEXTURE2DOESPROC bind_tex;
	GLuint vao;
	GLuint fbo;
	GLuint prog_copy;
	GLuint prog_rgb_to_y;
	GLuint prog_rgb_to_uv;
	GLuint prog_nv12_to_rgb;
	GLuint prog_ext_to_rgb;
	GLuint prog_ext_to_y;
	GLuint prog_ext_to_uv;
	struct vpp_cached_surf cache[VPP_CACHE_SLOTS];
	uint64_t use_clock;
	int initialized;
	int failed;
};

static struct vpu_vpp_gl g_vpp_gl = {
	.lock = PTHREAD_MUTEX_INITIALIZER,
	.fd = -1,
};

struct vpp_saved_egl {
	EGLDisplay display;
	EGLContext context;
	EGLSurface draw;
	EGLSurface read;
	EGLenum api;
};

static int
vpp_use_gl(struct vpu_vpp_gl *g, struct vpp_saved_egl *save)
{
	*save = (struct vpp_saved_egl){
		.display = eglGetCurrentDisplay(),
		.context = eglGetCurrentContext(),
		.draw = eglGetCurrentSurface(EGL_DRAW),
		.read = eglGetCurrentSurface(EGL_READ),
		.api = eglQueryAPI(),
	};
	if (eglBindAPI(EGL_OPENGL_ES_API) &&
	    eglMakeCurrent(g->display, EGL_NO_SURFACE, EGL_NO_SURFACE, g->context))
		return 0;
	(void)eglBindAPI(save->api);
	return -EIO;
}

static void
vpp_restore_gl(struct vpu_vpp_gl *g, const struct vpp_saved_egl *save)
{
	(void)eglMakeCurrent(g->display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
	(void)eglBindAPI(save->api);
	if (save->context != EGL_NO_CONTEXT)
		(void)eglMakeCurrent(save->display, save->draw, save->read, save->context);
}

static const char *k_vs_src =
	"#version 300 es\n"
	"uniform vec4 u_uv_rect;\n"
	"out vec2 v_uv;\n"
	"void main() {\n"
	"  vec2 p = vec2((gl_VertexID == 1) ? 3.0 : -1.0,\n"
	"                (gl_VertexID == 2) ? 3.0 : -1.0);\n"
	"  gl_Position = vec4(p, 0.0, 1.0);\n"
	"  vec2 t = p * 0.5 + 0.5;\n"
	"  v_uv = u_uv_rect.xy + t * u_uv_rect.zw;\n"
	"}\n";

static const char *k_fs_copy =
	"#version 300 es\n"
	"precision highp float;\n"
	"uniform sampler2D u_tex0;\n"
	"in vec2 v_uv;\n"
	"out vec4 o_col;\n"
	"void main() {\n"
	"  o_col = texture(u_tex0, v_uv);\n"
	"}\n";

static const char *k_fs_rgb_to_y =
	"#version 300 es\n"
	"precision highp float;\n"
	"uniform sampler2D u_tex0;\n"
	"uniform float u_bt709;\n"
	"in vec2 v_uv;\n"
	"out vec4 o_col;\n"
	"void main() {\n"
	"  vec3 rgb = texture(u_tex0, v_uv).rgb;\n"
	"  vec3 kr = mix(vec3(0.256788, 0.504129, 0.097906),\n"
	"                vec3(0.182586, 0.614231, 0.062007), u_bt709);\n"
	"  float y = dot(rgb, kr) + (16.0 / 255.0);\n"
	"  o_col = vec4(clamp(y, 0.0, 1.0), 0.0, 0.0, 1.0);\n"
	"}\n";

static const char *k_fs_rgb_to_uv =
	"#version 300 es\n"
	"precision highp float;\n"
	"uniform sampler2D u_tex0;\n"
	"uniform float u_bt709;\n"
	"in vec2 v_uv;\n"
	"out vec4 o_col;\n"
	"void main() {\n"
	"  vec3 rgb = texture(u_tex0, v_uv).rgb;\n"
	"  vec3 ku = mix(vec3(-0.148223, -0.290993,  0.439216),\n"
	"                vec3(-0.100644, -0.338572,  0.439216), u_bt709);\n"
	"  vec3 kv = mix(vec3( 0.439216, -0.367788, -0.071427),\n"
	"                vec3( 0.439216, -0.398942, -0.040274), u_bt709);\n"
	"  float u = dot(rgb, ku) + (128.0 / 255.0);\n"
	"  float v = dot(rgb, kv) + (128.0 / 255.0);\n"
	"  o_col = vec4(clamp(u, 0.0, 1.0), clamp(v, 0.0, 1.0), 0.0, 1.0);\n"
	"}\n";

static const char *k_fs_nv12_to_rgb =
	"#version 300 es\n"
	"precision highp float;\n"
	"uniform sampler2D u_tex0;\n"
	"uniform sampler2D u_tex1;\n"
	"uniform float u_bt709;\n"
	"in vec2 v_uv;\n"
	"out vec4 o_col;\n"
	"void main() {\n"
	"  float y = (texture(u_tex0, v_uv).r - (16.0 / 255.0)) * 1.16438356;\n"
	"  vec2 uv = texture(u_tex1, v_uv).rg - vec2(128.0 / 255.0);\n"
	"  float r = y + mix(1.59602678, 1.79274107, u_bt709) * uv.y;\n"
	"  float g = y - mix(0.39176229, 0.21324861, u_bt709) * uv.x\n"
	"              - mix(0.81296765, 0.53290933, u_bt709) * uv.y;\n"
	"  float b = y + mix(2.01723214, 2.11240179, u_bt709) * uv.x;\n"
	"  o_col = vec4(clamp(vec3(r, g, b), 0.0, 1.0), 1.0);\n"
	"}\n";

/* External OES shaders for hardware-sampled NV12_UBWC (QCOM_COMPRESSED). */
static const char *k_fs_ext_to_rgb =
	"#version 300 es\n"
	"#extension GL_OES_EGL_image_external_essl3 : require\n"
	"precision highp float;\n"
	"uniform samplerExternalOES u_tex0;\n"
	"in vec2 v_uv;\n"
	"out vec4 o_col;\n"
	"void main() {\n"
	"  o_col = vec4(texture(u_tex0, v_uv).rgb, 1.0);\n"
	"}\n";

static const char *k_fs_ext_to_y =
	"#version 300 es\n"
	"#extension GL_OES_EGL_image_external_essl3 : require\n"
	"precision highp float;\n"
	"uniform samplerExternalOES u_tex0;\n"
	"uniform float u_bt709;\n"
	"in vec2 v_uv;\n"
	"out vec4 o_col;\n"
	"void main() {\n"
	"  vec3 rgb = texture(u_tex0, v_uv).rgb;\n"
	"  vec3 kr = mix(vec3(0.256788, 0.504129, 0.097906),\n"
	"                vec3(0.182586, 0.614231, 0.062007), u_bt709);\n"
	"  float y = dot(rgb, kr) + (16.0 / 255.0);\n"
	"  o_col = vec4(clamp(y, 0.0, 1.0), 0.0, 0.0, 1.0);\n"
	"}\n";

static const char *k_fs_ext_to_uv =
	"#version 300 es\n"
	"#extension GL_OES_EGL_image_external_essl3 : require\n"
	"precision highp float;\n"
	"uniform samplerExternalOES u_tex0;\n"
	"uniform float u_bt709;\n"
	"in vec2 v_uv;\n"
	"out vec4 o_col;\n"
	"void main() {\n"
	"  vec3 rgb = texture(u_tex0, v_uv).rgb;\n"
	"  vec3 ku = mix(vec3(-0.148223, -0.290993,  0.439216),\n"
	"                vec3(-0.100644, -0.338572,  0.439216), u_bt709);\n"
	"  vec3 kv = mix(vec3( 0.439216, -0.367788, -0.071427),\n"
	"                vec3( 0.439216, -0.398942, -0.040274), u_bt709);\n"
	"  float u = dot(rgb, ku) + (128.0 / 255.0);\n"
	"  float v = dot(rgb, kv) + (128.0 / 255.0);\n"
	"  o_col = vec4(clamp(u, 0.0, 1.0), clamp(v, 0.0, 1.0), 0.0, 1.0);\n"
	"}\n";

static GLuint
compile_shader(GLenum type, const char *src)
{
	GLuint sh = glCreateShader(type);
	GLint ok = 0;

	if (!sh)
		return 0;
	glShaderSource(sh, 1, &src, NULL);
	glCompileShader(sh);
	glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
	if (!ok) {
		char log[256] = {0};

		glGetShaderInfoLog(sh, sizeof(log), NULL, log);
		fprintf(stderr, "[vpu-vpp] shader compile failed: %s\n", log);
		glDeleteShader(sh);
		return 0;
	}
	return sh;
}

static GLuint
link_program(const char *vs_src, const char *fs_src)
{
	GLuint vs = compile_shader(GL_VERTEX_SHADER, vs_src);
	GLuint fs = compile_shader(GL_FRAGMENT_SHADER, fs_src);
	GLuint prog;
	GLint ok = 0;

	if (!vs || !fs) {
		if (vs) glDeleteShader(vs);
		if (fs) glDeleteShader(fs);
		return 0;
	}
	prog = glCreateProgram();
	glAttachShader(prog, vs);
	glAttachShader(prog, fs);
	glLinkProgram(prog);
	glDeleteShader(vs);
	glDeleteShader(fs);
	glGetProgramiv(prog, GL_LINK_STATUS, &ok);
	if (!ok) {
		char log[256] = {0};

		glGetProgramInfoLog(prog, sizeof(log), NULL, log);
		fprintf(stderr, "[vpu-vpp] program link failed: %s\n", log);
		glDeleteProgram(prog);
		return 0;
	}
	return prog;
}

static void
cache_evict_slot(struct vpu_vpp_gl *g, struct vpp_cached_surf *c)
{
	for (int i = 0; i < 2; i++) {
		if (c->tex[i])
			glDeleteTextures(1, &c->tex[i]);
		if (c->img[i])
			g->destroy_image(g->display, c->img[i]);
	}
	memset(c, 0, sizeof(*c));
}

void
vpu_vpp_forget(uint64_t serial)
{
	struct vpu_vpp_gl *g = &g_vpp_gl;
	struct vpp_saved_egl save;
	int found = 0;

	if (!serial)
		return;
	pthread_mutex_lock(&g->lock);
	if (!g->initialized) {
		pthread_mutex_unlock(&g->lock);
		return;
	}
	for (int i = 0; i < VPP_CACHE_SLOTS; i++) {
		if (g->cache[i].serial == serial) {
			found = 1;
			break;
		}
	}
	if (found && !vpp_use_gl(g, &save)) {
		for (int i = 0; i < VPP_CACHE_SLOTS; i++) {
			if (g->cache[i].serial == serial)
				cache_evict_slot(g, &g->cache[i]);
		}
		vpp_restore_gl(g, &save);
	}
	pthread_mutex_unlock(&g->lock);
}

static int
vpp_gl_ensure_init_locked(struct vpu_vpp_gl *g)
{
	static const EGLint attrs[] = { EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE };
	struct vpp_saved_egl save;
	EGLenum prev_api;

	if (g->initialized)
		return 0;
	if (g->failed)
		return -ENODEV;

	g->fd = open("/dev/dri/renderD128", O_RDWR | O_CLOEXEC);
	if (g->fd < 0)
		goto fail;
	g->gbm = gbm_create_device(g->fd);
	if (!g->gbm)
		goto fail;
	g->display = eglGetPlatformDisplay(EGL_PLATFORM_GBM_KHR, g->gbm, NULL);
	if (g->display == EGL_NO_DISPLAY || !eglInitialize(g->display, NULL, NULL))
		goto fail;
	prev_api = eglQueryAPI();
	if (!eglBindAPI(EGL_OPENGL_ES_API))
		goto fail;
	g->context = eglCreateContext(g->display, (EGLConfig)0, EGL_NO_CONTEXT, attrs);
	(void)eglBindAPI(prev_api);
	if (g->context == EGL_NO_CONTEXT || vpp_use_gl(g, &save))
		goto fail;

	g->create_image = (PFNEGLCREATEIMAGEKHRPROC)eglGetProcAddress("eglCreateImageKHR");
	g->destroy_image = (PFNEGLDESTROYIMAGEKHRPROC)eglGetProcAddress("eglDestroyImageKHR");
	g->bind_tex = (PFNGLEGLIMAGETARGETTEXTURE2DOESPROC)eglGetProcAddress("glEGLImageTargetTexture2DOES");
	if (!g->create_image || !g->destroy_image || !g->bind_tex) {
		vpp_restore_gl(g, &save);
		goto fail;
	}

	glGenVertexArrays(1, &g->vao);
	glGenFramebuffers(1, &g->fbo);
	g->prog_copy = link_program(k_vs_src, k_fs_copy);
	g->prog_rgb_to_y = link_program(k_vs_src, k_fs_rgb_to_y);
	g->prog_rgb_to_uv = link_program(k_vs_src, k_fs_rgb_to_uv);
	g->prog_nv12_to_rgb = link_program(k_vs_src, k_fs_nv12_to_rgb);
	g->prog_ext_to_rgb = link_program(k_vs_src, k_fs_ext_to_rgb);
	g->prog_ext_to_y = link_program(k_vs_src, k_fs_ext_to_y);
	g->prog_ext_to_uv = link_program(k_vs_src, k_fs_ext_to_uv);
	vpp_restore_gl(g, &save);

	if (!g->prog_copy || !g->prog_rgb_to_y || !g->prog_rgb_to_uv ||
	    !g->prog_nv12_to_rgb)
		goto fail;

	g->initialized = 1;
	fprintf(stderr, "vpu-vaapi: hardware VPP (GLES3 DMA-BUF CSC/scale + cache%s) enabled\n",
		g->prog_ext_to_rgb ? " + NV12_UBWC" : "");
	return 0;

fail:
	g->failed = 1;
	if (g->context != EGL_NO_CONTEXT && g->display != EGL_NO_DISPLAY)
		eglDestroyContext(g->display, g->context);
	if (g->display != EGL_NO_DISPLAY)
		eglTerminate(g->display);
	if (g->gbm)
		gbm_device_destroy(g->gbm);
	if (g->fd >= 0)
		close(g->fd);
	g->context = EGL_NO_CONTEXT;
	g->display = EGL_NO_DISPLAY;
	g->gbm = NULL;
	g->fd = -1;
	return -ENODEV;
}

static int
fourcc_is_rgb32(unsigned int fourcc)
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
	case DRM_FORMAT_ARGB8888:
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ABGR8888:
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_BGRA8888:
	case DRM_FORMAT_BGRX8888:
		return 1;
	default:
		return 0;
	}
}

static uint32_t
va_to_drm_rgb_fourcc(unsigned int fourcc)
{
	switch (fourcc) {
	case VA_FOURCC_BGRA:
	case DRM_FORMAT_ARGB8888:
		return DRM_FORMAT_ARGB8888;
	case VA_FOURCC_BGRX:
	case DRM_FORMAT_XRGB8888:
		return DRM_FORMAT_XRGB8888;
	case VA_FOURCC_RGBA:
	case DRM_FORMAT_ABGR8888:
		return DRM_FORMAT_ABGR8888;
	case VA_FOURCC_RGBX:
	case DRM_FORMAT_XBGR8888:
		return DRM_FORMAT_XBGR8888;
	case VA_FOURCC_ARGB:
	case DRM_FORMAT_BGRA8888:
		return DRM_FORMAT_BGRA8888;
	case VA_FOURCC_XRGB:
	case DRM_FORMAT_BGRX8888:
		return DRM_FORMAT_BGRX8888;
	default:
		return DRM_FORMAT_ARGB8888;
	}
}

static int
import_dmabuf_plane(struct vpu_vpp_gl *g, int fd, uint32_t drm_fmt,
		    unsigned int w, unsigned int h, unsigned int pitch,
		    unsigned int offset, uint64_t mod,
		    EGLImageKHR *out_img, GLuint *out_tex)
{
	EGLint attr[24];
	int n = 0;
	EGLImageKHR img;
	GLuint tex = 0;

	attr[n++] = EGL_WIDTH;
	attr[n++] = (EGLint)w;
	attr[n++] = EGL_HEIGHT;
	attr[n++] = (EGLint)h;
	attr[n++] = EGL_LINUX_DRM_FOURCC_EXT;
	attr[n++] = (EGLint)drm_fmt;
	attr[n++] = EGL_DMA_BUF_PLANE0_FD_EXT;
	attr[n++] = fd;
	attr[n++] = EGL_DMA_BUF_PLANE0_OFFSET_EXT;
	attr[n++] = (EGLint)offset;
	attr[n++] = EGL_DMA_BUF_PLANE0_PITCH_EXT;
	attr[n++] = (EGLint)pitch;
	if (mod != 0 && mod != DRM_FORMAT_MOD_INVALID) {
		attr[n++] = EGL_DMA_BUF_PLANE0_MODIFIER_LO_EXT;
		attr[n++] = (EGLint)(mod & 0xffffffffu);
		attr[n++] = EGL_DMA_BUF_PLANE0_MODIFIER_HI_EXT;
		attr[n++] = (EGLint)(mod >> 32);
	}
	attr[n++] = EGL_NONE;

	img = g->create_image(g->display, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT,
			      NULL, attr);
	if (img == EGL_NO_IMAGE_KHR)
		return -EIO;

	glGenTextures(1, &tex);
	glBindTexture(GL_TEXTURE_2D, tex);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
	g->bind_tex(GL_TEXTURE_2D, img);
	if (glGetError() != GL_NO_ERROR) {
		glDeleteTextures(1, &tex);
		g->destroy_image(g->display, img);
		return -EIO;
	}
	*out_img = img;
	*out_tex = tex;
	return 0;
}

static int
import_dmabuf_nv12_external(struct vpu_vpp_gl *g, const struct vpu_surface_encode_info *info,
			    EGLImageKHR *out_img, GLuint *out_tex)
{
	EGLint attr[32];
	int n = 0;
	EGLImageKHR img;
	GLuint tex = 0;

	attr[n++] = EGL_WIDTH;
	attr[n++] = (EGLint)info->width;
	attr[n++] = EGL_HEIGHT;
	attr[n++] = (EGLint)info->height;
	attr[n++] = EGL_LINUX_DRM_FOURCC_EXT;
	attr[n++] = (EGLint)DRM_FORMAT_NV12;
	attr[n++] = EGL_DMA_BUF_PLANE0_FD_EXT;
	attr[n++] = info->fd;
	attr[n++] = EGL_DMA_BUF_PLANE0_OFFSET_EXT;
	attr[n++] = (EGLint)info->offset[0];
	attr[n++] = EGL_DMA_BUF_PLANE0_PITCH_EXT;
	attr[n++] = (EGLint)info->pitch[0];
	attr[n++] = EGL_DMA_BUF_PLANE1_FD_EXT;
	attr[n++] = info->fd;
	attr[n++] = EGL_DMA_BUF_PLANE1_OFFSET_EXT;
	attr[n++] = (EGLint)info->offset[1];
	attr[n++] = EGL_DMA_BUF_PLANE1_PITCH_EXT;
	attr[n++] = (EGLint)info->pitch[1];
	if (info->modifier != 0 && info->modifier != DRM_FORMAT_MOD_INVALID) {
		attr[n++] = EGL_DMA_BUF_PLANE0_MODIFIER_LO_EXT;
		attr[n++] = (EGLint)(info->modifier & 0xffffffffu);
		attr[n++] = EGL_DMA_BUF_PLANE0_MODIFIER_HI_EXT;
		attr[n++] = (EGLint)(info->modifier >> 32);
		attr[n++] = EGL_DMA_BUF_PLANE1_MODIFIER_LO_EXT;
		attr[n++] = (EGLint)(info->modifier & 0xffffffffu);
		attr[n++] = EGL_DMA_BUF_PLANE1_MODIFIER_HI_EXT;
		attr[n++] = (EGLint)(info->modifier >> 32);
	}
	attr[n++] = EGL_NONE;

	img = g->create_image(g->display, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT,
			      NULL, attr);
	if (img == EGL_NO_IMAGE_KHR)
		return -EIO;

	glGenTextures(1, &tex);
	glBindTexture(GL_TEXTURE_EXTERNAL_OES, tex);
	glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
	glTexParameteri(GL_TEXTURE_EXTERNAL_OES, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
	g->bind_tex(GL_TEXTURE_EXTERNAL_OES, img);
	if (glGetError() != GL_NO_ERROR) {
		glDeleteTextures(1, &tex);
		g->destroy_image(g->display, img);
		return -EIO;
	}
	*out_img = img;
	*out_tex = tex;
	return 0;
}

static struct vpp_cached_surf *
cache_get_or_import(struct vpu_vpp_gl *g, const struct vpu_surface_encode_info *info,
		    int is_src)
{
	int rgb = fourcc_is_rgb32(info->fourcc);
	int want_ext = is_src && !rgb && info->modifier == DRM_FORMAT_MOD_QCOM_COMPRESSED;
	struct vpp_cached_surf *victim = NULL;
	int ret;

	for (int i = 0; i < VPP_CACHE_SLOTS; i++) {
		struct vpp_cached_surf *c = &g->cache[i];

		if (c->serial && c->serial == info->serial &&
		    c->fourcc == info->fourcc &&
		    c->width == info->width && c->height == info->height &&
		    c->modifier == info->modifier &&
		    c->is_external_oes == want_ext) {
			c->last_used = ++g->use_clock;
			return c;
		}
		if (!c->serial && !victim)
			victim = c;
	}
	if (!victim) {
		victim = &g->cache[0];
		for (int i = 1; i < VPP_CACHE_SLOTS; i++) {
			if (g->cache[i].last_used < victim->last_used)
				victim = &g->cache[i];
		}
		cache_evict_slot(g, victim);
	}

	if (want_ext) {
		ret = import_dmabuf_nv12_external(g, info, &victim->img[0], &victim->tex[0]);
	} else if (rgb) {
		ret = import_dmabuf_plane(g, info->fd, va_to_drm_rgb_fourcc(info->fourcc),
					  info->width, info->height,
					  info->pitch[0], info->offset[0], info->modifier,
					  &victim->img[0], &victim->tex[0]);
	} else {
		ret = import_dmabuf_plane(g, info->fd, DRM_FORMAT_R8,
					  info->width, info->height,
					  info->pitch[0], info->offset[0], info->modifier,
					  &victim->img[0], &victim->tex[0]);
		if (!ret)
			ret = import_dmabuf_plane(g, info->fd, DRM_FORMAT_GR88,
						  info->width / 2u, info->height / 2u,
						  info->pitch[1], info->offset[1], info->modifier,
						  &victim->img[1], &victim->tex[1]);
	}
	if (ret) {
		cache_evict_slot(g, victim);
		return NULL;
	}

	victim->serial = info->serial;
	victim->fourcc = info->fourcc;
	victim->width = info->width;
	victim->height = info->height;
	victim->pitch[0] = info->pitch[0];
	victim->pitch[1] = info->pitch[1];
	victim->offset[0] = info->offset[0];
	victim->offset[1] = info->offset[1];
	victim->modifier = info->modifier;
	victim->is_external_oes = want_ext;
	victim->last_used = ++g->use_clock;
	return victim;
}

static void
draw_pass(struct vpu_vpp_gl *g, GLuint prog, GLuint dst_tex,
	  int dst_x, int dst_y, int dst_w, int dst_h,
	  GLenum src_target, GLuint src_tex0, GLuint src_tex1,
	  float u0, float v0, float uw, float vh, float bt709)
{
	GLint loc;

	glBindFramebuffer(GL_FRAMEBUFFER, g->fbo);
	glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
			       GL_TEXTURE_2D, dst_tex, 0);
	glViewport(dst_x, dst_y, dst_w, dst_h);
	glUseProgram(prog);
	glBindVertexArray(g->vao);

	glActiveTexture(GL_TEXTURE0);
	glBindTexture(src_target, src_tex0);
	loc = glGetUniformLocation(prog, "u_tex0");
	if (loc >= 0)
		glUniform1i(loc, 0);

	if (src_tex1) {
		glActiveTexture(GL_TEXTURE1);
		glBindTexture(GL_TEXTURE_2D, src_tex1);
		loc = glGetUniformLocation(prog, "u_tex1");
		if (loc >= 0)
			glUniform1i(loc, 1);
	}

	loc = glGetUniformLocation(prog, "u_uv_rect");
	if (loc >= 0)
		glUniform4f(loc, u0, v0, uw, vh);

	loc = glGetUniformLocation(prog, "u_bt709");
	if (loc >= 0)
		glUniform1f(loc, bt709);

	glDrawArrays(GL_TRIANGLES, 0, 3);
}

static int
vpp_exec_gl(const struct vpu_surface_encode_info *src,
	    const struct vpu_surface_encode_info *dst,
	    const VARectangle *src_rect, const VARectangle *dst_rect,
	    int bt709)
{
	struct vpu_vpp_gl *g = &g_vpp_gl;
	struct vpp_saved_egl save;
	struct vpp_cached_surf *cs, *cd;
	int src_rgb = fourcc_is_rgb32(src->fourcc);
	int dst_rgb = fourcc_is_rgb32(dst->fourcc);
	float u0, v0, uw, vh;
	int ret = 0;

	if (!src->is_dmabuf || !dst->is_dmabuf || src->fd < 0 || dst->fd < 0)
		return -ENOTSUP;

	pthread_mutex_lock(&g->lock);
	ret = vpp_gl_ensure_init_locked(g);
	if (ret) {
		pthread_mutex_unlock(&g->lock);
		return ret;
	}
	if (vpp_use_gl(g, &save)) {
		pthread_mutex_unlock(&g->lock);
		return -EIO;
	}

	glDisable(GL_BLEND);
	glDisable(GL_DEPTH_TEST);
	glDisable(GL_SCISSOR_TEST);

	cs = cache_get_or_import(g, src, 1);
	cd = cs ? cache_get_or_import(g, dst, 0) : NULL;
	if (!cs || !cd) {
		ret = -EIO;
		goto cleanup;
	}

	u0 = (float)src_rect->x / (float)src->width;
	v0 = (float)src_rect->y / (float)src->height;
	uw = (float)src_rect->width / (float)src->width;
	vh = (float)src_rect->height / (float)src->height;

	if (cs->is_external_oes) {
		if (!g->prog_ext_to_rgb || !g->prog_ext_to_y || !g->prog_ext_to_uv) {
			ret = -ENOTSUP;
			goto cleanup;
		}
		if (dst_rgb) {
			draw_pass(g, g->prog_ext_to_rgb, cd->tex[0],
				  dst_rect->x, dst_rect->y, dst_rect->width, dst_rect->height,
				  GL_TEXTURE_EXTERNAL_OES, cs->tex[0], 0,
				  u0, v0, uw, vh, bt709 ? 1.0f : 0.0f);
		} else {
			draw_pass(g, g->prog_ext_to_y, cd->tex[0],
				  dst_rect->x, dst_rect->y, dst_rect->width, dst_rect->height,
				  GL_TEXTURE_EXTERNAL_OES, cs->tex[0], 0,
				  u0, v0, uw, vh, bt709 ? 1.0f : 0.0f);
			draw_pass(g, g->prog_ext_to_uv, cd->tex[1],
				  dst_rect->x / 2, dst_rect->y / 2,
				  (dst_rect->width + 1) / 2, (dst_rect->height + 1) / 2,
				  GL_TEXTURE_EXTERNAL_OES, cs->tex[0], 0,
				  u0, v0, uw, vh, bt709 ? 1.0f : 0.0f);
		}
	} else if (src_rgb && !dst_rgb) {
		draw_pass(g, g->prog_rgb_to_y, cd->tex[0],
			  dst_rect->x, dst_rect->y, dst_rect->width, dst_rect->height,
			  GL_TEXTURE_2D, cs->tex[0], 0,
			  u0, v0, uw, vh, bt709 ? 1.0f : 0.0f);
		draw_pass(g, g->prog_rgb_to_uv, cd->tex[1],
			  dst_rect->x / 2, dst_rect->y / 2,
			  (dst_rect->width + 1) / 2, (dst_rect->height + 1) / 2,
			  GL_TEXTURE_2D, cs->tex[0], 0,
			  u0, v0, uw, vh, bt709 ? 1.0f : 0.0f);
	} else if (!src_rgb && dst_rgb) {
		draw_pass(g, g->prog_nv12_to_rgb, cd->tex[0],
			  dst_rect->x, dst_rect->y, dst_rect->width, dst_rect->height,
			  GL_TEXTURE_2D, cs->tex[0], cs->tex[1],
			  u0, v0, uw, vh, bt709 ? 1.0f : 0.0f);
	} else if (!src_rgb && !dst_rgb) {
		draw_pass(g, g->prog_copy, cd->tex[0],
			  dst_rect->x, dst_rect->y, dst_rect->width, dst_rect->height,
			  GL_TEXTURE_2D, cs->tex[0], 0,
			  u0, v0, uw, vh, 0.0f);
		draw_pass(g, g->prog_copy, cd->tex[1],
			  dst_rect->x / 2, dst_rect->y / 2,
			  (dst_rect->width + 1) / 2, (dst_rect->height + 1) / 2,
			  GL_TEXTURE_2D, cs->tex[1], 0,
			  u0, v0, uw, vh, 0.0f);
	} else {
		draw_pass(g, g->prog_copy, cd->tex[0],
			  dst_rect->x, dst_rect->y, dst_rect->width, dst_rect->height,
			  GL_TEXTURE_2D, cs->tex[0], 0,
			  u0, v0, uw, vh, 0.0f);
	}

	glFinish();
	if (glGetError() != GL_NO_ERROR)
		ret = -EIO;

cleanup:
	glBindFramebuffer(GL_FRAMEBUFFER, 0);
	glBindTexture(GL_TEXTURE_2D, 0);
	glBindTexture(GL_TEXTURE_EXTERNAL_OES, 0);
	vpp_restore_gl(g, &save);
	pthread_mutex_unlock(&g->lock);
	return ret;
}

struct vpu_vpp_ctx {
	int render_fd;
	struct vpu_surfaces *surfs;
	VASurfaceID dst_surface;
	int has_param;
	int has_src_rect;
	int has_dst_rect;
	VARectangle src_rect;
	VARectangle dst_rect;
	VAProcPipelineParameterBuffer param;
};

struct vpu_vpp_ctx *
vpu_vpp_create(int render_fd, struct vpu_surfaces *surfs)
{
	struct vpu_vpp_ctx *ctx;

	if (!surfs)
		return NULL;
	ctx = calloc(1, sizeof(*ctx));
	if (!ctx)
		return NULL;
	ctx->render_fd = render_fd;
	ctx->surfs = surfs;
	ctx->dst_surface = VA_INVALID_SURFACE;
	return ctx;
}

void
vpu_vpp_destroy(struct vpu_vpp_ctx *ctx)
{
	free(ctx);
}

int
vpu_vpp_begin(struct vpu_vpp_ctx *ctx, VASurfaceID dst_surface)
{
	if (!ctx)
		return -EINVAL;
	ctx->dst_surface = dst_surface;
	ctx->has_param = 0;
	ctx->has_src_rect = 0;
	ctx->has_dst_rect = 0;
	memset(&ctx->param, 0, sizeof(ctx->param));
	return 0;
}

int
vpu_vpp_render(struct vpu_vpp_ctx *ctx, VABufferType type,
	       const void *data, size_t size)
{
	if (!ctx || !data)
		return -EINVAL;
	if (type == VAProcPipelineParameterBufferType &&
	    size >= sizeof(VAProcPipelineParameterBuffer)) {
		const VAProcPipelineParameterBuffer *p = data;

		memcpy(&ctx->param, p, sizeof(ctx->param));
		ctx->has_param = 1;
		if (p->surface_region && p->surface_region->width && p->surface_region->height) {
			ctx->src_rect = *p->surface_region;
			ctx->has_src_rect = 1;
		} else {
			ctx->has_src_rect = 0;
		}
		if (p->output_region && p->output_region->width && p->output_region->height) {
			ctx->dst_rect = *p->output_region;
			ctx->has_dst_rect = 1;
		} else {
			ctx->has_dst_rect = 0;
		}
	}
	return 0;
}

int
vpu_vpp_end(struct vpu_vpp_ctx *ctx)
{
	struct vpu_surface_encode_info src, dst;
	VARectangle srect, drect;
	int bt709;

	if (!ctx || !ctx->has_param)
		return -EINVAL;
	if (vpu_surfaces_get_encode_info(ctx->surfs, ctx->param.surface, &src) < 0)
		return -EINVAL;
	if (vpu_surfaces_get_encode_info(ctx->surfs, ctx->dst_surface, &dst) < 0)
		return -EINVAL;

	if (ctx->has_src_rect)
		srect = ctx->src_rect;
	else
		srect = (VARectangle){ 0, 0, (unsigned short)src.width, (unsigned short)src.height };

	if (ctx->has_dst_rect)
		drect = ctx->dst_rect;
	else
		drect = (VARectangle){ 0, 0, (unsigned short)dst.width, (unsigned short)dst.height };

	bt709 = (ctx->param.output_color_standard == VAProcColorStandardBT709) ||
		(ctx->param.surface_color_standard == VAProcColorStandardBT709) ||
		(dst.width >= 1280 || dst.height >= 720);

	return vpp_exec_gl(&src, &dst, &srect, &drect, bt709);
}
