/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef VPU_SC8180X_BRINGUP_H
#define VPU_SC8180X_BRINGUP_H
#include <stdlib.h>
#include <string.h>
#include <va/va.h>
static inline const char *vpu_sc8180x_mode(void)
{
    const char *mode = getenv("VPU_SC8180X_BRINGUP");

#ifdef VPU_BOOK_S
    if (!mode)
        return "4";
#endif
    return mode;
}

static inline int vpu_sc8180x_bringup(void)
{
 const char *mode = vpu_sc8180x_mode();
 return mode && (!strcmp(mode, "1") || !strcmp(mode, "2") || !strcmp(mode, "3") || !strcmp(mode, "4"));
}
static inline int vpu_sc8180x_flexible(void)
{
 const char *mode=vpu_sc8180x_mode();return mode && (!strcmp(mode,"2") || !strcmp(mode,"3") || !strcmp(mode,"4"));
}
static inline int vpu_sc8180x_reorder(void)
{
 const char *mode=vpu_sc8180x_mode();return mode && (!strcmp(mode,"3") || !strcmp(mode,"4"));
}
static inline int vpu_sc8180x_present(void)
{
 const char *mode=vpu_sc8180x_mode();return mode && !strcmp(mode,"4");
}
/* Isolated QA build for privileged imports and kernel-owned exports. */
static inline int vpu_sc_output2_export(void)
{
    const char *value = getenv("VPU_TEST_BOOK_S_OUTPUT2_EXPORT");

    return value && !strcmp(value, "1");
}
static inline int vpu_sc_output2_test(unsigned int w, unsigned int h)
{
    const char *value = getenv("VPU_TEST_BOOK_S_OUTPUT2");
    return vpu_sc8180x_present() && w == 3840 && h == 2160 &&
           (vpu_sc_output2_export() || (value && !strcmp(value, "1")));
}

static inline int vpu_sc_output2_gles(void)
{
    const char *value = getenv("VPU_TEST_BOOK_S_OUTPUT2_GLES");
    return vpu_sc_output2_export() && value && !strcmp(value, "1");
}

static inline int vpu_sc_output2_gpu(unsigned int w, unsigned int h)
{
    const char *value = getenv("VPU_TEST_BOOK_S_OUTPUT2_GPU");
    return vpu_sc_output2_test(w, h) &&
           (vpu_sc_output2_export() || (value && !strcmp(value, "1")));
}

static inline unsigned int vpu_sc8180x_max_width(void)
{
#ifdef VPU_BOOK_S
    if (vpu_sc8180x_present())
        return 4096;
#endif
    return vpu_sc8180x_flexible() ? 1920 : 1280;
}

static inline unsigned int vpu_sc8180x_max_height(void)
{
#ifdef VPU_BOOK_S
    if (vpu_sc8180x_present())
        return 4096;
#endif
    return vpu_sc8180x_flexible() ? 1088 : 720;
}

static inline int vpu_sc8180x_geometry(unsigned int w,unsigned int h)
{
 return vpu_sc8180x_flexible() ?
        w>=96 && h>=96 && w<=vpu_sc8180x_max_width() && h<=vpu_sc8180x_max_height() && !((w|h)&1) &&
        (unsigned long long)((w+15)/16)*((h+15)/16)<=36864ull :
        w==1280 && h==720;
}
static inline int vpu_sc8180x_h264_profile(VAProfile profile)
{
 return profile == VAProfileH264ConstrainedBaseline ||
        (vpu_sc8180x_flexible() &&
         (profile == VAProfileH264Main || profile == VAProfileH264High));
}
#endif
