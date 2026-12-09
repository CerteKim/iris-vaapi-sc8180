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
static inline int vpu_sc8180x_geometry(unsigned int w,unsigned int h)
{
 return vpu_sc8180x_flexible() ? w>=128 && h>=128 && w<=1920 && h<=1088 && !((w|h)&1) : w==1280 && h==720;
}
static inline int vpu_sc8180x_h264_profile(VAProfile profile)
{
 return profile == VAProfileH264ConstrainedBaseline ||
        (vpu_sc8180x_flexible() &&
         (profile == VAProfileH264Main || profile == VAProfileH264High));
}
#endif
