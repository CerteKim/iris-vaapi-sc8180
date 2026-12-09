/* SPDX-License-Identifier: GPL-2.0-only */
/* SC8180X firmware buffers for progressive NV12 and P010 decode. */
#ifndef IRIS_SC8180X_FORMAT_H
#define IRIS_SC8180X_FORMAT_H
#ifdef __KERNEL__
#include <linux/string.h>
#include <linux/errno.h>
#else
#include <string.h>
#include <errno.h>
#endif
#include "iris_sc8180x_pool.h"
#define SC_NEXT_MAX_WIDTH 4096u
#define SC_NEXT_MAX_HEIGHT 4096u
#define SC_VPX_MAX_WIDTH 1920u
#define SC_VPX_MAX_HEIGHT 1088u
#define SC_NEXT_INPUT_BYTES (4u * 1024u * 1024u)
#define SC_NEXT_MAX_ALLOCATION (32u * 1024u * 1024u)
#define SC_NEXT_MAX_SESSION_BYTES (256u * 1024u * 1024u)
#define SC_UHD_MAX_SESSION_BYTES (768u * 1024u * 1024u)
#define SC_HEVC_MAIN10_2160P_SESSION_BYTES (800u * 1024u * 1024u)
/* VP9 3840x2160 firmware scratch (HFI type 6) is 103680000 bytes.
 * The previous 64 MiB cap rejected that requirements reply with -E2BIG.
 * 192 MiB covers that buffer and the larger allowed picture area.
 */
#define SC_UHD_MAX_SCRATCH (192u * 1024u * 1024u)
#define SC_NEXT_H264 2u
#define SC_NEXT_VP8 0x1000u
#define SC_NEXT_HEVC 0x2000u
#define SC_NEXT_VP9 0x4000u
#define SC_HFI_FORMAT_NV12 0x0002u
#define SC_HFI_FORMAT_NV12_UBWC 0x8002u
#define SC_HFI_FORMAT_P010 0x4003u
#define SC_HFI_FORMAT_TP10_UBWC 0xc002u
#define SC_HFI_DEPTH_10 0x20002u
/* Legacy Iris1 EOS marker. No DMA buffer is accessed at this address. */
#define SC_FRAME_EOS_DUMMY_ADDR 0xdeadb000u

static inline int sc_codec_uses_decode_order(unsigned int codec)
{
 return codec==SC_NEXT_H264 || codec==SC_NEXT_HEVC;
}
static inline int sc_codec_is_vpx(unsigned int codec)
{
 return codec==SC_NEXT_VP8 || codec==SC_NEXT_VP9;
}

struct sc_decode_format {
 unsigned int width,height,stride,scanlines,uv_lines,capture_size,visible_size,codec;
 unsigned int bit_depth;
};
static inline unsigned int sc_next_align(unsigned int n,unsigned int a)
{return (n+a-1)/a*a;}
static inline unsigned int sc_format_sample_bytes(const struct sc_decode_format *f)
{
 return f->bit_depth == 10 ? 2 : 1;
}
/* Bytes read from firmware OUTPUT2. Chroma starts after the aligned luma
 * plane and the copy stops at height/2 chroma rows. The 4096-byte tail of
 * capture_size is cleared in the V4L2 buffer, not read from firmware.
 * 854x480 therefore reports 645120 while capture_size rounds up to 647168.
 */
static inline unsigned int sc_format_linear_bytes(const struct sc_decode_format *f)
{
 return f->stride * (f->scanlines + f->height / 2);
}
static inline unsigned int sc_format_ubwc_bytes(const struct sc_decode_format *f)
{
 unsigned int y_stride = sc_next_align(f->width, 128);
 unsigned int y_sclines = sc_next_align(f->height, 32);
 unsigned int y_ms = sc_next_align((f->width + 31) / 32, 64);
 unsigned int y_mh = sc_next_align((f->height + 7) / 8, 16);
 unsigned int uv_stride = sc_next_align(f->width, 128);
 unsigned int uv_sclines = sc_next_align((f->height + 1) / 2, 32);
 unsigned int uv_ms = sc_next_align(((f->width + 1) / 2 + 15) / 16, 64);
 unsigned int uv_mh = sc_next_align(((f->height + 1) / 2 + 7) / 8, 16);

 return sc_next_align(y_ms * y_mh, 4096) + sc_next_align(y_stride * y_sclines, 4096) +
        sc_next_align(uv_ms * uv_mh, 4096) + sc_next_align(uv_stride * uv_sclines, 4096);
}

static inline int sc_format_init_depth(struct sc_decode_format *f, unsigned int w,
				       unsigned int h, unsigned int codec,
				       unsigned int depth)
{
 unsigned int sample_bytes;

 if (depth != 8 && (depth != 10 ||
     (codec != SC_NEXT_HEVC && codec != SC_NEXT_VP9)))
  return -EINVAL;
 /* SM8150 c2.qti.*.decoder: 96 minimum, 4096 on a side, 36864 blocks
  * (4096x2304). VP9 and 10-bit use the same spatial limit. */
 if (!f || w<96 || h<96 || w>SC_NEXT_MAX_WIDTH || h>SC_NEXT_MAX_HEIGHT || (w|h)&1 ||
     (unsigned long long)((w+15)/16)*((h+15)/16)>36864u ||
     (codec!=SC_NEXT_H264 && codec!=SC_NEXT_HEVC && codec!=SC_NEXT_VP8 && codec!=SC_NEXT_VP9)) return -EINVAL;
 memset(f,0,sizeof(*f));f->width=w;f->height=h;f->codec=codec;
 f->bit_depth = depth;
 sample_bytes = sc_format_sample_bytes(f);
 f->stride=sc_next_align(w,128)*sample_bytes;f->scanlines=sc_next_align(h,32);f->uv_lines=sc_next_align(h/2,16);
 f->capture_size=sc_next_align(f->stride*(f->scanlines+f->uv_lines),4096);
 f->visible_size=w*sample_bytes*h*3/2;return 0;
}

static inline int sc_format_init(struct sc_decode_format *f, unsigned int w,
				 unsigned int h, unsigned int codec)
{
 return sc_format_init_depth(f, w, h, codec, 8);
}
static inline int sc_format_above_1080p(const struct sc_decode_format *f)
{
 return f->width>SC_VPX_MAX_WIDTH || f->height>SC_VPX_MAX_HEIGHT;
}
static inline unsigned int sc_internal_limit(const struct sc_decode_format *f,unsigned int type)
{
 /* HFI types 6 through 8 are scratch buffers. Persistent buffers and
  * decode through 1080p stay at the 32 MiB allocation cap.
  */
 return type>=6 && type<=8 && sc_format_above_1080p(f) ?
        SC_UHD_MAX_SCRATCH : SC_NEXT_MAX_ALLOCATION;
}
static inline int sc_next_dma_range(unsigned int addr,unsigned int bytes,unsigned int limit)
{return bytes && bytes<=limit && addr>=0x25800000u && addr<=0xdf000000u-bytes;}
static inline int sc_next_requirements(const struct sc_decode_format *f,const unsigned int output[2],const unsigned int internal[5],const unsigned int count[2])
{
 unsigned int i,total=SC_NEXT_INPUT_BYTES;
 unsigned int limit = sc_format_above_1080p(f) ?
                      SC_UHD_MAX_SESSION_BYTES : SC_NEXT_MAX_SESSION_BYTES;
 /* 18 TP10 reference pictures and 18 P010 outputs bring the observed
  * 2160p Main 10 firmware requirements to 827264768 bytes including input.
  */
 if ((f->codec == SC_NEXT_HEVC || f->codec == SC_NEXT_VP9) &&
     f->bit_depth == 10 && sc_format_above_1080p(f))
  limit = SC_HEVC_MAIN10_2160P_SESSION_BYTES;
 if (!f->capture_size) return -EPROTO;
 if (f->bit_depth == 8 && !output[1] && !count[1]) {
  unsigned int alloc_cnt = count[0] + 4u;
  if (alloc_cnt < 6u) alloc_cnt = 6u;
  if (alloc_cnt > 24u) alloc_cnt = 24u;
  if (output[0] < sc_format_ubwc_bytes(f) || output[0] > SC_NEXT_MAX_ALLOCATION ||
      !count[0] || count[0] > 24)
   return -EPROTO;
  if (output[0] > (limit - total) / alloc_cnt)
   return -E2BIG;
  total += output[0] * alloc_cnt;
 } else {
  if (output[1] < sc_format_linear_bytes(f)) return -EPROTO;
  for(i=0;i<2;i++) {
   if(!output[i] || output[i]>SC_NEXT_MAX_ALLOCATION || !count[i] || count[i]>24) return -EPROTO;
   if(output[i]>(limit-total)/count[i]) return -E2BIG;
   total+=output[i]*count[i];
  }
 }
 for(i=0;i<5;i++) {
  if(!internal[i])continue;
  if(internal[i]>sc_internal_limit(f,i+4) || internal[i]>limit-total) return -E2BIG;
  total+=internal[i];
 }
 return 0;
}
static inline int sc_next_parse_requirements(const unsigned int *p,unsigned int bytes,const struct sc_decode_format *f,unsigned int output[2],unsigned int internal[5],unsigned int count[2])
{
 unsigned int at,seen=0,words=bytes/4;
 if(bytes<52 || bytes>1044 || bytes%4 || p[0]!=bytes || p[1]!=0x221009 || p[3]!=1 || p[4]!=0x202001 || (words-5)%8)return -EPROTO;
 memset(output,0,2*sizeof(*output));memset(internal,0,5*sizeof(*internal));memset(count,0,2*sizeof(*count));
 for(at=5;at+7<words;at+=8) {
  unsigned int type=p[at],size=p[at+1],alignment=p[at+7];
  if(type>31 || (seen&(1u<<type)))return -EPROTO;
  seen|=1u<<type;
  if(alignment && (alignment>4096 || (alignment&(alignment-1))))return -EOPNOTSUPP;
  if(type==1) {
   /* This is an advisory worst-case input size. Each compressed packet
    * still carries its own bounded4MiB allocation and actual filled_len. */
   if(size>SC_NEXT_MAX_ALLOCATION || p[at+3]>4)return -EOPNOTSUPP;
  } else if(type==2 || type==3) {output[type-2]=size;count[type-2]=size?p[at+3]:0;}
  else if(type>=4 && type<=8) {
   if(size && p[at+3]>1)return -EOPNOTSUPP;
   internal[type-4]=size;
  }
  else if(size)return -EOPNOTSUPP;
 }
 if(!(seen&2u))return -EPROTO;
 return sc_next_requirements(f,output,internal,count);
}
static inline void sc_next_read_visible(unsigned char *dst,const unsigned char *src,const struct sc_decode_format *f)
{
 unsigned int y, row_bytes = f->width * sc_format_sample_bytes(f);
 for(y=0;y<f->height;y++)memcpy(dst+y*row_bytes,src+y*f->stride,row_bytes);
 src+=f->stride*f->scanlines;dst+=row_bytes*f->height;
 for(y=0;y<f->height/2;y++)memcpy(dst+y*row_bytes,src+y*f->stride,row_bytes);
}
static inline void sc_next_write_nv12(unsigned char *dst,const unsigned char *src,const struct sc_decode_format *f)
{
 unsigned int y, row_bytes = f->width * sc_format_sample_bytes(f);
 memset(dst,0,f->capture_size);
 for(y=0;y<f->height;y++)memcpy(dst+y*f->stride,src+y*row_bytes,row_bytes);
 dst+=f->stride*f->scanlines;src+=row_bytes*f->height;
 for(y=0;y<f->height/2;y++)memcpy(dst+y*f->stride,src+y*row_bytes,row_bytes);
}

static inline void sc_next_copy_plane(unsigned char *dst,
					 const unsigned char *src,
					 unsigned int width, unsigned int stride,
					 unsigned int rows, unsigned int scanlines)
{
	unsigned int row;

	if (width == stride) {
		memcpy(dst, src, stride * rows);
	} else {
		for (row = 0; row < rows; row++) {
			memcpy(dst + row * stride, src + row * stride, width);
			memset(dst + row * stride + width, 0, stride - width);
		}
	}
	memset(dst + stride * rows, 0, stride * (scanlines - rows));
}

/* Firmware OUTPUT2 and V4L2 CAPTURE use the same linear pixel layout.
 * Copy visible samples directly and zero the padding exposed to userspace.
 */
static inline void sc_next_copy_capture(unsigned char *dst,
				    const unsigned char *src,
				    const struct sc_decode_format *f)
{
	unsigned int luma_size = f->stride * f->scanlines;
	unsigned int plane_size = luma_size + f->stride * f->uv_lines;
	unsigned int row_bytes = f->width * sc_format_sample_bytes(f);

	sc_next_copy_plane(dst, src, row_bytes, f->stride,
				f->height, f->scanlines);
	sc_next_copy_plane(dst + luma_size, src + luma_size,
				row_bytes, f->stride, f->height / 2, f->uv_lines);
	memset(dst + plane_size, 0, f->capture_size - plane_size);
}
/* Parse complete property records; never trust an unknown record's length.
 * Require the negotiated depth, a progressive picture and bounded geometry.
 * Legacy Windows DPB info uses 0x100300b with four payload words. On this
 * firmware the reference word repeats sps_max_dec_pic_buffering, so it uses
 * the same 1..24 bound as the DPB count. Reorder stays within the caller's limit.
 */
static inline int sc_next_sequence_bounded(const unsigned int *p,unsigned int bytes,unsigned int sid,struct sc_decode_format *f,unsigned int reorder)
{
 unsigned int at=6,n,i,seen=0,words=bytes/4,coded_w=0,coded_h=0,crop_w=0,crop_h=0;
 int vpx = sc_codec_is_vpx(f->codec);
 struct sc_decode_format actual;
 if(bytes<24 || bytes>1024 || bytes%4 || p[0]!=bytes || p[1]!=0x21001 || !sid || p[2]!=sid || p[3]!=0x1000003 || p[4]!=0x1000001 || !p[5] || p[5]>16)return 0;
 for(i=0;i<p[5];i++) {
  unsigned int id;
  if(at>=words)return 0;
  id=p[at++];
  switch(id) {
  case 0x1001:n=3;break;
  case 0x1005:case 0x1003007:n=2;break;
  case 0x1003009:case 0x100300a:case 0x1204004:n=1;break;
  case 0x202001:n=8;break;
  case 0x700000e:n=7;break;
  case 0x100300b:n=4;break;
  case 0x120300e:n=5;break;
  default:return 0;
  }
  if(n>words-at)return 0;
  switch(id) {
  case 0x1001:
   /* SC8180X VPx reports the coded dimensions with port zero. */
   if ((seen & 1) || (p[at] != 2 && !(vpx && !p[at])) ||
       !p[at+1] || p[at+1] > sc_next_align(f->width,64) ||
       !p[at+2] || p[at+2] > sc_next_align(f->height,64))
    return 0;
   coded_w=p[at+1];coded_h=p[at+2];
   seen|=1;break;
  case 0x1003007:
   if ((seen & 2) || p[at] != 2 ||
       p[at+1] != (f->bit_depth == 10 ? SC_HFI_DEPTH_10 : 0))
    return 0;
   seen|=2;break;
  case 0x1003009:if(seen&4 || p[at]!=1)return 0;seen|=4;break;
  case 0x700000e:
   if(seen&8 || p[at]!=28 || p[at+3] || p[at+4])return 0;
   crop_w=p[at+5];crop_h=p[at+6];
   seen|=8;break;
  case 0x100300b:case 0x120300e:
   /* The VP9 legacy DPB record can leave max_dec_buffering at zero.
    * The allocated queue sizes come from GET BUFFER_REQUIREMENTS.
    */
   if ((seen & 16) || !p[at] || p[at] > 24 || p[at+1] > 24 ||
       (!p[at+2] && !(vpx && id == 0x100300b)) || p[at+2] > 24 ||
       p[at+3] > reorder)
    return 0;
   seen|=16;break;
  default:break;
  }
  at+=n;
 }
 if(at!=words || (seen&31)!=31 || crop_w>f->width || crop_h>f->height || coded_w<crop_w || coded_h<crop_h ||
    sc_format_init_depth(&actual,crop_w,crop_h,f->codec,f->bit_depth))return 0;
  /* Initial conformance crop is legal only within the already negotiated
   * plane layout. A new stride/UV offset is a DRC and remains unsupported. */
  if(actual.stride!=f->stride || actual.scanlines!=f->scanlines || actual.uv_lines!=f->uv_lines || actual.capture_size!=f->capture_size)return 0;
  *f=actual;return 1;
}
/* Parse initial or mid-stream SEQUENCE_CHANGED (both SUFFICIENT and INSUFFICIENT).
 * Validates codec/bit-depth stability and spatial limits (96..4096, <=36864 MBs).
 */
static inline int sc_parse_sequence_drc(const unsigned int *p, unsigned int bytes,
					unsigned int sid, const struct sc_decode_format *cur,
					struct sc_decode_format *out, unsigned int *drc_type,
					unsigned int reorder)
{
	unsigned int at = 6, n, i, seen = 0, words = bytes / 4;
	unsigned int coded_w = 0, coded_h = 0, crop_w = 0, crop_h = 0;
	int vpx = sc_codec_is_vpx(cur->codec);
	struct sc_decode_format actual;

	if (bytes < 24 || bytes > 1024 || bytes % 4 || p[0] != bytes ||
	    p[1] != 0x21001 || !sid || p[2] != sid || p[3] != 0x1000003 ||
	    (p[4] != 0x1000001 && p[4] != 0x1000002) || !p[5] || p[5] > 16)
		return 0;
	for (i = 0; i < p[5]; i++) {
		unsigned int id;

		if (at >= words)
			return 0;
		id = p[at++];
		switch (id) {
		case 0x1001: n = 3; break;
		case 0x1005: case 0x1003007: n = 2; break;
		case 0x1003009: case 0x100300a: case 0x1204004: n = 1; break;
		case 0x202001: n = 8; break;
		case 0x700000e: n = 7; break;
		case 0x100300b: n = 4; break;
		case 0x120300e: n = 5; break;
		default: return 0;
		}
		if (n > words - at)
			return 0;
		switch (id) {
		case 0x1001:
			/* Firmware leaves frame_sz->type (p[at]) uninitialized on
			 * stack for VP9 SEQ_CHANGED; ignore it like mainline iris. */
			if ((seen & 1) ||
			    !p[at + 1] || p[at + 1] > SC_NEXT_MAX_WIDTH ||
			    !p[at + 2] || p[at + 2] > SC_NEXT_MAX_HEIGHT)
				return 0;
			coded_w = p[at + 1];
			coded_h = p[at + 2];
			seen |= 1;
			break;
		case 0x1003007:
			if ((seen & 2) || p[at] != 2 ||
			    p[at + 1] != (cur->bit_depth == 10 ? SC_HFI_DEPTH_10 : 0))
				return 0;
			seen |= 2;
			break;
		case 0x1003009:
			if ((seen & 4) || p[at] != 1)
				return 0;
			seen |= 4;
			break;
		case 0x700000e:
			if ((seen & 8) || p[at] != 28 || p[at + 3] || p[at + 4])
				return 0;
			crop_w = p[at + 5];
			crop_h = p[at + 6];
			seen |= 8;
			break;
		case 0x100300b:
		case 0x120300e:
			if ((seen & 16) || !p[at] || p[at] > 24 || p[at + 1] > 24 ||
			    (!p[at + 2] && !(vpx && id == 0x100300b)) || p[at + 2] > 24 ||
			    p[at + 3] > reorder)
				return 0;
			seen |= 16;
			break;
		default:
			break;
		}
		at += n;
	}
	if (!(seen & 8)) {
		crop_w = coded_w;
		crop_h = coded_h;
	}
	if (at != words || !(seen & 1) || !crop_w || !crop_h ||
	    coded_w < crop_w || coded_h < crop_h ||
	    sc_format_init_depth(&actual, crop_w, crop_h, cur->codec, cur->bit_depth))
		return 0;
	*out = actual;
	if (drc_type)
		*drc_type = p[4];
	return 1;
}
static inline int sc_next_output_bounded(const unsigned int *p,unsigned int bytes,unsigned int sid,unsigned int address,unsigned int allocation,const struct sc_decode_format *f,unsigned int allow_b)
{
 unsigned int flags, min_h, min_w;
 if(bytes<100 || bytes>128 || bytes%4 || p[0]!=bytes || p[1]!=0x221008 || !sid || p[2]!=sid || p[3]!=1 || p[4] || p[5] ||
    p[12]!=allocation || p[14] ||
    p[15]<96 || p[15]>sc_next_align(f->width,64) || p[16]<96 || p[16]>sc_next_align(f->height,64) || p[17] || p[18] ||
    (p[22]!=1 && p[22]!=2 && p[22]!=8 && !(allow_b && p[22]==4)) || p[23]!=address || p[24])return -EPROTO;
 min_w = p[15] < f->width ? p[15] : f->width;
 min_h = p[16] < f->height ? p[16] : f->height;
 if (p[13] < f->stride * f->scanlines + f->stride * (min_h / 2 - 1) +
     min_w * sc_format_sample_bytes(f) || p[13] > allocation)
  return -EPROTO;
 flags=p[22]==1 || p[22]==8?0x20u:0;
 if(p[8]==flags)return 0;
 return p[8]==(flags|8u)?-EBADMSG:-EPROTO;
}
static inline int sc_next_output_ubwc(const unsigned int *p,unsigned int bytes,unsigned int sid,unsigned int address,unsigned int allocation,const struct sc_decode_format *f,unsigned int allow_b)
{
 unsigned int flags;
 if(bytes<100 || bytes>128 || bytes%4 || p[0]!=bytes || p[1]!=0x221008 || !sid || p[2]!=sid || p[3]!=0 || p[4] || p[5] ||
    p[12]!=allocation || !p[13] || p[13]>allocation || p[14] ||
    p[15]<96 || p[15]>sc_next_align(f->width,64) || p[16]<96 || p[16]>sc_next_align(f->height,64) || p[17] || p[18] ||
    (p[22]!=1 && p[22]!=2 && p[22]!=8 && !(allow_b && p[22]==4)) || p[23]!=address || p[24])return -EPROTO;
 flags=p[22]==1 || p[22]==8?0x20u:0;
 if(p[8]==flags)return 0;
 return p[8]==(flags|8u)?-EBADMSG:-EPROTO;
}
static inline int sc_next_sequence(const unsigned int *p,unsigned int bytes,unsigned int sid,struct sc_decode_format *f)
{return sc_next_sequence_bounded(p,bytes,sid,f,0);}
static inline int sc_next_output(const unsigned int *p,unsigned int bytes,unsigned int sid,unsigned int address,unsigned int allocation,const struct sc_decode_format *f)
{return sc_next_output_bounded(p,bytes,sid,address,allocation,f,0);}
static inline int sc_next_command(const unsigned int *p,unsigned int bytes,const struct sc_decode_format *f,const unsigned int output[2],const unsigned int internal[5],const unsigned int count[2])
{
 unsigned int type;
 if(bytes<12 || bytes%4 || p[0]!=bytes || !p[2])return 0;
 if(bytes==20 && p[1]==0x10007)return p[3]==2 && p[4]==f->codec;
 if(bytes==12 && (p[1]==0x10008 || p[1]==0x211001 || p[1]==0x211002 || p[1]==0x211003 || p[1]==0x21100c || p[1]==0x21100d))return 1;
 if(bytes==20 && p[1]==0x211009)return p[3]==1 && p[4]==0x202001;
 if(bytes==36 && p[1]==0x11002) {
  type=p[3];return type>=4 && type<=8 && !p[5] && p[4]==internal[type-4] && p[6]==p[4] && p[7]==1 && sc_next_dma_range(p[8],p[4],sc_internal_limit(f,type));
 }
 if(bytes==44 && p[1]==0x211005) {
  type=p[3];return type<2 && p[5]==output[type] && !p[4] && !p[6] && !p[9] && !p[10] &&
   (type ? ((p[7]&31u)<count[1] && p[7]/32u<=4096) :
    (!output[1] ? ((p[7]&31u)<count[0] && p[7]/32u<=4096) : (p[7]>=32 && p[7]-32<count[0]))) &&
   sc_next_dma_range(p[8],p[5],SC_NEXT_MAX_ALLOCATION);
 }
 if(bytes==60 && p[1]==0x211004)return !p[3] && !p[4] && !p[5] && !p[6] && !p[7] && !p[8] && p[9]==SC_NEXT_INPUT_BYTES && p[10] && p[10]<=p[9] && !p[11] && !p[13] && !p[14] && sc_next_dma_range(p[12],p[9],SC_NEXT_INPUT_BYTES);
 if(bytes<24 || p[1]!=0x11001 || p[3]!=1)return 0;
 type=p[4];
 if(type==0x2002)return bytes==24 && p[5]==1;
 if(type==0x1001)return bytes==32 && (p[5]==1 || p[5]==2 || p[5]==3) && p[6]==f->width && p[7]==f->height;
 if(type==0x1003)
  return bytes == 28 &&
         ((p[5] == 2 && p[6] == (f->bit_depth == 10 ?
                                SC_HFI_FORMAT_TP10_UBWC : SC_HFI_FORMAT_NV12_UBWC)) ||
          (p[5] == 3 && p[6] == (f->bit_depth == 10 ?
                                SC_HFI_FORMAT_P010 : SC_HFI_FORMAT_NV12)));
 if(type==0x1003001)return bytes==28 && (((p[5]==3 && p[6]==1) || (p[5]==2 && !p[6])) || (f->bit_depth==8 && ((p[5]==2 && p[6]==1) || (p[5]==3 && !p[6]))));
 if(type==0x201001)return bytes==32 && ((p[5]==1 && p[6]==4 && p[7]==4) || (p[5]>=2 && p[5]<=3 && p[6]==count[p[5]-2] && p[7]==p[6]));
 if(type==0x20100c)return bytes==28 && p[5]>=2 && p[5]<=3 && p[6]==output[p[5]-2];
 if(type==0x201002) {
  unsigned int stride = 128 * sc_format_sample_bytes(f);
  const unsigned int planes[10]={3,2,stride,8192,32,256,stride,8192,16,256};
  return bytes==60 && !memcmp(p+5,planes,sizeof(planes));
 }
 return 0;
}
/* Async path allows private tokens, terminal EOS, and DRC output flush/scratch release. */
static inline int sc_async_command(const unsigned int *p,unsigned int bytes,const struct sc_decode_format *f,const unsigned int output[2],const unsigned int internal[5],const unsigned int count[2])
{
 unsigned int copy[15];
 if(bytes==16 && p[0]==16 && p[1]==0x211008 && p[2] &&
    (p[3]==0x1000002 || p[3]==0x1000003))
  return 1;
 if(bytes==36 && p[0]==36 && p[1]==0x21100b && p[2] &&
    p[3]>=6 && p[3]<=8 && !p[5] && p[6]==1 && p[7]==1 &&
    sc_next_dma_range(p[8], p[4], sc_internal_limit(f, p[3])))
  return 1;
 if(bytes==24 && p[0]==24 && p[1]==0x11001 && p[2] && p[3]==1 && p[4]==0x1203005)
  return sc_codec_uses_decode_order(f->codec) && p[5]==0x1000002;
 if(bytes==44 && p[0]==44 && p[1]==0x211005 && (p[3]==1 || (p[3]==0 && !output[1]))) {
  if(!sc_pool_output_tag_valid(p[7],4))return 0;
  memcpy(copy,p,bytes);copy[7]=sc_pool_output_slot(p[7],4);
  return sc_next_command(copy,bytes,f,output,internal,count);
 }
 if(bytes!=60 || p[1]!=0x211004)return sc_next_command(p,bytes,f,output,internal,count);
 if(p[3] || p[5]>1 || (p[5] ? (p[4] || p[10] || p[11]) : (!p[4] || p[11]!=p[4])))return 0;
 if (p[5] && sc_codec_is_vpx(f->codec))
  return p[0] == bytes && p[2] && !p[6] && !p[7] && !p[8] && !p[9] &&
         p[12] == SC_FRAME_EOS_DUMMY_ADDR && !p[13] && !p[14];
 memcpy(copy,p,sizeof(copy));copy[3]=copy[4]=copy[5]=copy[11]=0;
 if(p[5])copy[10]=1;
 return sc_next_command(copy,bytes,f,output,internal,count);
}
#endif
