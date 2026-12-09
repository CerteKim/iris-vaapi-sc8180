/* SPDX-License-Identifier: GPL-2.0-only */
/* Experimental8-bit, progressive, non-reordered H264/HEVC copied output. */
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
#define SC_NEXT_MAX_WIDTH 1920u
#define SC_NEXT_MAX_HEIGHT 1088u
#define SC_NEXT_INPUT_BYTES (4u * 1024u * 1024u)
#define SC_NEXT_MAX_ALLOCATION (32u * 1024u * 1024u)
#define SC_NEXT_MAX_SESSION_BYTES (256u * 1024u * 1024u)
#define SC_NEXT_H264 2u
#define SC_NEXT_HEVC 0x2000u
struct sc_decode_format {
 unsigned int width,height,stride,scanlines,uv_lines,capture_size,visible_size,codec;
};
static inline unsigned int sc_next_align(unsigned int n,unsigned int a)
{return (n+a-1)/a*a;}
static inline int sc_format_init(struct sc_decode_format *f,unsigned int w,unsigned int h,unsigned int codec)
{
 if (!f || w<128 || h<128 || w>SC_NEXT_MAX_WIDTH || h>SC_NEXT_MAX_HEIGHT || (w|h)&1 ||
     (codec!=SC_NEXT_H264 && codec!=SC_NEXT_HEVC)) return -EINVAL;
 memset(f,0,sizeof(*f));f->width=w;f->height=h;f->codec=codec;
 f->stride=sc_next_align(w,128);f->scanlines=sc_next_align(h,32);f->uv_lines=sc_next_align(h/2,16);
 f->capture_size=sc_next_align(f->stride*(f->scanlines+f->uv_lines),4096);
 f->visible_size=w*h*3/2;return 0;
}
static inline int sc_next_dma_range(unsigned int addr,unsigned int bytes)
{return bytes && bytes<=SC_NEXT_MAX_ALLOCATION && addr>=0x25800000u && addr<=0xdf000000u-bytes;}
static inline int sc_next_requirements(const struct sc_decode_format *f,const unsigned int output[2],const unsigned int internal[5],const unsigned int count[2])
{
 unsigned int i,total=SC_NEXT_INPUT_BYTES;
 if (!f->capture_size || output[1]<f->capture_size) return -EPROTO;
 for(i=0;i<2;i++) {
  if(!output[i] || output[i]>SC_NEXT_MAX_ALLOCATION || !count[i] || count[i]>24) return -EPROTO;
  if(output[i]>(SC_NEXT_MAX_SESSION_BYTES-total)/count[i]) return -E2BIG;
  total+=output[i]*count[i];
 }
 for(i=0;i<5;i++) {
  if(!internal[i])continue;
  if( internal[i]>SC_NEXT_MAX_ALLOCATION || internal[i]>SC_NEXT_MAX_SESSION_BYTES-total) return -EPROTO;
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
  } else if(type==2 || type==3) {output[type-2]=size;count[type-2]=p[at+3];}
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
 unsigned int y;
 for(y=0;y<f->height;y++)memcpy(dst+y*f->width,src+y*f->stride,f->width);
 src+=f->stride*f->scanlines;dst+=f->width*f->height;
 for(y=0;y<f->height/2;y++)memcpy(dst+y*f->width,src+y*f->stride,f->width);
}
static inline void sc_next_write_nv12(unsigned char *dst,const unsigned char *src,const struct sc_decode_format *f)
{
 unsigned int y;memset(dst,0,f->capture_size);
 for(y=0;y<f->height;y++)memcpy(dst+y*f->stride,src+y*f->width,f->width);
 dst+=f->stride*f->scanlines;src+=f->width*f->height;
 for(y=0;y<f->height/2;y++)memcpy(dst+y*f->stride,src+y*f->width,f->width);
}
/* Parse complete property records; never trust an unknown record's length.
 * Require progressive8-bit, unchanged geometry/crop, up to four references and zero
 * reordering. Legacy Windows DPB info uses0x100300b with four payload words.
 */
static inline int sc_next_sequence_bounded(const unsigned int *p,unsigned int bytes,unsigned int sid,struct sc_decode_format *f,unsigned int reorder)
{
 unsigned int at=6,n,i,seen=0,words=bytes/4,coded_w=0,coded_h=0,crop_w=0,crop_h=0;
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
   if(seen&1 || p[at]!=2 || !p[at+1] || p[at+1]>sc_next_align(f->width,64) || !p[at+2] || p[at+2]>sc_next_align(f->height,64))return 0;
   coded_w=p[at+1];coded_h=p[at+2];
   seen|=1;break;
  case 0x1003007:if(seen&2 || p[at]!=2 || p[at+1])return 0;seen|=2;break;
  case 0x1003009:if(seen&4 || p[at]!=1)return 0;seen|=4;break;
  case 0x700000e:
   if(seen&8 || p[at]!=28 || p[at+3] || p[at+4])return 0;
   crop_w=p[at+5];crop_h=p[at+6];
   seen|=8;break;
  case 0x100300b:case 0x120300e:
   if(seen&16 || !p[at] || p[at]>24 || p[at+1]>4 || !p[at+2] || p[at+2]>24 || p[at+3]>reorder)return 0;
   seen|=16;break;
  default:break;
  }
  at+=n;
 }
 if(at!=words || (seen&31)!=31 || crop_w>f->width || crop_h>f->height || coded_w<crop_w || coded_h<crop_h || sc_format_init(&actual,crop_w,crop_h,f->codec))return 0;
 /* Initial conformance crop is legal only within the already negotiated
  * plane layout. A new stride/UV offset is a DRC and remains unsupported. */
 if(actual.stride!=f->stride || actual.scanlines!=f->scanlines || actual.uv_lines!=f->uv_lines || actual.capture_size!=f->capture_size)return 0;
 *f=actual;return 1;
}
static inline int sc_next_output_bounded(const unsigned int *p,unsigned int bytes,unsigned int sid,unsigned int address,unsigned int allocation,const struct sc_decode_format *f,unsigned int allow_b)
{
 unsigned int flags;
 if(bytes<100 || bytes>128 || bytes%4 || p[0]!=bytes || p[1]!=0x221008 || !sid || p[2]!=sid || p[3]!=1 || p[4] || p[5] ||
    p[12]!=allocation || p[13]<f->stride*f->scanlines+f->stride*(f->height/2-1)+f->width || p[13]>allocation || p[14] ||
    p[15]<f->width || p[15]>sc_next_align(f->width,64) || p[16]<f->height || p[16]>sc_next_align(f->height,64) || p[17] || p[18] ||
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
  type=p[3];return type>=4 && type<=8 && !p[5] && p[4]==internal[type-4] && p[6]==p[4] && p[7]==1 && sc_next_dma_range(p[8],p[4]);
 }
 if(bytes==44 && p[1]==0x211005) {
  type=p[3];return type<2 && p[5]==output[type] && !p[4] && !p[6] && !p[9] && !p[10] &&
   (type ? ((p[7]&31u)<count[1] && p[7]/32u<=4096) : (p[7]>=32 && p[7]-32<count[0])) && sc_next_dma_range(p[8],p[5]);
 }
 if(bytes==60 && p[1]==0x211004)return !p[3] && !p[4] && !p[5] && !p[6] && !p[7] && !p[8] && p[9]==SC_NEXT_INPUT_BYTES && p[10] && p[10]<=p[9] && !p[11] && !p[13] && !p[14] && sc_next_dma_range(p[12],p[9]);
 if(bytes<24 || p[1]!=0x11001 || p[3]!=1)return 0;
 type=p[4];
 if(type==0x2002)return bytes==24 && p[5]==1;
 if(type==0x1001)return bytes==32 && (p[5]==1 || p[5]==3) && p[6]==f->width && p[7]==f->height;
 if(type==0x1003)return bytes==28 && ((p[5]==2 && p[6]==0x8002) || (p[5]==3 && p[6]==2));
 if(type==0x1003001)return bytes==28 && ((p[5]==3 && p[6]==1) || (p[5]==2 && !p[6]));
 if(type==0x201001)return bytes==32 && ((p[5]==1 && p[6]==4 && p[7]==4) || (p[5]>=2 && p[5]<=3 && p[6]==count[p[5]-2] && p[7]==p[6]));
 if(type==0x20100c)return bytes==28 && p[5]>=2 && p[5]<=3 && p[6]==output[p[5]-2];
 if(type==0x201002) {
  static const unsigned int planes[10]={3,2,128,8192,32,256,128,8192,16,256};
  return bytes==60 && !memcmp(p+5,planes,sizeof(planes));
 }
 return 0;
}
/* Only the async path may publish private timestamp tokens and terminal EOS.
 * No reset, flush, power or arbitrary-command expansion is permitted. */
static inline int sc_async_command(const unsigned int *p,unsigned int bytes,const struct sc_decode_format *f,const unsigned int output[2],const unsigned int internal[5],const unsigned int count[2])
{
 unsigned int copy[15];
 if(bytes==24 && p[0]==24 && p[1]==0x11001 && p[2] && p[3]==1 && p[4]==0x1203005)return p[5]==0x1000002;
 if(bytes==44 && p[0]==44 && p[1]==0x211005 && p[3]==1) {
  if(!sc_pool_output_tag_valid(p[7],4))return 0;
  memcpy(copy,p,bytes);copy[7]=sc_pool_output_slot(p[7],4);
  return sc_next_command(copy,bytes,f,output,internal,count);
 }
 if(bytes!=60 || p[1]!=0x211004)return sc_next_command(p,bytes,f,output,internal,count);
 if(p[3] || p[5]>1 || (p[5] ? (p[4] || p[10] || p[11]) : (!p[4] || p[11]!=p[4])))return 0;
 memcpy(copy,p,sizeof(copy));copy[3]=copy[4]=copy[5]=copy[11]=0;
 if(p[5])copy[10]=1;
 return sc_next_command(copy,bytes,f,output,internal,count);
}
#endif
