/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TEST_ASYNC_SHIM_H
#define TEST_ASYNC_SHIM_H
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <stddef.h>
#include <linux/videodev2.h>
typedef uint32_t u32;typedef uint64_t u64;
#include "iris_sc8180x_format.h"
#include "iris_sc8180x_pipe.h"
#include "iris_sc8180x_async.h"
#define container_of(p,t,m) ((t *)((char *)(p)-offsetof(t,m)))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x,v) ((x)=(v))
struct mutex {int held;};
static void mutex_lock(struct mutex *m){assert(!m->held);m->held=1;}
static void mutex_unlock(struct mutex *m){assert(m->held);m->held=0;}
#define spin_lock_irqsave(m,f) do{(f)=0;mutex_lock(m);}while(0)
#define spin_unlock_irqrestore(m,f) do{(void)(f);mutex_unlock(m);}while(0)
struct work_struct {int unused;};
struct delayed_work {struct work_struct work;void (*fn)(struct work_struct *);bool pending;unsigned long when;};
#define to_delayed_work(w) container_of(w,struct delayed_work,work)
#define INIT_DELAYED_WORK(w,f) do{(w)->fn=(f);(w)->pending=false;}while(0)
static unsigned long jiffies;
#define msecs_to_jiffies(x) (x)
#define time_after_eq(a,b) ((long)((a)-(b))>=0)
#define system_wq NULL
#define system_unbound_wq NULL
static void mod_delayed_work(void *q,struct delayed_work *w,unsigned long delay){(void)q;w->pending=true;w->when=jiffies+delay;}
static void cancel_delayed_work_sync(struct delayed_work *w){w->pending=false;}
struct vb2_buffer {unsigned num_planes;struct {unsigned data_offset;} planes[1];u64 timestamp;unsigned size,payload;void *data;};
struct vb2_v4l2_buffer {struct vb2_buffer vb2_buf;unsigned flags,field,sequence,state,done;};
struct vb2_queue {bool streaming,error;};
struct host_queue {struct vb2_v4l2_buffer *items[64];unsigned head,tail;};
struct v4l2_m2m_ctx {struct vb2_queue src,dst;struct host_queue in,out;struct vb2_v4l2_buffer *source[4],*capture[4];};
struct v4l2_fh {unsigned source_events,eos_events;};
struct iris_core {bool sc8180x_reorder;u32 sc_source_events,sc_async_stops;};
struct iris_inst {
 struct iris_core *core;struct mutex lock,sc_frame_lock;
 struct delayed_work sc_async_work;unsigned long sc_async_eos_deadline;
 struct v4l2_m2m_ctx *m2m_ctx;struct v4l2_fh fh;
 struct sc_decode_format sc_format;struct v4l2_format *fmt_src,*fmt_dst;struct v4l2_rect crop;
 bool sc_source_seen,sc_drain_canceled,sc_drain_finished,sc_drain_requested;
 u64 sc_source_queued,sc_frames_returned,sc_drain_target;
 u32 sequence_cap,sequence_out;
 struct sc_pipe pipe;
};
struct file {void *private_data;};
enum {VB2_BUF_STATE_ERROR=1,VB2_BUF_STATE_DONE=2};
static struct vb2_queue *v4l2_m2m_get_src_vq(struct v4l2_m2m_ctx *c){return &c->src;}
static struct vb2_queue *v4l2_m2m_get_dst_vq(struct v4l2_m2m_ctx *c){return &c->dst;}
static bool vb2_is_streaming(struct vb2_queue *q){return q->streaming;}
static unsigned v4l2_m2m_num_src_bufs_ready(struct v4l2_m2m_ctx *c){return c->in.tail-c->in.head;}
static unsigned v4l2_m2m_num_dst_bufs_ready(struct v4l2_m2m_ctx *c){return c->out.tail-c->out.head;}
static struct vb2_v4l2_buffer *host_remove(struct host_queue *q){if(q->head==q->tail)return NULL;struct vb2_v4l2_buffer *b=q->items[(q->head++)%64];assert(b->state==1);b->state=2;return b;}
static struct vb2_v4l2_buffer *v4l2_m2m_src_buf_remove(struct v4l2_m2m_ctx *c){return host_remove(&c->in);}
static struct vb2_v4l2_buffer *v4l2_m2m_dst_buf_remove(struct v4l2_m2m_ctx *c){return host_remove(&c->out);}
static void *vb2_plane_vaddr(struct vb2_buffer *b,unsigned plane){assert(!plane);return b->data;}
static unsigned vb2_plane_size(struct vb2_buffer *b,unsigned plane){assert(!plane);return b->size;}
static unsigned vb2_get_plane_payload(struct vb2_buffer *b,unsigned plane){assert(!plane);return b->payload;}
static void vb2_set_plane_payload(struct vb2_buffer *b,unsigned plane,unsigned payload){assert(!plane && payload<=b->size);b->payload=payload;}
static void v4l2_m2m_buf_done(struct vb2_v4l2_buffer *b,unsigned state){assert(b->state==2);b->state=state==VB2_BUF_STATE_ERROR?4:3;b->done++;}
static void vb2_queue_error(struct vb2_queue *q){q->error=true;}
static void iris_helper_buffers_done(struct iris_inst *i,unsigned type,unsigned state){struct vb2_v4l2_buffer *b;struct host_queue *q=V4L2_TYPE_IS_OUTPUT(type)?&i->m2m_ctx->in:&i->m2m_ctx->out;while((b=host_remove(q)))v4l2_m2m_buf_done(b,state);}
static void v4l2_event_queue_fh(struct v4l2_fh *f,struct v4l2_event *e){if(e->type==V4L2_EVENT_SOURCE_CHANGE)f->source_events++;else {assert(e->type==V4L2_EVENT_EOS);f->eos_events++;}}
static int v4l2_m2m_ioctl_streamon(struct file *f,void *fh,unsigned type){(void)fh;struct iris_inst *i=container_of(f->private_data,struct iris_inst,fh);(V4L2_TYPE_IS_OUTPUT(type)?&i->m2m_ctx->src:&i->m2m_ctx->dst)->streaming=true;return 0;}
static int v4l2_m2m_ioctl_qbuf(struct file *f,void *fh,struct v4l2_buffer *v){(void)fh;struct iris_inst *i=container_of(f->private_data,struct iris_inst,fh);bool input=V4L2_TYPE_IS_OUTPUT(v->type);struct host_queue *q=input?&i->m2m_ctx->in:&i->m2m_ctx->out;assert(v->index<4);struct vb2_v4l2_buffer *b=(input?i->m2m_ctx->source:i->m2m_ctx->capture)[v->index];assert(b && (b->state==0 || b->state==3));b->state=1;q->items[(q->tail++)%64]=b;return 0;}
#endif
