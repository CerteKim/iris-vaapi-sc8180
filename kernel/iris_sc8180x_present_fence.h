/* SPDX-License-Identifier: GPL-2.0-only */
/* CPU producer fences. Included after iris_inst and dma-buf APIs are defined. */
#ifndef SC_FENCE_HOST_TEST
#include <linux/jiffies.h>
#endif
#define SC_PRESENT_FENCES_MAX 128u
struct iris_surface_fence {
 struct dma_fence base;
 spinlock_t lock;
 struct list_head list;
 struct dma_buf *dmabuf; /* owned only while pending, never by the resv fence */
 u64 token;
};
static const char *iris_surface_fence_get_name(struct dma_fence *fence)
{return "sc8180x-cpu-present";}
static void iris_surface_fence_release(struct dma_fence *fence)
{struct iris_surface_fence *s=container_of(fence,struct iris_surface_fence,base);kfree(s);}
static const struct dma_fence_ops iris_surface_fence_ops={
 .get_driver_name=iris_surface_fence_get_name,.get_timeline_name=iris_surface_fence_get_name,
 .release=iris_surface_fence_release,
};
static void iris_surface_fence_complete(struct iris_surface_fence *s,int error)
{
 struct dma_buf *dmabuf=s->dmabuf;
 bool cookie=dma_fence_begin_signalling();
 if(error)dma_fence_set_error(&s->base,error);
 dma_fence_signal(&s->base);dma_fence_end_signalling(cookie);
 /* The reservation holds a fence reference. A fence -> dma_buf reference
  * beyond completion would form a cycle with dma_buf -> resv -> fence. */
 s->dmabuf=NULL;dma_buf_put(dmabuf);dma_fence_put(&s->base);
}
static int iris_surface_fence_attach(struct iris_inst *inst,const struct iris_surface_fence_cmd *cmd)
{
 struct iris_surface_fence *s,*pending;
 struct dma_buf *dmabuf;
 struct dma_fence **old=NULL;
 unsigned int count=0,i;
 long remaining=msecs_to_jiffies(1000);
 int ret;
 if(cmd->dmabuf_fd<0 || !cmd->token || cmd->token<=inst->surface_fence_last_token)return -EINVAL;
 if(inst->surface_fence_pending>=SC_PRESENT_FENCES_MAX)return -ENOSPC;
 dmabuf=dma_buf_get(cmd->dmabuf_fd);
 if(IS_ERR(dmabuf))return PTR_ERR(dmabuf);
 list_for_each_entry(pending,&inst->surface_fences,list) {
  if(pending->token==cmd->token || pending->dmabuf==dmabuf){dma_buf_put(dmabuf);return -EBUSY;}
 }
 s=kzalloc(sizeof(*s),GFP_KERNEL);
 if(!s){dma_buf_put(dmabuf);return -ENOMEM;}
 spin_lock_init(&s->lock);s->token=cmd->token;s->dmabuf=dmabuf;
 dma_fence_init(&s->base,&iris_surface_fence_ops,&s->lock,inst->surface_fence_context,++inst->surface_fence_seqno);
 ret=dma_resv_lock_interruptible(dmabuf->resv,NULL);
 if(ret)goto fail;
 /* Snapshot old readers/writers and publish our write fence in one update
  * transaction. A reader submitted after CPU cache START must be waited too;
  * later consumers see our fence. Never wait for our own new fence. */
 ret=dma_resv_get_fences(dmabuf->resv,DMA_RESV_USAGE_READ,&count,&old);
 if(!ret && count>1024)ret=-E2BIG;
 if(!ret)ret=dma_resv_reserve_fences(dmabuf->resv,1);
 if(!ret)dma_resv_add_fence(dmabuf->resv,&s->base,DMA_RESV_USAGE_WRITE);
 dma_resv_unlock(dmabuf->resv);
 if(ret)goto fail;
 list_add_tail(&s->list,&inst->surface_fences);
 inst->surface_fence_pending++;inst->surface_fence_last_token=cmd->token;
 for(i=0;i<count;i++) {
  remaining=dma_fence_wait_timeout(old[i],true,remaining);
  if(remaining<=0){ret=remaining<0?(int)remaining:-ETIMEDOUT;break;}
 }
 for(i=0;i<count;i++)
  dma_fence_put(old[i]);
 kfree(old);
 if(ret) {
  list_del(&s->list);inst->surface_fence_pending--;
  iris_surface_fence_complete(s,ret);
 }
 return ret;
 fail:
 for(i=0;i<count;i++)
  dma_fence_put(old[i]);
 kfree(old);
 s->dmabuf=NULL;dma_buf_put(dmabuf);dma_fence_put(&s->base);return ret;
}
static int iris_surface_fence_signal(struct iris_inst *inst,u64 token,int error)
{
 struct iris_surface_fence *s;
 list_for_each_entry(s,&inst->surface_fences,list)if(s->token==token) {
  list_del(&s->list);inst->surface_fence_pending--;
  iris_surface_fence_complete(s,error);return 0;
 }
 return -ENOENT;
}
static void iris_surface_fence_signal_all(struct iris_inst *inst)
{
 struct iris_surface_fence *s,*next;
 list_for_each_entry_safe(s,next,&inst->surface_fences,list) {
  list_del(&s->list);inst->surface_fence_pending--;
  iris_surface_fence_complete(s,-ECANCELED);
 }
}
