/* SPDX-License-Identifier: GPL-2.0-only */
/* Ownership ledger shared by the IRQ backend and offline scheduling model.
 * Caller serializes access. Tokens are private HFI timestamps, not client PTS.
 */
#ifndef IRIS_SC8180X_PIPE_H
#define IRIS_SC8180X_PIPE_H
#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/string.h>
#else
#include <errno.h>
#include <string.h>
#endif
#define SC_PIPE_CREDITS 24u
#include "iris_sc8180x_tokens.h"
#define SC_PIPE_LIMIT SC_SESSION_FRAME_MAX
struct sc_pipe_entry {
 unsigned long long stamp;
 unsigned int token, slot, kind, frame_w, frame_h;
 unsigned char ack, ready, delivered, hidden_subframes;
};
struct sc_pipe {
 struct sc_pipe_entry entry[SC_PIPE_CREDITS];
 unsigned int queue[SC_PIPE_CREDITS], head, tail, queued, slots;
 unsigned long long submitted, acked, received, delivered;
 unsigned int last_token, active;
 unsigned int eos_sent, eos_ack, eos_marker, last;
 int error;
};
static inline struct sc_pipe_entry *sc_pipe_find(struct sc_pipe *p, unsigned int token)
{
 unsigned int i;
 if(!token)return 0;
 for(i=0;i<SC_PIPE_CREDITS;i++)if(p->entry[i].token==token)return &p->entry[i];
 return 0;
}
/* Reserve one writable slot for terminal EOS. A regular input may wait
 * for a FILL buffer before returning EBD. */
static inline int sc_pipe_output2_has_room(const struct sc_pipe *pipe,
					  unsigned int returned, unsigned int slots)
{
 return slots > 1 && pipe->submitted >= returned &&
        pipe->submitted - returned < slots - 1;
}
static inline int sc_pipe_reserve(struct sc_pipe *p,unsigned long long stamp,unsigned int *token)
{
 unsigned int i;
 if(p->error)return p->error;
 if(p->eos_sent)return -EPIPE;
 if(p->submitted>=SC_PIPE_LIMIT || p->last_token==SC_INPUT_COOKIE_MAX)return -EOVERFLOW;
 if(p->active>=SC_PIPE_CREDITS)return -EAGAIN;
 for(i=0;i<SC_PIPE_CREDITS;i++)if(!p->entry[i].token) {
  memset(&p->entry[i],0,sizeof(p->entry[i]));
  p->entry[i].stamp=stamp;p->entry[i].token=++p->last_token;p->submitted++;
  *token=p->entry[i].token;p->active++;return 0;
 }
 return -EPROTO;
}
static inline int sc_pipe_ack(struct sc_pipe *p,unsigned int token)
{
 struct sc_pipe_entry *e=sc_pipe_find(p,token);
 if(!e || e->ack)return -EPROTO;
 e->ack=1;p->acked++;
 if(e->delivered){e->token=0;p->active--;}
 return 0;
}
static inline int sc_pipe_hidden_subframe(struct sc_pipe *p, unsigned int token)
{
 struct sc_pipe_entry *e = sc_pipe_find(p, token);

 /* A VP9 superframe has at most eight subframes, including its visible one. */
 if (!e || e->ready || e->delivered || e->hidden_subframes == 7)
  return -EPROTO;
 e->hidden_subframes++;
 return 0;
}
static inline int sc_pipe_drop_frame(struct sc_pipe *p, unsigned int token)
{
 struct sc_pipe_entry *e = sc_pipe_find(p, token);

 if (!e || e->ready || e->delivered)
  return -EPROTO;
 e->delivered = 1;
 p->received++;
 p->delivered++;
 if (e->ack) {
  e->token = 0;
  p->active--;
 }
 return 0;
}
static inline int sc_pipe_output_rect(struct sc_pipe *p, unsigned int token,
				      unsigned int slot, unsigned int kind,
				      unsigned int frame_w, unsigned int frame_h)
{
 struct sc_pipe_entry *e=sc_pipe_find(p,token);
 if(!e || e->ready || e->delivered || slot>=SC_PIPE_CREDITS ||
    p->queued==SC_PIPE_CREDITS || (p->slots&(1u<<slot)) ||
    (kind!=1 && kind!=2 && kind!=4 && kind!=8))return -EPROTO;
 e->slot=slot;e->kind=kind;e->frame_w=frame_w;e->frame_h=frame_h;e->ready=1;p->slots|=1u<<slot;
 p->queue[p->tail]=(unsigned int)(e-p->entry);
 p->tail=(p->tail+1)%SC_PIPE_CREDITS;p->queued++;p->received++;return 0;
}
static inline int sc_pipe_output(struct sc_pipe *p,unsigned int token,unsigned int slot,unsigned int kind)
{
 return sc_pipe_output_rect(p, token, slot, kind, 0, 0);
}
static inline int sc_pipe_take(struct sc_pipe *p,struct sc_pipe_entry *out)
{
 struct sc_pipe_entry *e;
 if(p->error)return p->error;
 if(!p->queued)return -EAGAIN;
 e=&p->entry[p->queue[p->head]];
 if(!e->token || e->ready!=1 || e->delivered)return -EPROTO;
 e->ready=2;*out=*e;p->head=(p->head+1)%SC_PIPE_CREDITS;p->queued--;return 0;
}
static inline int sc_pipe_deliver(struct sc_pipe *p,unsigned int token)
{
 struct sc_pipe_entry *e=sc_pipe_find(p,token);
 if(!e || e->ready!=2 || e->delivered || !(p->slots&(1u<<e->slot)))return -EPROTO;
 p->slots&=~(1u<<e->slot);e->delivered=1;p->delivered++;
 if(e->ack){e->token=0;p->active--;}
 return 0;
}
static inline int sc_pipe_eos(struct sc_pipe *p)
{
 if(p->error)return p->error;
 if(p->eos_sent || !p->submitted || p->acked!=p->submitted)return -EBUSY;
 p->eos_sent=1;return 0;
}
static inline int sc_pipe_eos_reply(struct sc_pipe *p,int input)
{
 if(!p->eos_sent || (input?p->eos_ack:p->eos_marker))return -EPROTO;
 if(input)p->eos_ack=1;else p->eos_marker=1;
 return 0;
}
static inline int sc_pipe_last_ready(const struct sc_pipe *p)
{
 return !p->error && !p->last && p->eos_sent && p->eos_ack && p->eos_marker &&
        !p->active && !p->queued && p->acked==p->submitted &&
        p->received==p->submitted && p->delivered==p->submitted;
}
#endif
