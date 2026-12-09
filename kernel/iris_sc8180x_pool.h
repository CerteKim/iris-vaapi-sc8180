/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef IRIS_SC8180X_POOL_H
#define IRIS_SC8180X_POOL_H
#include <linux/errno.h>
#include "iris_sc8180x_tokens.h"
#define SC_POOL_MAX 24u
#define SC_STREAM_LIMIT(c) ((c)->sc8180x_long_stream ? SC_SESSION_FRAME_MAX : 256u)
#define SC_POOL_MODE(c) ((c)->sc8180x_long_stream ? 4u : (c)->sc8180x_stream_test ? 2u : (c)->sc8180x_recycle_output)
/* Mode4 uses the full non-wrapping generation namespace. RX must still
 * match the exact outstanding slot tag and reject duplicates/stale replies.
 */
static inline unsigned int sc_pool_generation_limit(unsigned int mode)
{
 return mode==4?SC_TAG_GENERATION_MAX:mode==3?4096u:mode==2?256u:24u;
}
static inline unsigned int sc_pool_output_slot(unsigned int tag, unsigned int recycle)
{
	return recycle ? tag & 31u : tag;
}
static inline int sc_pool_output_tag_valid(unsigned int tag, unsigned int recycle)
{
	return sc_pool_output_slot(tag, recycle) < SC_POOL_MAX &&
	       (!recycle || tag / 32u <= sc_pool_generation_limit(recycle));
}
/* Check before arithmetic; an unsigned wrap to generation zero is invalid. */
static inline int sc_pool_next_tag(unsigned int previous_tag,unsigned int mode,unsigned int *next)
{
 if(!next || !mode || !sc_pool_output_tag_valid(previous_tag,mode))return -EPROTO;
 if(previous_tag/32u>=sc_pool_generation_limit(mode))return -EOVERFLOW;
 *next=previous_tag+32u;
 return 0;
}
static inline int sc_pool_empty_reply_flags(const unsigned int *p, unsigned int bytes,
		unsigned int sid, unsigned int stream, unsigned int tag,
		unsigned int address, unsigned int size, unsigned int allow_view_metadata, unsigned int flags)
{
	if (bytes < 100 || bytes > 128 || bytes % 4 || p[0] != bytes ||
	    p[1] != 0x221008 || p[2] != sid || p[3] != stream || (!allow_view_metadata && p[4]) ||
	    p[8] != flags || p[12] != size || p[13] || p[14] || p[21] != tag ||
	    p[23] != address || p[24])
		return -EPROTO;
	return p[5] ? -EREMOTEIO : 0;
}
static inline int sc_pool_empty_reply_fields(const unsigned int *p, unsigned int bytes,
		unsigned int sid, unsigned int stream, unsigned int tag,
		unsigned int address, unsigned int size, unsigned int allow_view_metadata)
{
	return sc_pool_empty_reply_flags(p, bytes, sid, stream, tag, address, size, allow_view_metadata, 0);
}
static inline int sc_pool_empty_reply(const unsigned int *p, unsigned int bytes,
		unsigned int sid, unsigned int stream, unsigned int tag,
		unsigned int address, unsigned int size)
{
	return sc_pool_empty_reply_fields(p, bytes, sid, stream, tag, address, size, 0);
}
#endif
