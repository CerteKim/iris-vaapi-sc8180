/* SPDX-License-Identifier: GPL-2.0-only */
/* Bounded720p H264 test protocol and visible NV12 layout; no generic decoder ABI. */
#ifndef IRIS_SC8180X_FRAME_H
#define IRIS_SC8180X_FRAME_H
#include "iris_sc8180x_pool.h"
#include "h264-720p-motion.h"
#include "h264-720p-ip.h"
#define SC_FRAME_MODE(c) ((c)->sc8180x_ip_stream ? 2u : (c)->sc8180x_motion)
#define SC_FRAME_DONE(b) ((b)->core.sc8180x_stream_test ? (b)->frame_completed : (b)->frame_verified)
#define SC_FRAME_INPUT_SIZE 4194304u
/* Stage89 changes only the EOS allocation length, never coded input length. */
#define SC_FRAME_EOS_ALLOC(c) ((c)->sc8180x_zero_alloc_eos ? 0u : SC_FRAME_INPUT_SIZE)
/* Exact legacy Iris1 synthetic EOS marker; no payload or allocation at it. */
#define SC_FRAME_EOS_DUMMY_ADDR 0xdeadb000u
#define SC_FRAME_EOS_ADDR(c, mapped) ((c)->sc8180x_iris1_eos ? SC_FRAME_EOS_DUMMY_ADDR : (mapped))
#define SC_FRAME_CODED_SIZE 40975u
#define SC_FRAME_CAPTURE_SIZE 1413120u
#define SC_FRAME_VISIBLE_SIZE 1382400u
#define SC_FRAME_PRELOAD_WORDS 44u
static const u32 sc_frame_sequence[] = {
	0xb0, 0x21001, 0x1, 0x1000003, 0x1000001, 0x9,
	0x1001, 0x2, 0x500, 0x2d0, 0x1005, 0x20,
	0x200, 0x1003007, 0x2, 0x0, 0x1003009, 0x1,
	0x100300a, 0x0, 0x1204004, 0x1, 0x202001, 0x0,
	0x0, 0x0, 0x7, 0x0, 0x0, 0x0,
	0x0, 0x700000e, 0x1c, 0x0, 0x0, 0x0,
	0x0, 0x500, 0x2d0, 0x100300b, 0x5, 0x0,
	0x5, 0x0,
};
/* Stage80 real I/P SUFFICIENT reply (ip-sequence-fixture.json). The one-ref,
 * no-reorder GOP reports different counts from the all-IDR stream. Keep the
 * whole observed packet strict; only session_id is supplied by the caller.
 */
static const u32 sc_frame_sequence_ip[] = {
	0xb0, 0x21001, 0x1, 0x1000003, 0x1000001, 0x9,
	0x1001, 0x2, 0x500, 0x2d0, 0x1005, 0x20,
	0x200, 0x1003007, 0x2, 0x0, 0x1003009, 0x1,
	0x100300a, 0x0, 0x1204004, 0x1, 0x202001, 0x0,
	0x0, 0x0, 0x3, 0x0, 0x0, 0x0,
	0x0, 0x700000e, 0x1c, 0x0, 0x0, 0x0,
	0x0, 0x500, 0x2d0, 0x100300b, 0x1, 0x1,
	0x1, 0x0,
};
static const u32 sc_frame_preload_words[] = {
	24, 0x11001, 1, 1, 0x2002, 1,
	32, 0x11001, 1, 1, 0x201001, 1, 4, 4,
	32, 0x11001, 1, 1, 0x201001, 2, 18, 18,
	32, 0x11001, 1, 1, 0x201001, 3, 18, 18,
	28, 0x11001, 1, 1, 0x20100c, 2, 1445888,
	28, 0x11001, 1, 1, 0x20100c, 3, 1413120,
};
static const unsigned char sc_frame_reference_sha[32] = {0xa1,0x54,0xdf,0x3d,0x65,0xe2,0xb2,0xec,0x6f,0x3d,0x15,0xda,0x60,0xbb,0x35,0x5a,0xb6,0x2b,0x36,0x9d,0xdb,0x89,0xee,0xbf,0xba,0xc3,0xa3,0x2d,0x65,0xec,0x27,0x7c};
static inline const unsigned char *sc_frame_reference(void)
{
 return sc_frame_reference_sha;
}
static inline const struct sc_motion_reference *sc_frame_test_reference(unsigned int mode, unsigned int frame)
{
 if (frame >= SC_MOTION_FRAMES)
  return NULL;
 return mode == 2 ? &sc_ip_frames[frame] : mode == 1 ? &sc_motion_frames[frame] : NULL;
}
static inline unsigned int sc_frame_coded_bytes(unsigned int mode, unsigned int frame)
{
 const struct sc_motion_reference *r = sc_frame_test_reference(mode, frame);
 return mode ? (r ? r->coded_bytes : 0) : SC_FRAME_CODED_SIZE;
}
static inline const unsigned char *sc_frame_reference_at(unsigned int mode, unsigned int frame)
{
 const struct sc_motion_reference *r = sc_frame_test_reference(mode, frame);
 return mode ? (r ? r->visible_sha : NULL) : sc_frame_reference();
}
static inline void sc_frame_preload(u32 *out, u32 sid)
{
 unsigned int i;
 memcpy(out, sc_frame_preload_words, sizeof(sc_frame_preload_words));
 for (i = 0; i < SC_FRAME_PRELOAD_WORDS; i += out[i] / 4)
  out[i + 2] = sid;
}
static inline void sc_frame_empty(u32 *out, u32 sid, u32 addr)
{
 const u32 packet[15] = {60,0x211004,sid,0,0,0,0,0,0,
                        SC_FRAME_INPUT_SIZE,SC_FRAME_CODED_SIZE,0,addr,0,0};
 memcpy(out, packet, sizeof(packet));
}
static inline int sc_frame_sequence_mode_ok(const u32 *p, unsigned int bytes, u32 sid, unsigned int ip)
{
 const u32 *expected = ip ? sc_frame_sequence_ip : sc_frame_sequence;
 unsigned int i;
 if (bytes != sizeof(sc_frame_sequence) || p[2] != sid || !sid)
  return 0;
 for (i = 0; i < sizeof(sc_frame_sequence)/sizeof(u32); i++)
  if (i != 2 && p[i] != expected[i])
   return 0;
 return 1;
}
static inline int sc_frame_sequence_ok(const u32 *p, unsigned int bytes, u32 sid)
{
 return sc_frame_sequence_mode_ok(p, bytes, sid, 0);
}
static inline int sc_frame_ebd_size_ok(const u32 *p, u32 bytes, u32 sid, u32 addr, u32 coded_bytes)
{
 /* Actual Stage52/75 legacy EBD: filled_len precedes offset. The fixed
  * nine-word header may be followed by vendor statistics (84 bytes here).
  */
 return bytes >= 36 && bytes <= 128 && !(bytes % 4) &&
        p[0] == bytes && p[1] == 0x221007 && p[2] == sid && !p[3] &&
        coded_bytes && coded_bytes <= SC_FRAME_INPUT_SIZE &&
        p[4] == coded_bytes && !p[5] && !p[6] && p[7] == addr && !p[8];
}
static inline int sc_frame_ebd_ok(const u32 *p, u32 bytes, u32 sid, u32 addr)
{
 return sc_frame_ebd_size_ok(p, bytes, sid, addr, SC_FRAME_CODED_SIZE);
}
/* EOS uses the mapped private input allocation, zero payload and flags=EOS.
 * It is a separate synthetic request, never another coded picture.
 */
static inline void sc_frame_eos(u32 *out, u32 sid, u32 addr)
{
 sc_frame_empty(out, sid, addr);
 out[5] = 1;
 out[10] = 0;
}
static inline int sc_frame_eos_ebd_ok(const u32 *p, u32 bytes, u32 sid, u32 addr)
{
 return bytes >= 36 && bytes <= 128 && !(bytes % 4) && p[0] == bytes &&
        p[1] == 0x221007 && p[2] == sid && !p[3] && !p[4] && !p[5] &&
        !p[6] && p[7] == addr && !p[8];
}
/* HFI_BUFFERFLAG_DATACORRUPT in iris_hfi_gen1_defines.h. Never copy it. */
#define SC_FRAME_FLAG_DATACORRUPT 0x8u
static inline int sc_frame_output_result(const u32 *p, u32 bytes, u32 sid, u32 addr, u32 picture)
{
 u32 flags = picture == 1 ? 0x20u : 0u;
 if (!(bytes >= 100 && bytes <= 128 && !(bytes % 4) && p[0] == bytes &&
        p[1] == 0x221008 && p[2] == sid && p[3] == 1 && !p[4] && !p[5] &&
        (picture == 1 || picture == 2) &&
        p[12] == 1413120 && p[13] == 1413120 && !p[14] &&
        p[15] == 1280 && p[16] == 720 && !p[17] && !p[18] &&
        p[22] == picture && p[23] == addr && !p[24]))
  return -EPROTO;
 if (p[8] == flags)
  return 0;
 return p[8] == (flags | SC_FRAME_FLAG_DATACORRUPT) ? -EBADMSG : -EPROTO;
}
static inline int sc_frame_output_kind_ok(const u32 *p, u32 bytes, u32 sid, u32 addr, u32 picture)
{
 return !sc_frame_output_result(p, bytes, sid, addr, picture);
}
static inline int sc_frame_output_ok(const u32 *p, u32 bytes, u32 sid, u32 addr)
{
 return sc_frame_output_kind_ok(p, bytes, sid, addr, 1);
}
static inline void sc_frame_copy_visible(unsigned char *out, const unsigned char *nv12)
{
 memcpy(out, nv12, 1280u * 720u);
 memcpy(out + 1280u * 720u, nv12 + 1280u * 736u, 1280u * 360u);
}
static inline void sc_frame_write_nv12(unsigned char *nv12, const unsigned char *visible)
{
 memset(nv12, 0, SC_FRAME_CAPTURE_SIZE);
 memcpy(nv12, visible, 1280u * 720u);
 memcpy(nv12 + 1280u * 736u, visible + 1280u * 720u, 1280u * 360u);
}
#endif
