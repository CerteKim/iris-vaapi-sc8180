/* SPDX-License-Identifier: GPL-2.0-only */
/* Included after sc8180x_session and sc8180x_boot are defined. */
static int sc_async_message(struct sc8180x_boot *b, struct sc8180x_session *s, const u32 *p)
{
 unsigned int sid = s->sid, slot, index, token, packet[32];
 unsigned long flags;
 bool hidden_subframe = false;
 bool vp8_drop = false;
 int ret = -EPROTO;

 if (!sid || p[2] != sid)
  return ret;
 if (p[1] == 0x21001) {
  if (s->single_stream_ubwc && p[0] >= 36 && p[3] == 0x1000006) {
   u32 rel_iova = p[6], rel_tag = p[8];
   u32 rel_slot = sc_pool_output_slot(rel_tag, SC_POOL_MODE(&b->core));
   struct sc_pool_buffer *rbuf;
   bool need_requeue = false;

   spin_lock_irqsave(&s->pipe_lock, flags);
   if (rel_slot >= s->pool_count[0] ||
       rel_tag != s->pool_output_tag[rel_slot] ||
       rel_iova != lower_32_bits(s->pool[rel_slot].iova)) {
    spin_unlock_irqrestore(&s->pipe_lock, flags);
    return -EPROTO;
   }
   rbuf = &s->pool[rel_slot];
   rbuf->fw_readonly = false;
   if (rbuf->user_returned) {
    rbuf->user_returned = false;
    if (READ_ONCE(s->cmd_expected) != HFI_MSG_SESSION_STOP &&
        READ_ONCE(s->cmd_expected) != HFI_MSG_SESSION_FLUSH &&
        !READ_ONCE(s->drc_pending)) {
     s->pool_seen[0] &= ~BIT(rel_slot);
     need_requeue = true;
    }
   }
   spin_unlock_irqrestore(&s->pipe_lock, flags);
   if (need_requeue)
    return sc_async_requeue_hidden(b, s, rel_slot);
   return 0;
  }
  {
   struct sc_decode_format new_fmt;
   u32 drc_type = 0;

   if (!sc_parse_sequence_drc(p, p[0], sid, &s->format, &new_fmt, &drc_type, 16))
    return ret;
   if (!s->frame_sequence_seen && drc_type == 0x1000001 &&
       new_fmt.stride == s->format.stride &&
       new_fmt.scanlines == s->format.scanlines &&
       new_fmt.uv_lines == s->format.uv_lines &&
       new_fmt.capture_size == s->format.capture_size) {
    s->format = new_fmt;
    s->frame_sequence_seen = true;
    b->frame_sequences++;
    complete(&s->frame_sequence_done);
    return 0;
   }
   spin_lock_irqsave(&s->pipe_lock, flags);
   if (s->drc_pending) {
    spin_unlock_irqrestore(&s->pipe_lock, flags);
    return -EPROTO;
   }
   s->drc_new_format = new_fmt;
   s->drc_type = drc_type;
   s->drc_phase = SC_DRC_DRAIN_OLD;
   WRITE_ONCE(s->drc_pending, true);
   spin_unlock_irqrestore(&s->pipe_lock, flags);
   b->drc_events++;
   b->frame_sequences++;
   complete(&s->frame_sequence_done);
   complete(&s->frame_input_done);
   return 0;
  }
 }
 if (p[1] == 0x22100d)
  return p[0] == 16 && !p[3] && s->frame_continued ? 0 : -EPROTO;
 if (p[1] == 0x221007) {
  bool vpx = sc_codec_is_vpx(s->format.codec);
  u32 expected_addr;
  bool vpx_eos, vpx_eos_status, vpx_extended;

  if (p[0] < 36 || p[0] > 128 || p[0] % 4)
   return ret;
  vpx_eos = vpx && !p[6];
  expected_addr = vpx_eos ? SC_FRAME_EOS_DUMMY_ADDR :
                  lower_32_bits(s->frame_input_iova);
  if (p[7] != expected_addr)
   return ret;
  vpx_eos_status = vpx_eos && READ_ONCE(s->eos_armed) && p[0] == 84 &&
                   p[3] == 0x01001005;
  if (p[3] && !vpx_eos_status)
   return ret;
  vpx_extended = vpx && p[0] == 84 && !p[4] && p[6];
  if (!vpx_extended && !vpx_eos_status && (p[5] || p[8]))
   return ret;
  spin_lock_irqsave(&s->pipe_lock, flags);
  if (!p[6]) {
   ret = p[4] && !vpx_eos_status ? -EPROTO : sc_pipe_eos_reply(&s->pipe, 1);
   if (!ret) {
    s->eos_ebd_seen = true;
    b->eos_ebds++;
   }
  } else {
   bool stopping = READ_ONCE(s->cmd_expected) == HFI_MSG_SESSION_STOP;
   u32 coded = READ_ONCE(s->frame_coded_bytes);
   bool length_ok = p[4] == coded ||
    (s->format.codec == SC_NEXT_HEVC && !p[4]) || vpx_extended ||
    (stopping && !p[4]);
   token = READ_ONCE(s->pipe_input_token);
   ret = !coded || coded > SC_FRAME_INPUT_SIZE ||
    !length_ok || p[6] != token ? -EPROTO : sc_pipe_ack(&s->pipe, token);
   if (!ret) {
    s->frame_input_seen = true;
    b->frame_ebds++;
   }
  }
  spin_unlock_irqrestore(&s->pipe_lock, flags);
  if (!ret && p[6])
   complete(&s->frame_input_done);
  return ret;
 }
 {
  u32 stream = s->single_stream_ubwc ? 0u : 1u;
  u32 base = stream ? SC_POOL_MAX : 0u;
  bool fw_readonly = s->single_stream_ubwc && !!(p[8] & 0x200u);
  u32 fflags = s->single_stream_ubwc ? (p[8] & ~0x200u) : p[8];
  u32 buf_iova, buf_size;

  if (p[1] != 0x221008 || p[0] < 100 || p[0] > 128 || p[3] != stream ||
      !sc_pool_output_tag_valid(p[21], SC_POOL_MODE(&b->core)))
   return ret;
  slot = sc_pool_output_slot(p[21], SC_POOL_MODE(&b->core));
  index = base + slot;
  spin_lock_irqsave(&s->pipe_lock, flags);
  if (slot >= s->pool_count[stream] || p[21] != s->pool_output_tag[slot] ||
      !s->pool[index].cpu || (s->pool_seen[stream] & BIT(slot))) {
   spin_unlock_irqrestore(&s->pipe_lock, flags);
   return ret;
  }
  buf_iova = lower_32_bits(s->pool[index].iova);
  buf_size = s->pool[index].size;
  spin_unlock_irqrestore(&s->pipe_lock, flags);
  if (!p[13]) {
   u32 expected_flags = 1;

   if (s->format.codec == SC_NEXT_VP8 && !(fflags & 1) && (fflags & 0x20000000) && p[7]) {
    vp8_drop = true;
    ret = (p[4] || p[5] || p[6] || p[12] != buf_size ||
           p[23] != buf_iova) ? -EPROTO : 0;
   } else {
    if (sc_codec_is_vpx(s->format.codec) &&
        (fflags == 0x20000021 || fflags == 0x20000001))
     expected_flags = fflags;
    if (s->single_stream_ubwc && (p[8] & 0x200u))
     expected_flags |= 0x200u;
    ret = sc_pool_empty_reply_flags(p, p[0], sid, stream, p[21],
                                    buf_iova, buf_size, 1, expected_flags);
   }
  } else {
   if (!s->frame_continued || p[6] || !p[7])
    return ret;
   memcpy(packet, p, p[0]);
   packet[8] = fflags & ~1u;
   if (s->format.codec == SC_NEXT_VP8 && (fflags & 0x20000000)) {
    vp8_drop = true;
    packet[8] = 0;
   } else if (s->format.codec == SC_NEXT_VP9 && fflags == 0x20000400) {
    hidden_subframe = true;
    packet[8] = 0;
   }
   ret = s->single_stream_ubwc ?
         sc_next_output_ubwc(packet, p[0], sid, buf_iova, buf_size, &s->format, 1) :
         sc_next_output_bounded(packet, p[0], sid, buf_iova, buf_size, &s->format, 1);
  }
  if (ret)
   return ret;
  spin_lock_irqsave(&s->pipe_lock, flags);
  if (hidden_subframe || vp8_drop) {
   ret = vp8_drop ? sc_pipe_drop_frame(&s->pipe, p[7]) :
                    sc_pipe_hidden_subframe(&s->pipe, p[7]);
   if (!ret) {
    b->pool_verified++;
    b->session_fill_dones++;
    if (vp8_drop && s->inst && s->inst->sc_output2_handoff)
     WRITE_ONCE(s->handed_back, s->handed_back + 1);
    if (fw_readonly || READ_ONCE(s->drc_pending) ||
        READ_ONCE(s->cmd_expected) == HFI_MSG_SESSION_FLUSH) {
     if (fw_readonly) {
      s->pool[index].fw_readonly = true;
      s->pool[index].user_returned = true;
     }
     s->pool_seen[stream] |= BIT(slot);
    }
   }
   spin_unlock_irqrestore(&s->pipe_lock, flags);
   return (ret || fw_readonly || READ_ONCE(s->drc_pending) ||
           READ_ONCE(s->cmd_expected) == HFI_MSG_SESSION_FLUSH) ?
          ret : sc_async_requeue_hidden(b, s, slot);
  }
  if (p[13])
   ret = sc_pipe_output_rect(&s->pipe, p[7], slot, p[22], p[15], p[16]);
  if (!ret && (fflags & 1))
   ret = sc_pipe_eos_reply(&s->pipe, 0);
  if (!ret) {
   s->pool[index].fw_readonly = fw_readonly;
   s->pool[index].user_returned = false;
   s->pool_seen[stream] |= BIT(slot);
   b->pool_verified++;
   b->session_fill_dones++;
   if (p[13]) {
    b->frame_outputs++;
    s->frame_output_seen = true;
    if (s->single_stream_ubwc)
     s->pool_user_mask |= BIT(slot);
   }
   if (fflags & 1) {
    s->eos_fbd_seen = true;
    b->eos_fbds++;
    s->eos_output_slot = slot;
   }
  }
  spin_unlock_irqrestore(&s->pipe_lock, flags);
  return ret;
 }
}
