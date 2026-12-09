/* SPDX-License-Identifier: GPL-2.0-only */
/* Included after sc8180x_boot is defined; host replay executes this same parser. */
static int sc_async_message(struct sc8180x_boot *b,const u32 *p)
{
 unsigned int sid=READ_ONCE(b->session_owner_id),slot,index,token,packet[32];
 unsigned long flags;
 bool hidden_subframe = false;
 bool vp8_drop = false;
 int ret=-EPROTO;
 if(!sid || p[2]!=sid)return ret;
 if(p[1]==0x21001) {
  if (b->single_stream_ubwc && p[0] >= 36 && p[3] == 0x1000006) {
   u32 rel_iova = p[6], rel_tag = p[8];
   u32 rel_slot = sc_pool_output_slot(rel_tag, SC_POOL_MODE(&b->core));
   struct sc_pool_buffer *rbuf;

   if (rel_slot >= b->pool_count[0] ||
       rel_tag != READ_ONCE(b->pool_output_tag[rel_slot]) ||
       rel_iova != lower_32_bits(b->pool[rel_slot].iova))
    return -EPROTO;
   rbuf = &b->pool[rel_slot];
   rbuf->fw_readonly = false;
   if (rbuf->user_returned) {
    rbuf->user_returned = false;
    if (READ_ONCE(b->session_expected) != HFI_MSG_SESSION_STOP) {
     b->pool_seen[0] &= ~BIT(rel_slot);
     return sc_async_requeue_hidden(b, sid, rel_slot);
    }
   }
   return 0;
  }
  if(b->frame_sequence_seen || !sc_next_sequence_bounded(p,p[0],sid,&b->format,16))return ret;
  b->frame_sequence_seen=true;b->frame_sequences++;
  complete(&b->frame_sequence_done);return 0;
 }
 if(p[1]==0x22100d)return p[0]==16 && !p[3] && b->frame_continued?0:-EPROTO;
 if(p[1]==0x221007) {
  bool vpx = sc_codec_is_vpx(b->format.codec);
  u32 expected_addr;
  bool vpx_eos, vpx_eos_status, vpx_extended;

  if (p[0] < 36 || p[0] > 128 || p[0] % 4)
   return ret;
  vpx_eos = vpx && !p[6];
  expected_addr = vpx_eos ? SC_FRAME_EOS_DUMMY_ADDR :
                  lower_32_bits(b->frame_input_iova);
  if (p[7] != expected_addr)
   return ret;
  /* Iris1 handles the synthetic EOS separately from coded inputs.
   * The offset, length and extradata words can contain opaque values.
   * Only the drain ledger may accept this status, and LAST still
   * requires a matching output EOS.
   */
  vpx_eos_status = vpx_eos && READ_ONCE(b->eos_armed) && p[0] == 84 &&
                   p[3] == 0x01001005;
  if (p[3] && !vpx_eos_status)
   return ret;
  /* The 84-byte VPx completion has offset zero and a nonzero input tag.
   * It can report opaque filled_len and extradata_buffer values. Neither
   * field is used to access memory or retire a buffer.
   */
  vpx_extended = vpx && p[0] == 84 && !p[4] && p[6];
  if (!vpx_extended && !vpx_eos_status && (p[5] || p[8]))
   return ret;
  spin_lock_irqsave(&b->pipe_lock,flags);
  /* The real HEVC EBD from Stage101 reports zero remaining length for
   * consumed input, with the nonzero input tag intact. Length alone must
   * not classify EOS. Tag zero is reserved for our explicit EOS request;
   * the ledger also requires EOS to have actually been sent. */
  if(!p[6]) {
   ret=p[4] && !vpx_eos_status?-EPROTO:sc_pipe_eos_reply(&b->pipe,1);
   if(!ret){b->eos_ebd_seen=true;b->eos_ebds++;}
  } else {
   bool length_ok=p[4]==b->frame_coded_bytes ||
    (b->format.codec==SC_NEXT_HEVC && !p[4]) || vpx_extended;
   token=READ_ONCE(b->pipe_input_token);
   ret=!b->frame_coded_bytes || b->frame_coded_bytes>SC_FRAME_INPUT_SIZE ||
    !length_ok || p[6]!=token?-EPROTO:sc_pipe_ack(&b->pipe,token);
   if(!ret){b->frame_input_seen=true;b->frame_ebds++;}
  }
  spin_unlock_irqrestore(&b->pipe_lock,flags);
  if(!ret && p[6])complete(&b->frame_input_done);
  return ret;
 }
 {
  u32 stream = b->single_stream_ubwc ? 0u : 1u;
  u32 base = stream ? SC_POOL_MAX : 0u;
  bool fw_readonly = b->single_stream_ubwc && !!(p[8] & 0x200u);
  u32 fflags = b->single_stream_ubwc ? (p[8] & ~0x200u) : p[8];

  if(p[1]!=0x221008 || p[0]<100 || p[0]>128 || p[3]!=stream ||
     !sc_pool_output_tag_valid(p[21],SC_POOL_MODE(&b->core)))return ret;
  slot=sc_pool_output_slot(p[21],SC_POOL_MODE(&b->core));index=base+slot;
  if(slot>=b->pool_count[stream] || p[21]!=b->pool_output_tag[slot] ||
     !b->pool[index].cpu || (b->pool_seen[stream]&BIT(slot)))return ret;
  if(!p[13]) {
   u32 expected_flags = 1;

   if (b->format.codec == SC_NEXT_VP8 && !(fflags & 1) && (fflags & 0x20000000) && p[7]) {
    vp8_drop = true;
    ret = (p[4] || p[5] || p[6] || p[12] != b->pool[index].size ||
           p[23] != lower_32_bits(b->pool[index].iova)) ? -EPROTO : 0;
   } else {
    if (sc_codec_is_vpx(b->format.codec) &&
        (fflags == 0x20000021 || fflags == 0x20000001))
     expected_flags = fflags;
    if (b->single_stream_ubwc && (p[8] & 0x200u))
     expected_flags |= 0x200u;
    ret = sc_pool_empty_reply_flags(p, p[0], sid, stream, p[21],
                                    lower_32_bits(b->pool[index].iova),
                                    b->pool[index].size, 1, expected_flags);
   }
  } else {
   if(!b->frame_continued || p[6] || !p[7])return ret;
   memcpy(packet,p,p[0]);packet[8]=fflags & ~1u;
   if (b->format.codec == SC_NEXT_VP8 && (fflags & 0x20000000)) {
    vp8_drop = true;
    packet[8] = 0;
   } else if (b->format.codec == SC_NEXT_VP9 && fflags == 0x20000400) {
    hidden_subframe = true;
    packet[8] = 0;
   }
   ret = b->single_stream_ubwc ?
         sc_next_output_ubwc(packet,p[0],sid,lower_32_bits(b->pool[index].iova),b->pool[index].size,&b->format,1) :
         sc_next_output_bounded(packet,p[0],sid,lower_32_bits(b->pool[index].iova),b->pool[index].size,&b->format,1);
  }
  if(ret)return ret;
  spin_lock_irqsave(&b->pipe_lock,flags);
  if (hidden_subframe || vp8_drop) {
   ret = vp8_drop ? sc_pipe_drop_frame(&b->pipe, p[7]) :
                    sc_pipe_hidden_subframe(&b->pipe, p[7]);
   if (!ret) {
    b->pool_verified++;
    b->session_fill_dones++;
    if (vp8_drop && b->active_session && b->active_session->sc_output2_handoff)
     WRITE_ONCE(b->handed_back, b->handed_back + 1);
    if (fw_readonly) {
     b->pool[index].fw_readonly = true;
     b->pool[index].user_returned = true;
     b->pool_seen[stream] |= BIT(slot);
    }
   }
   spin_unlock_irqrestore(&b->pipe_lock, flags);
   return (ret || fw_readonly) ? ret : sc_async_requeue_hidden(b, sid, slot);
  }
  if(p[13])ret=sc_pipe_output(&b->pipe,p[7],slot,p[22]);
  if(!ret && (fflags&1))ret=sc_pipe_eos_reply(&b->pipe,0);
  if(!ret) {
   b->pool[index].fw_readonly = fw_readonly;
   b->pool[index].user_returned = false;
   b->pool_seen[stream]|=BIT(slot);b->pool_verified++;b->session_fill_dones++;
   if(p[13]){
    b->frame_outputs++;b->frame_output_seen=true;
    if (b->single_stream_ubwc)
     b->pool_user_mask |= BIT(slot);
   }
   if(fflags&1){b->eos_fbd_seen=true;b->eos_fbds++;b->eos_output_slot=slot;}
  }
  spin_unlock_irqrestore(&b->pipe_lock,flags);
  return ret;
 }
}

