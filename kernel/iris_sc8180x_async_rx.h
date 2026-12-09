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
  if(b->frame_sequence_seen || !sc_next_sequence_bounded(p,p[0],sid,&b->format,3))return ret;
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
 if(p[1]!=0x221008 || p[0]<100 || p[0]>128 || p[3]!=1 ||
    !sc_pool_output_tag_valid(p[21],SC_POOL_MODE(&b->core)))return ret;
 slot=sc_pool_output_slot(p[21],SC_POOL_MODE(&b->core));index=SC_POOL_MAX+slot;
 if(slot>=b->pool_count[1] || p[21]!=b->pool_output_tag[slot] ||
    !b->pool[index].cpu || (b->pool_seen[1]&BIT(slot)))return ret;
 if(!p[13]) {
  u32 expected_flags = 1;

  if (b->format.codec == SC_NEXT_VP8 && !(p[8] & 1) && (p[8] & 0x20000000) && p[7]) {
   /* Standalone VP8 invisible altref frame (show_frame=0) returned as
    * an empty DROP_FRAME FBD. Validate address/tag and retire its token. */
   vp8_drop = true;
   ret = (p[4] || p[5] || p[6] || p[12] != b->pool[index].size ||
          p[23] != lower_32_bits(b->pool[index].iova)) ? -EPROTO : 0;
  } else {
   /* VPx can return EOS | DROP_FRAME (VP8: 0x20000001, VP9: 0x20000021)
    * on an empty buffer. */
   if (sc_codec_is_vpx(b->format.codec) &&
       (p[8] == 0x20000021 || p[8] == 0x20000001))
    expected_flags = p[8];
   ret = sc_pool_empty_reply_flags(p, p[0], sid, 1, p[21],
                                   lower_32_bits(b->pool[index].iova),
                                   b->pool[index].size, 1, expected_flags);
  }
 } else {
  if(!b->frame_continued || p[6] || !p[7])return ret;
  memcpy(packet,p,p[0]);packet[8]&=~1u;
  /* SC8180X marks non-display VPx frames with DROP_FRAME (0x20000000).
   * VP9 packs hidden subframes inside a superframe sharing one token,
   * whereas VP8 invisible altref frames own a standalone input token. */
  if (b->format.codec == SC_NEXT_VP8 && (p[8] & 0x20000000)) {
   vp8_drop = true;
   packet[8] = 0;
  } else if (b->format.codec == SC_NEXT_VP9 && p[8] == 0x20000400) {
   hidden_subframe = true;
   packet[8] = 0;
  }
  ret=sc_next_output_bounded(packet,p[0],sid,lower_32_bits(b->pool[index].iova),b->pool[index].size,&b->format,1);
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
  }
  spin_unlock_irqrestore(&b->pipe_lock, flags);
  return ret ? ret : sc_async_requeue_hidden(b, sid, slot);
 }
 if(p[13])ret=sc_pipe_output(&b->pipe,p[7],slot,p[22]);
 if(!ret && (p[8]&1))ret=sc_pipe_eos_reply(&b->pipe,0);
 if(!ret) {
  b->pool_seen[1]|=BIT(slot);b->pool_verified++;b->session_fill_dones++;
  if(p[13]){b->frame_outputs++;b->frame_output_seen=true;}
  if(p[8]&1){b->eos_fbd_seen=true;b->eos_fbds++;b->eos_output_slot=slot;}
 }
 spin_unlock_irqrestore(&b->pipe_lock,flags);
 return ret;
}

