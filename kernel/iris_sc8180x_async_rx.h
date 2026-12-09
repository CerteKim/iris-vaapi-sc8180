/* SPDX-License-Identifier: GPL-2.0-only */
/* Included after sc8180x_boot is defined; host replay executes this same parser. */
static int sc_async_message(struct sc8180x_boot *b,const u32 *p)
{
 unsigned int sid=READ_ONCE(b->session_owner_id),slot,index,token,packet[32];
 unsigned long flags;
 bool hidden_subframe = false;
 int ret=-EPROTO;
 if(!sid || p[2]!=sid)return ret;
 if(p[1]==0x21001) {
  if(b->frame_sequence_seen || !sc_next_sequence_bounded(p,p[0],sid,&b->format,3))return ret;
  b->frame_sequence_seen=true;b->frame_sequences++;
  complete(&b->frame_sequence_done);return 0;
 }
 if(p[1]==0x22100d)return p[0]==16 && !p[3] && b->frame_continued?0:-EPROTO;
 if(p[1]==0x221007) {
  bool vp9 = b->format.codec == SC_NEXT_VP9;
  u32 expected_addr;
  bool vp9_eos, vp9_eos_status, vp9_extended;

  if (p[0] < 36 || p[0] > 128 || p[0] % 4)
   return ret;
  vp9_eos = vp9 && !p[6];
  expected_addr = vp9_eos ? SC_FRAME_EOS_DUMMY_ADDR :
                  lower_32_bits(b->frame_input_iova);
  if (p[7] != expected_addr)
   return ret;
  /* Iris1 handles the synthetic EOS separately from coded inputs.
   * The offset, length and extradata words can contain opaque values.
   * Only the drain ledger may accept this status, and LAST still
   * requires a matching output EOS.
   */
  vp9_eos_status = vp9_eos && READ_ONCE(b->eos_armed) && p[0] == 84 &&
                   p[3] == 0x01001005;
  if (p[3] && !vp9_eos_status)
   return ret;
  /* The 84-byte VP9 completion has offset zero and a nonzero input tag.
   * It can report opaque filled_len and extradata_buffer values. Neither
   * field is used to access memory or retire a buffer.
   */
  vp9_extended = vp9 && p[0] == 84 && !p[4] && p[6];
  if (!vp9_extended && !vp9_eos_status && (p[5] || p[8]))
   return ret;
  spin_lock_irqsave(&b->pipe_lock,flags);
  /* The real HEVC EBD from Stage101 reports zero remaining length for
   * consumed input, with the nonzero input tag intact. Length alone must
   * not classify EOS. Tag zero is reserved for our explicit EOS request;
   * the ledger also requires EOS to have actually been sent. */
  if(!p[6]) {
   ret=p[4] && !vp9_eos_status?-EPROTO:sc_pipe_eos_reply(&b->pipe,1);
   if(!ret){b->eos_ebd_seen=true;b->eos_ebds++;}
  } else {
   bool length_ok=p[4]==b->frame_coded_bytes ||
    (b->format.codec==SC_NEXT_HEVC && !p[4]) || vp9_extended;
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

  /* VP9 can return EOS | SYNCFRAME | DROP_FRAME on an empty buffer. */
  if (b->format.codec == SC_NEXT_VP9 && p[8] == 0x20000021)
   expected_flags = 0x20000021;
  ret = sc_pool_empty_reply_flags(p, p[0], sid, 1, p[21],
                                  lower_32_bits(b->pool[index].iova),
                                  b->pool[index].size, 1, expected_flags);
 } else {
  if(!b->frame_continued || p[6] || !p[7])return ret;
  memcpy(packet,p,p[0]);packet[8]&=~1u;
  /* SC8180X marks the non-display part of a VP9 superframe with
   * DROP_FRAME | ENDOFSUBFRAME. Validate the returned surface as usual.
   */
  hidden_subframe = b->format.codec == SC_NEXT_VP9 && p[8] == 0x20000400;
  if (hidden_subframe)
   packet[8] = 0;
  ret=sc_next_output_bounded(packet,p[0],sid,lower_32_bits(b->pool[index].iova),b->pool[index].size,&b->format,1);
 }
 if(ret)return ret;
 spin_lock_irqsave(&b->pipe_lock,flags);
 if (hidden_subframe) {
  ret = sc_pipe_hidden_subframe(&b->pipe, p[7]);
  if (!ret) {
   b->pool_verified++;
   b->session_fill_dones++;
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

