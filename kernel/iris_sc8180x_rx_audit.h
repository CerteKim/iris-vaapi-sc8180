/* SPDX-License-Identifier: GPL-2.0-only */
/* Capture only the first rejected, already-read HFI packet. No new reads,
 * parsing exceptions, queue consumption, allocation or firmware commands. */
#ifndef IRIS_SC8180X_RX_AUDIT_H
#define IRIS_SC8180X_RX_AUDIT_H
#define SC_RX_AUDIT_WORDS 32u
struct sc_rx_audit {
 int error;
 unsigned int bytes,copied_bytes,session_id,expected_token;
 unsigned int expected_input_bytes,expected_input_address,codec;
 unsigned int words[SC_RX_AUDIT_WORDS];
};
static inline int sc_rx_audit_capture(struct sc_rx_audit *s,const unsigned int *p,
 unsigned int available,int error,unsigned int sid,unsigned int token,
 unsigned int input_bytes,unsigned int address,unsigned int codec)
{
 unsigned int i,n;
 if(!s || !p || s->copied_bytes || !error || available<8 ||
    p[0]<8 || p[0]%4 || p[0]>available)return 0;
 n=p[0]/4;
 if(n>SC_RX_AUDIT_WORDS)n=SC_RX_AUDIT_WORDS;
 s->error=error;s->bytes=p[0];s->copied_bytes=n*4;
 s->session_id=sid;s->expected_token=token;
 s->expected_input_bytes=input_bytes;s->expected_input_address=address;s->codec=codec;
 for(i=0;i<n;i++)s->words[i]=p[i];
 return 1;
}
#endif
