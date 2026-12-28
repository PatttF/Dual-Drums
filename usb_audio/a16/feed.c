/* Stereo only. Call from a serialized worker, never from a USB ISR.
   DSP must be reset and initialized before the first slot is consumed.
   Platform owns the DSP semaphore and USB critical sections. */
#include "cancel.c"
_Static_assert(CAP==2,"packed stereo reader requires CAP=2");
enum { DSP_PACKED_WORDS=43 };
#if defined(A17_DSP_CAPTURE_REPLAY) || defined(A17_CAPTURE_TARGET)
#include "../a17/ring_layout.h"
#elif defined(WIDE_DSP_CAPTURE_REPLAY)
/* Offline replay of the two-window layout. The live probe and writer still
   use A15's window and must be adapted before this layout is linked. */
enum { DSP_CAPTURE_SLOTS=24 };
static inline unsigned slot_payload(unsigned slot){
 return slot==DSP_CAPTURE_SLOTS-1?0x3c10u:0x3750u+slot*(DSP_PACKED_WORDS+1);
}
static inline unsigned slot_ready(unsigned slot){return slot_payload(slot)+DSP_PACKED_WORDS;}
#else
enum { DSP_CAPTURE_SLOTS=4 };
static inline unsigned slot_payload(unsigned slot){return 0x3c10u+64*slot;}
static inline unsigned slot_ready(unsigned slot){return 0x3743u+slot;}
#endif
typedef struct {
 Engine *engine;
 void *ctx;
 int (*read24)(void*,unsigned,uint32_t*);
 int (*ack)(void*,unsigned);
 void (*lock)(void*);
 void (*unlock)(void*);
 unsigned slot,halt,blocks,discarded,overrun_seen;
#ifdef A17_CAPTURE_TARGET
 unsigned ring_full_sessions;
#endif
 int16_t pcm[64];
} Feed;
#ifdef AUDIO_PACE30
#include "../a17/pace30.h"
#endif
static int broken(Feed *f,enum Fault why){
 note_fault(&f->engine->ep.g.a.board,why);
 f->halt=1;return -1;
}
static int active_capture(Feed *f){
 Gate *g=&f->engine->ep.g;
 return !g->suspended&&f->engine->ep.owned&&!g->a.board.failed&&g->stopping!=3&&
 g->a.board.ctl.configured&&g->a.board.ctl.dev.rec;
}
#ifdef AUDIO_BURST_PROBE
static int compare_payload(Feed *f);
#ifdef AUDIO_STREAM_BURST
static int stream_payload(Feed *f);
#endif
#endif
#ifdef TARGET_4486
#define RSMP_RING_ADDR 0x2004bd20u
#define RSMP_RING_LEN  4096u
#define RSMP_TAP_ADDR  0x2004bd00u
#define RSMP_TAP_MAGIC 0x52534d50u
typedef struct {
 uint32_t magic;
 volatile uint32_t req;
 volatile uint32_t active;
 volatile uint32_t wr_idx;
 volatile uint32_t rd_idx;
 volatile uint32_t overruns;
 uint32_t cap_slot;
 uint32_t cap_armed;
} RsmpTap;
static inline void rsmp_push_stereo32(const int16_t *pcm64){
 RsmpTap *tap=(RsmpTap*)RSMP_TAP_ADDR;
 if(tap->magic!=RSMP_TAP_MAGIC||tap->req!=1u)return;
 uint32_t wr=tap->wr_idx,rd=tap->rd_idx;
 if((wr-rd)+32u>RSMP_RING_LEN){tap->overruns++;return;}
 int16_t *ring=(int16_t*)RSMP_RING_ADDR;
 uint32_t pos=wr&(RSMP_RING_LEN-1u);
 for(unsigned i=0;i<32;i++){
   int32_t m=((int32_t)pcm64[2u*i]+(int32_t)pcm64[2u*i+1u]+1)>>1;
   ring[pos]=(int16_t)m;
   pos=(pos+1u)&(RSMP_RING_LEN-1u);
 }
 __asm__ volatile("dmb":::"memory");
 tap->wr_idx=wr+32u;
}
#endif
int feed_bound(Feed *f,unsigned expected,int check_epoch){
 if(f->halt)return -1;
 Control *c=&f->engine->ep.g.a.board.ctl;
 f->lock(f->ctx);
 unsigned epoch=c->epoch[0];
 int wanted=active_capture(f)&&c->dev.q.ic<=N-32;
 f->unlock(f->ctx);
 if(check_epoch&&epoch!=expected)return broken(f,DSP_EPOCH);
 if(!wanted)return 0;
 if(f->slot>=DSP_CAPTURE_SLOTS)return broken(f,DSP_READY);
 unsigned flag=slot_ready(f->slot),base=slot_payload(f->slot);
 uint32_t v;
 if(!f->read24(f->ctx,flag,&v))return broken(f,DSP_READ);
 if(v>1)return broken(f,DSP_READY);
#ifdef AUDIO_SPLIT
 if(c->dev.q.partial&&!v)return broken(f,DSP_READY);
#endif
#ifdef AUDIO_PACE30
 c->dev.q.empty_hint=!v;
#endif
 if(!v)return 0;
#ifdef AUDIO_STREAM_BURST
 int fast=stream_payload(f);
 if(fast<0)return broken(f,DSP_READ);
#ifdef AUDIO_SPLIT
 if(fast==2)return 0;
#endif
 if(!fast){
#endif
 for(unsigned k=0;k<DSP_PACKED_WORDS-1;k+=2){
   uint32_t a,b;
   if(!f->read24(f->ctx,base+k,&a)||!f->read24(f->ctx,base+k+1,&b))return broken(f,DSP_READ);
   if((a|b)>0xffffff)return broken(f,DSP_PAYLOAD);
   unsigned i=k/2*3;
   f->pcm[i]=(int16_t)(a>>8);
   f->pcm[i+1]=(int16_t)(((a&255)<<8)|(b>>16));
   f->pcm[i+2]=(int16_t)(uint16_t)b;
 }
 if(!f->read24(f->ctx,base+DSP_PACKED_WORDS-1,&v))return broken(f,DSP_READ);
 if(v>0xffffff||(v&255))return broken(f,DSP_PAYLOAD);
 f->pcm[63]=(int16_t)(v>>8);
#ifdef AUDIO_BURST_PROBE
 if(!compare_payload(f))return broken(f,DSP_READ);
#endif
#ifdef AUDIO_STREAM_BURST
 }
#endif
 /* A full ring drops the new block. The DSP leaves each ready slot intact
    until its acknowledgement. The overrun flag stays set until producer idle. */
 if(!f->overrun_seen
#ifdef AUDIO_PACE30
    &&sample_overrun(f->blocks,c->dev.q.ic)
#endif
 ){
   if(!f->read24(f->ctx,0x3742u,&v))return broken(f,DSP_READ);
   if(v>1)return broken(f,DSP_READY);
   if(v){
     f->overrun_seen=1;
#ifdef A17_CAPTURE_TARGET
     f->ring_full_sessions++;
#endif
     note_fault(&f->engine->ep.g.a.board,DSP_RING_FULL);
   }
 }
 if(!f->ack(f->ctx,flag))return broken(f,DSP_ACK);
#ifdef TARGET_4486
 rsmp_push_stereo32(f->pcm);
#endif
 f->slot=(f->slot+1)%DSP_CAPTURE_SLOTS;
 f->lock(f->ctx);
 int valid=active_capture(f)&&epoch==c->epoch[0];
 int sent=valid&&record32(&c->dev,f->pcm);
 f->unlock(f->ctx);
 if(!sent){f->discarded++;return broken(f,valid?DSP_QUEUE:DSP_EPOCH);}
 f->blocks++;return 1;
}

int feed_block(Feed *f){return feed_bound(f,0,0);}
