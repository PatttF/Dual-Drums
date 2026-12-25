/* Build 4486 callback integration prototype. No vector writes.
   Serialized callbacks only. A close must synchronously quiesce interrupts
   and drain completions before the same endpoint is reused. */
#include "board.c"
typedef uint32_t (*Count)(void *,uint8_t);
typedef struct {
 Board board;
 Count rx_count;
 unsigned rejected,stale,failed_submit;
} AudioIRQ;
enum Route { NOT_AUDIO=0, HANDLED=1, FAULT=-1 };
static int prime(AudioIRQ *a,uint8_t ep){
 if(submit(&a->board,ep))return HANDLED;
 a->failed_submit++;
 return FAULT;
}
int audio_setup(AudioIRQ *a,const uint8_t q[8],uint8_t *reply){
 Board *b=&a->board;
 int prior=get_alt(&b->ctl.dev,q[4]);
 int rc=setup_audio(&b->ctl,q,reply);
 if(rc!=ACK||prior<0)return rc;
 if(b->failed)return STALL;
 if(!q[2]||prior==1)return rc;
 if(q[4]==3 ? prime(a,130)==FAULT :
     (prime(a,2)==FAULT||prime(a,131)==FAULT)){
    stop_stream(&b->ctl,q[4]);
    return STALL;
 }
 return ACK;
}
/* Stock class callback ABI supplies an endpoint number. Only consume
   completions belonging to this active configuration and device. */
static int completed(AudioIRQ *a,void *usb,uint8_t ep,uint32_t tag){
 Board *b=&a->board;
 int i=channel(ep);
 if(i<0||usb!=b->usb||!b->ctl.configured)return NOT_AUDIO;
 if(b->failed)return FAULT;
 if(!(b->pending&(1u<<i))||b->token[i]!=tag){
    a->stale++;return HANDLED;
 }
 unsigned n=0;
 if(ep==2){
   if(!a->rx_count){b->failed=1;return FAULT;}
   n=a->rx_count(usb,2);
 }
 if(!finish(b,ep,tag,n))a->rejected++;
 /* Re-arm even if a malformed host packet was rejected. Feedback is
    queued immediately, with the host controlling the poll interval. */
 return prime(a,ep);
}
int in_done(AudioIRQ *a,void *usb,unsigned num,uint32_t tag){
 if(num!=2&&num!=3)return NOT_AUDIO;
 return completed(a,usb,(uint8_t)(num|128),tag);
}
int out_done(AudioIRQ *a,void *usb,unsigned num,uint32_t tag){
 if(num!=2)return NOT_AUDIO;
 return completed(a,usb,2,tag);
}
#ifdef TARGET_4486
void irq_bind(AudioIRQ *a,void *usb,void *pcd){
 bind4486(&a->board,usb,pcd);
 a->rx_count=(Count)0x0802478du;
}
#endif
