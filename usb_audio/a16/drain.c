/* Nonblocking SET_INTERFACE shutdown. Single serialized interrupt owner.
   A platform fence must also rule out queued software callbacks. */
#include "irq.c"
enum { DEFER=3 };
typedef struct {
 AudioIRQ a;
 unsigned stopping,deadline,suspended,paused_at;
 int (*quiet)(void *context,uint8_t ep); /* 1 proven idle, 0 pending, -1 failure */
 int (*cancel)(void *context,uint8_t ep); /* idempotent: 1 retired, 0 pending, -1 error */
 void *context;
} Gate;
static int poison(Gate *g,enum Fault why){
 note_fault(&g->a.board,why);
 g->a.board.failed=1;
 return STALL;
}
/* Time is monotonically increasing milliseconds modulo 2^32.
   Return ACK only after all old audio transactions have been retired. */
int service_stop(Gate *g,unsigned now){
 Board *b=&g->a.board;
 if(!g->stopping||b->failed)return STALL;
 if(now-g->deadline<0x80000000u)return poison(g,USB_STOP_TIMEOUT);
 unsigned mask=g->stopping==3?1:6;
 if(g->cancel){
   for(unsigned i=0;i<3;i++)if(b->pending&mask&(1u<<i)){
     int done=g->cancel(g->context,i==0?130:i==1?2:131);
     if(done<0)return poison(g,USB_CANCEL);
     if(done==1)b->pending&=~(1u<<i);
   }
 }
 if(b->pending&mask)return DEFER;
 if(!g->quiet)return poison(g,USB_IDLE);
 for(unsigned i=0;i<3;i++)if(mask&(1u<<i)){
   int idle=g->quiet(g->context,i==0?130:i==1?2:131);
   if(idle<0)return poison(g,USB_IDLE);
   if(idle!=1)return DEFER;
 }
 stop_stream(&b->ctl,g->stopping);
 if(b->failed)return STALL;
 g->stopping=0;
 return ACK;
}
int gated_setup(Gate *g,const uint8_t q[8],uint8_t *reply,unsigned now){
 Board *b=&g->a.board;
 if((q[0]&31)!=1||q[4]<2)return FORWARD;
 if(b->failed||g->stopping)return STALL;
 if(q[0]==1&&q[1]==11&&!q[2]&&!q[3]&&q[4]==3&&
    !q[5]&&!q[6]&&!q[7]&&b->ctl.configured&&get_alt(&b->ctl.dev,q[4])==1){
   g->stopping=q[4];g->deadline=now+20;
   return service_stop(g,now);
 }
 return audio_setup(&g->a,q,reply);
}
/* Endpoint number from the synchronous class callback, direction from
   the callback selected. No transfer token is supplied by stock firmware.
   Requires exactly one direct completion per queued transfer, no deferred
   software delivery, and a verified fence before any reuse. */
int direct_irq(Gate *g,void *usb,int in,unsigned num){
 Board *b=&g->a.board;
 if(!in||num!=2)return NOT_AUDIO;
 if(usb!=b->usb||!b->ctl.configured)return NOT_AUDIO;
 if(b->failed)return FAULT;
 uint8_t ep=(uint8_t)(num|(in?128:0));
 unsigned bit=1u<<channel(ep);
 if(!(b->pending&bit)){g->a.stale++;return HANDLED;}
 b->pending&=~bit;
 if(g->stopping==(in&&num==2?3u:4u))return HANDLED;
 return prime(&g->a,ep);
}
/* Negative evidence only: active transfer, unserviced interrupts or a
   FIFO flush in progress prevent reuse. A clean read cannot prove idle. */
int hardware_busy(uint32_t ctl,uint32_t interrupts,uint32_t reset){
 return !!((ctl&0x80000000u)||interrupts||(reset&0x30u));
}
