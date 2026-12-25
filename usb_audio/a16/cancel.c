/* Nonblocking STM32F745 OTG_HS cancellation candidate. No vector installed.
   Register service runs serialized with USB IRQ; never spin in the handler.
   The existing RX status interrupt remains the ONLY consumer of GRXSTSP. */
#include "ep0.c"
enum { RESETCTL=0x10,INTSTS=0x14,INTMASK=0x18,DEVICECTL=0x804,
       GLOBAL=128,REQ=512,RELEASE=1024,ACTIVE=8,DISABLED=2 };
#define ENABLE (1u<<31)
#define DISABLE (1u<<30)
#define SNAK (1u<<27)
typedef struct {
 EP0 ep;
 uint32_t (*rd)(void*,unsigned);
 void (*wr)(void*,unsigned,uint32_t);
 int (*drained)(void*,uint8_t);
 void *hw;
 unsigned owns,disable_sent;
} Engine;
static unsigned ctl(uint8_t ep){return (ep&128?0x900:0xb00)+32*(ep&15);}
static uint32_t reg(Engine *x,unsigned off){return x->rd(x->hw,off);}
static void write_reg(Engine *x,unsigned off,uint32_t v){x->wr(x->hw,off,v);}
static void release_out(Engine *x){
 if(!x->owns)return;
 write_reg(x,DEVICECTL,(reg(x,DEVICECTL)&~REQ)|RELEASE);
 x->owns=0;
}
static int cancel_hw(void *ctx,uint8_t ep){
 Engine *x=ctx;int i=channel(ep);
 if(i<0)return -1;
 unsigned addr=ctl(ep),bit=1u<<i;
 uint32_t c=reg(x,addr);
 if(c&ENABLE){
   if(x->disable_sent&bit)return 0;
   if(ep==2){
     if(!x->owns){
       uint32_t dev=reg(x,DEVICECTL);
       /* Do not take another driver's global NAK or change its IRQ mask. */
       if((dev&(ACTIVE|REQ))||((reg(x,INTSTS)|reg(x,INTMASK))&GLOBAL))return -1;
       x->owns=1;
       write_reg(x,DEVICECTL,(dev&~RELEASE)|REQ);
       return 0;
     }
     if(!(reg(x,INTSTS)&GLOBAL))return 0;
   }
   write_reg(x,addr,c|SNAK);
   c=reg(x,addr);
   if(c&ENABLE){
     x->disable_sent|=bit;
     write_reg(x,addr,c|DISABLE|SNAK);
   }
   return 0;
 }
 if(ep==2)release_out(x);
 return 1;
}
/* NAK-effective and TX-empty describe an IN endpoint's state. Neither
   is a transfer completion. Leave them to the stock controller path. */
static uint32_t pending_endpoint_interrupts(uint8_t ep,uint32_t flags){
 enum { IN_NAK_EFFECTIVE=1u<<6, IN_TX_EMPTY=1u<<7 };
 return ep&128 ? flags&~(IN_NAK_EFFECTIVE|IN_TX_EMPTY) : flags;
}
static int quiet_hw(void *ctx,uint8_t ep){
 Engine *x=ctx;int i=channel(ep);
 if(i<0||!x->drained)return -1;
 if(ep==2)release_out(x);
 unsigned addr=ctl(ep);
 if(reg(x,addr)&ENABLE)return 0;
 /* Only acknowledge the dedicated endpoint-disabled flag. Do not clear
    completion or receive status; those belong to the existing IRQ. */
 if(reg(x,addr+8)&DISABLED)write_reg(x,addr+8,DISABLED);
 if(hardware_busy(reg(x,addr),pending_endpoint_interrupts(ep,reg(x,addr+8)),reg(x,RESETCTL)))return 0;
 if(ep==2&&((reg(x,DEVICECTL)&ACTIVE)||(reg(x,INTSTS)&GLOBAL)))return 0;
 int done=x->drained(x->hw,ep);
 if(done==1)x->disable_sent&=~(1u<<i);
 return done;
}
void attach_cancel(Engine *x){
 Gate *g=&x->ep.g;
 g->context=x;g->quiet=quiet_hw;g->cancel=cancel_hw;
}
static int after(Engine *x,int result){
 if(x->ep.g.a.board.failed||!x->ep.g.stopping)release_out(x);
 return result;
}
int engine_poll(Engine *x,unsigned now){return after(x,ep0_poll(&x->ep,now));}
int engine_setup(Engine *x,void *usb,const uint8_t q[8],unsigned now){
 return after(x,ep0_class(&x->ep,usb,q,now));
}
int engine_irq(Engine *x,void *usb,int in,unsigned num){
 int result=ep0_completion(&x->ep,usb,in,num);
 if(!in&&num==2&&result==HANDLED&&x->owns&&
    !(x->ep.g.a.board.pending&2)&&!(reg(x,ctl(2))&ENABLE))release_out(x);
 return after(x,result);
}
void engine_retire(Engine *x){
 release_out(x);ep0_retire(&x->ep);
}
#ifdef TARGET_4486
static uint32_t otg_read(void *base,unsigned off){
 return *(volatile uint32_t*)((uintptr_t)base+off);
}
static void otg_write(void *base,unsigned off,uint32_t v){
 *(volatile uint32_t*)((uintptr_t)base+off)=v;
}
int bind_engine(Engine *x,void *usb,void *pcd,int (*fence)(void*,uint8_t)){
 if(!usb||!pcd||!fence)return 0;
 x->hw=(void*)0x40040000u;x->rd=otg_read;x->wr=otg_write;x->drained=fence;
 bind_control(&x->ep,usb,pcd);attach_cancel(x);return 1;
}
#endif
