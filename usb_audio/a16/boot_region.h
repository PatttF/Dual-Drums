/* Capture RAM sits above both application MSP entry points and below the
   stock reporting boundary. Leave the allocator and vectors unchanged. */
typedef struct { State state; volatile uint32_t end_a,end_b; } Region;
#ifdef A17_CAPTURE_TARGET
#define REGION_ADDR 0x2004e700u
#define REGION_MSP_LITERAL "0x2004e700"
#else
#define REGION_ADDR 0x2004f600u
#define REGION_MSP_LITERAL "0x2004f600"
#endif
#define REGION_END 0x2004fd48u
#define MIN_MSP 0x20045e58u
#define GUARD_A 0xc74138beu
#define GUARD_B 0x38bec741u
static int heap_bounds(const volatile uint32_t *h){
 return h[0]==0x20006a58u&&h[1]==0x20044e58u&&
        h[2]>=h[0]&&h[2]<=h[1]&&!(h[2]&3);
}
static int app_msp(uintptr_t sp){return sp>=MIN_MSP&&sp<=REGION_ADDR;}
/* Check for any unexpected writer during the constructors before claiming RAM. */
static uint32_t fingerprint_region(const Region *r){
 const volatile unsigned char *p=(const volatile unsigned char*)r;
 uint32_t v=2166136261u;
 for(unsigned i=0;i<sizeof *r;i++)v=(v^p[i])*16777619u;
 return v;
}
static int can_observe(const volatile uint32_t *h,uintptr_t sp){
 return heap_bounds(h)&&h[2]==h[0]&&app_msp(sp);
}
static int finish_region(Region *r,const volatile uint32_t *h,uintptr_t sp,uint32_t before){
 if(!r||!heap_bounds(h))return 0;
 if(!app_msp(sp)||fingerprint_region(r)!=before)return 0;
 volatile unsigned char *bytes=(volatile unsigned char*)r;
 for(unsigned k=0;k<sizeof *r;k++)bytes[k]=0;
 r->state.head_guard=0x4321a5b6u;r->end_a=GUARD_A;r->end_b=GUARD_B;
 return 1;
}
/* Hash stable pointer representations, excluding control slots populated
   later by allocate_audio. Never dereference the pointers under test. */
static uint32_t route_signature(const State *s){
 uint32_t h=2166136261u;
 #define MIX_PTR(x) do{const unsigned char *p=(const unsigned char*)&(x); \
 for(unsigned k=0;k<sizeof(x);k++)h=(h^p[k])*16777619u;}while(0)
 const Engine *e=&s->e;
 const Gate *g=&e->ep.g;
 const Board *b=&g->a.board;
 const Feed *f=&s->w.feed;
 MIX_PTR(e->rd);MIX_PTR(e->wr);MIX_PTR(e->drained);MIX_PTR(e->hw);
 MIX_PTR(e->ep.data);MIX_PTR(e->ep.status);MIX_PTR(e->ep.halt);
 MIX_PTR(g->context);MIX_PTR(g->quiet);MIX_PTR(g->cancel);MIX_PTR(g->a.rx_count);
 MIX_PTR(b->usb);MIX_PTR(b->pcd);MIX_PTR(b->open);MIX_PTR(b->close);
 MIX_PTR(b->flush);MIX_PTR(b->send);MIX_PTR(b->recv);MIX_PTR(b->tx);
 MIX_PTR(f->engine);MIX_PTR(f->ctx);MIX_PTR(f->lock);MIX_PTR(f->unlock);
 MIX_PTR(f->ack);MIX_PTR(f->read24);MIX_PTR(s->w.command);
 #undef MIX_PTR
 return h;
}
static State *checked_region(Region *r,const volatile uint32_t *h){
 if(!r||!heap_bounds(h)||r->state.head_guard!=0x4321a5b6u||r->end_a!=GUARD_A||r->end_b!=GUARD_B)return 0;
 State *s=&r->state;
 for(unsigned i=0;i<15;i++)if(s->barrier[i])return 0;
 if(s->w.feed.slot>=DSP_CAPTURE_SLOTS||s->w.phase>STOPPED||s->advertised>1||s->main_loaded>1)return 0;
 Board *b=&s->e.ep.g.a.board;
 if(!queue_ok(&b->ctl.dev.q)||!tone_valid(&b->ctl.dev)||b->ctl.dev.rec>2)return 0;
 if(s->e.ep.owned>1||s->e.ep.reply_due>1||b->pending>1||b->ctl.configured>1||
    s->e.ep.g.suspended>1||(s->e.ep.g.stopping&&s->e.ep.g.stopping!=3))return 0;
 if(s->e.ep.owned&&(b->ctl.dev.ports.in!=130||b->ctl.dev.ports.out||b->ctl.dev.ports.fb))return 0;
 if(s->e.ep.owned&&(b->ctl.context!=b||b->ctl.open_iso!=open_audio||b->ctl.drain_close!=close_audio))return 0;
 if(s->signatures[0]||s->signatures[1]){
   if(s->signatures[1]!=~s->signatures[0]||s->signatures[0]!=route_signature(s))return 0;
 }else if(s->w.feed.engine||s->e.ep.owned)return 0;
 return s;
}
enum { START_UNKNOWN,START_METADATA,START_SP,START_CHANGED,START_GUARD,START_LATCH,START_OK };
unsigned region_reason(uint32_t latch,int valid){
 if(latch==REGION_ADDR)return valid?START_OK:START_GUARD;
 return latch<=START_CHANGED?latch:START_LATCH;
}
/* Stamp only the exact standard USB device descriptor for build 4486.
   The descriptor lives in initialized RAM, separate from capture state. */
static __attribute__((unused)) int mark_usb_revision(volatile uint8_t *descriptor){
 static const uint8_t stock[18]={
   0x12,0x01,0x00,0x02,0xef,0x02,0x01,0x40,0x35,0x12,
   0x39,0x01,0x00,0x02,0x01,0x02,0x03,0x01
 };
 for(unsigned i=0;i<sizeof stock;i++)
   if(descriptor[i]!=stock[i])return 0;
#ifdef AUDIO_DIRECT36
 descriptor[12]=0x36;
#elif defined(AUDIO_MARGIN35)
 descriptor[12]=0x35;
#elif defined(AUDIO_RESERVE34)
 descriptor[12]=0x34;
#elif defined(AUDIO_PRIORITY33)
 descriptor[12]=0x33;
#elif defined(AUDIO_YIELD32)
 descriptor[12]=0x32;
#elif defined(AUDIO_READY31)
 descriptor[12]=0x31;
#elif defined(AUDIO_PACE30)
 descriptor[12]=0x30;
#elif defined(AUDIO_GUARDED29)
 descriptor[12]=0x29;
#elif defined(AUDIO_FIFO28)
 descriptor[12]=0x28;
#elif defined(AUDIO_SPLIT)
 descriptor[12]=0x27;
#elif defined(AUDIO_SHORT_REPLY)
 descriptor[12]=0x26;
#elif defined(AUDIO_YIELD)
 descriptor[12]=0x25;
#elif defined(AUDIO_LEAN)
 descriptor[12]=0x24;
#elif defined(AUDIO_CATCHUP)
 descriptor[12]=0x23;
#elif defined(AUDIO_STREAM_BURST)
 descriptor[12]=0x22;
#elif defined(A21_PROGRESS_TIMEOUT)
 descriptor[12]=0x21;
#elif defined(A20_FENCE_RECHECK)
 descriptor[12]=0x20;
#elif defined(A19_SPI_DIAGNOSTIC)
 descriptor[12]=0x19;
#elif defined(A18_LOW_OVERHEAD)
 descriptor[12]=0x18;
#elif defined(A17_CAPTURE_TARGET)
 descriptor[12]=0x17;
#else
 descriptor[12]=0x16;
#endif
 return 1;
}
#ifdef TARGET_4486
_Static_assert(sizeof(Region)==REGION_END-REGION_ADDR,"capture region changed");
_Static_assert(REGION_END<=0x2004fe00u,"capture overlaps stock reporting boundary");
#define HEAP4486 ((const volatile uint32_t*)0x20002b40u)
/* Combined layout extends stock zero fill by one word, ending at heap start. */
#define BOOT_LATCH ((volatile uint32_t*)0x20006a54u)
/* These entries cannot use a compiler prologue before changing the MSP.
   The reset shim replays the displaced literal load and call by setting LR
   to the exact stock return pointer. The scheduler has already loaded r0
   from the active vector table. Resume at the first stock CONTROL write. */
__attribute__((naked)) void reset_msp4486(void){
 __asm__ volatile(
    "ldr r0, = " REGION_MSP_LITERAL "\nmsr msp, r0\n"
    "ldr r0, =0x0805c011\nmov lr, r0\nldr r0, =0x0801bc79\nbx r0\n.ltorg\n");
}
__attribute__((naked)) void scheduler_msp4486(void){
 __asm__ volatile(
    "ldr r1, =0x20050000\ncmp r0, r1\nbne 1f\n"
    "ldr r0, = " REGION_MSP_LITERAL "\nb 2f\n"
    "1: ldr r1, =0x20006a54\nmovs r2, #0\nstr r2, [r1]\n"
    "2: msr msp, r0\nldr r0, =0x0801d9d7\nbx r0\n.ltorg\n");
}
static State *bound_state(void){
 if(state_binding!=REGION_ADDR||*BOOT_LATCH!=REGION_ADDR)return 0;
 return checked_region((Region*)REGION_ADDR,HEAP4486);
}
/* Stock startup calls the constructor iterator with [first,last).
   Preserve its arguments. RAM decompression has already completed. */
void boot4486(uintptr_t first,uintptr_t last){
 if(state_binding==REGION_ADDR)mark_usb_revision((volatile uint8_t*)0x20003690u);
 Region *r=(Region*)REGION_ADDR;
 uintptr_t sp;
 __asm__ volatile("mrs %0, msp":"=r"(sp));
 int initial_sp_ok=app_msp(sp);
 int observe=state_binding==REGION_ADDR&&*BOOT_LATCH==0&&can_observe(HEAP4486,sp);
 uint32_t before=observe?fingerprint_region(r):0;
 ((void(*)(uintptr_t,uintptr_t))0x0805b979u)(first,last);
 __asm__ volatile("mrs %0, msp":"=r"(sp));
 if(state_binding!=REGION_ADDR||*BOOT_LATCH!=0)return;
 if(!initial_sp_ok)*BOOT_LATCH=START_SP;
 else if(!observe||!heap_bounds(HEAP4486))*BOOT_LATCH=START_METADATA;
 else if(!app_msp(sp))*BOOT_LATCH=START_SP;
 else if(!finish_region(r,HEAP4486,sp,before))*BOOT_LATCH=START_CHANGED;
 else{
   __asm__ volatile("dmb sy":::"memory");
   *BOOT_LATCH=REGION_ADDR;
 }
}
#endif
