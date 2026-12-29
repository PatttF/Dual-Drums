/* Compile-only integration. There is no SysEx packaging or live installer. */
#define TARGET_4486
#define A17_CAPTURE_TARGET
#define AUDIO_QUEUE_FRAMES 1152
#define AUDIO_PRIME_FRAMES 1056
#define AUDIO_LOW_WATERMARK 960
#define AUDIO_HIGH_WATERMARK 1104
#include "../a16/runtime.c"
#include "checkpoint_route.h"

/* Read the same object slot and +12-byte semaphore as the stock loop.
   Preserve the stock task's argument and return registers in each shim. */
#ifdef AUDIO_PRIORITY33
#define ARG33 unsigned before_stock
#define SET33(site) "movs r0, #" site "\n"
#else
#define ARG33 void
#define SET33(site) ""
#endif
__attribute__((used,noinline)) static void checkpoint4486(ARG33){
 unsigned exception,primask;
 __asm__ volatile("mrs %0, ipsr\n\tmrs %1, primask":"=r"(exception),"=r"(primask));
 if(exception||primask)return;
 State *s=bound_state();
 /* Yield SPI2 cleanly while Dual Engine bulk sample upload or Mode-1 loader is active. */
 if(*(volatile const uint8_t*)0x2004600eu||*(volatile const uint8_t*)0x20046012u)return;
 uintptr_t dsp=*(volatile const uintptr_t*)0x2000030cu;
 if(dsp<0x20000000u||dsp>0x20044e48u||(dsp&3u))return;
 /* Standalone resampler fast drain at task boundaries (works even with no USB host). */
 {
   int usb_streaming=s&&s->main_loaded&&s->w.feed.engine==&s->e&&
                     s->w.phase==STREAM&&active_capture(&s->w.feed);
   if(!usb_streaming){
     RsmpTap *tap=(RsmpTap*)RSMP_TAP_ADDR;
     if(tap->magic==RSMP_TAP_MAGIC&&tap->req==1u&&tap->cap_armed==1u){
       volatile uint8_t *sem=(volatile uint8_t*)(dsp+12u);
       uint8_t free=1u;
       if(sem[1]==1u&&__atomic_compare_exchange_n(sem,&free,0,0,__ATOMIC_ACQUIRE,__ATOMIC_RELAXED)){
         (void)rsmp_drain_standalone_fast(1u);
         __atomic_store_n(sem,1,__ATOMIC_RELEASE);
       }
     }
     if(!s||!s->main_loaded||s->w.feed.engine!=&s->e)return;
   }
 }
 if(!s||!s->main_loaded||s->w.feed.engine!=&s->e)return;
 Worker *worker=&s->w;
#ifdef AUDIO_PRIORITY33
 if(worker->phase!=STREAM||defer33(&s->e.ep.g.a.board.ctl.dev.q,before_stock))return;
#elif defined(AUDIO_PACE30)
 if(worker->phase!=STREAM||defer_extra(&s->e.ep.g.a.board.ctl.dev.q))return;
#endif
 unsigned before=service_time();
#ifdef AUDIO_CATCHUP
 CaptureTick start=read_capture_tick();
 for(unsigned attempt=0;attempt<2;attempt++){
#endif
 int result=capture_at_task_boundary(worker,(volatile uint8_t*)(dsp+12u),1);
 if(result==CAPTURE_CHECKPOINT_BUSY)worker->checkpoint_busy++;
 if(result>=-1)worker->checkpoint_attempts++;
 if(result==1)worker->checkpoint_blocks++;
#ifdef AUDIO_YIELD32
 if(result==1)after_optional32(&s->e.ep.g.a.board.ctl.dev.q);
#endif
 if(result>=0){
   measure_service_gap(worker,before,before);
   worker->last_service_end_ms=service_time();
   worker->timing_valid=1;
 }
#ifdef AUDIO_CATCHUP
 /* Reacquire the DSP semaphore for the retry. Never loop on busy or empty. */
 if(attempt||result!=1||worker->timing.burst!=1||worker->timing.fault||
    worker->feed.engine->ep.g.a.board.ctl.dev.q.ic>=AUDIO_PRIME_FRAMES-64)break;
 uint32_t period=CAPTURE_SYSTICK_RELOAD+1u;
 uint32_t elapsed=capture_tick_delta(start,read_capture_tick(),period);
 if(!elapsed||elapsed>period/2)break;
 before=service_time();
 }
#endif
}

#define CHECKPOINT_SHIM(name,stock,site) \
__attribute__((naked)) void name(void){ \
 __asm__ volatile( \
    "push {r4,lr}\nldr r4, =" stock "\nblx r4\n" \
    "push.w {r0-r3,r12,lr}\n" SET33(site) "bl checkpoint4486\n" \
    "pop.w {r0-r3,r12,lr}\npop {r4,pc}\n.ltorg\n"); \
}
CHECKPOINT_SHIM(checkpoint_task_a4486,"0x08020bb7","0")
CHECKPOINT_SHIM(checkpoint_task_b4486,"0x08020e95","0")
CHECKPOINT_SHIM(checkpoint_task_c4486,"0x0801f37d","1")
