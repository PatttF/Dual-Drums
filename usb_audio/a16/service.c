/* Only invoke from the serialized DSP service while its semaphore is held.
   No ARM hooks installed. No DSP routine may run inside a USB critical section. */
#include "feed.c"
#include "timing_capture.h"
enum { BOOT, WAIT_IDLE, PAUSED, STREAM, STOPPED };
#ifdef A17_CAPTURE_TARGET
#include "../a17/probe_windows.h"
#include "../a17/capture_platform.h"
#else
enum { DSP_PROBE_DONE=68 };
#endif
enum { RUN_ADDR=0x3749u, IDLE_ADDR=0x374au, SR_ADDR=0x374bu, GAIN_ADDR=0x374eu, SR_SA=1u<<17 };
typedef struct {
 Feed feed;
 unsigned epoch,late,last_service_ms,last_service_end_ms,max_service_gap_ms;
 unsigned gap_capture_ms,gap_stock_ms;
 uint8_t phase,waits,spi_mode,probe,timing_valid;
#ifdef A17_CAPTURE_TARGET
 uint8_t cycle_clock;
 uint32_t checkpoint_attempts,checkpoint_blocks,checkpoint_busy;
#endif
 int (*command)(void*,unsigned,unsigned);
 CaptureTiming timing;
} Worker;
/* Until streaming starts, epoch holds the last idle poll time.
   A fast main loop must not exhaust the retry count before one DSP block. */
static int poll_due(Worker *s,unsigned now){
 if(now==s->epoch)return 0;
 s->epoch=now;
 return 1;
}
#ifdef TARGET_4486
static unsigned service_time(void){return ((unsigned(*)(void))0x0801bd91u)();}
#else
static unsigned service_time(void){static unsigned simulated;return ++simulated;}
#endif
#ifdef A18_LOW_OVERHEAD
#include "../a17/stock_timer.h"
#endif
static int stop_producer(Worker *s){
 s->phase=WAIT_IDLE;s->waits=0;s->epoch=service_time();
 if(s->command(s->feed.ctx,RUN_ADDR,0))return 0;
 note_fault(&s->feed.engine->ep.g.a.board,DSP_COMMAND);
 s->phase=STOPPED;return -1;
}
static int service_capture_block(Worker *s){
#ifdef A18_LOW_OVERHEAD
 /* Sample one attempt in sixteen. The common path performs no timer
    reads or extra interrupt masking. Empty attempts add no sample. */
#ifdef AUDIO_SPLIT
 Audio *queue=&s->feed.engine->ep.g.a.board.ctl.dev.q;
 unsigned resume=queue->partial;
 if(!resume){s->cycle_clock++;queue->first_cycles=0;}
 if(s->cycle_clock&15u)
#else
 if(++s->cycle_clock&15u)
#endif
 return feed_bound(&s->feed,s->epoch,1);
 CaptureTick first=read_capture_tick();
 int sampled=feed_bound(&s->feed,s->epoch,1);
#ifdef AUDIO_SPLIT
 if(!resume&&queue->partial){
   queue->first_cycles=capture_tick_delta(first,read_capture_tick(),CAPTURE_SYSTICK_RELOAD+1u);
 }
#endif
 if(sampled==1){
   CaptureTick last=read_capture_tick();
   uint32_t period=CAPTURE_SYSTICK_RELOAD+1u;
   uint32_t elapsed=capture_tick_delta(first,last,period);
#ifdef AUDIO_SPLIT
   if(resume)elapsed=elapsed&&queue->first_cycles?elapsed+queue->first_cycles:0;
#endif
   if(elapsed){
     unsigned mask;
     __asm__ volatile("mrs %0, primask\n\tcpsid i":"=r"(mask)::"memory");
     s->timing.clock_cycles=period;
     s->timing.clock_ms=1;
     record_capture_cycles(&s->timing,elapsed);
     __asm__ volatile("msr primask, %0"::"r"(mask):"memory");
   }
 }
 return sampled;
#else
#ifdef TARGET_4486
 /* A MIDI status request can interrupt the main loop. Publish coherent
    timing updates without extending the critical section over SPI. */
 unsigned mask;
 volatile const uint32_t *cycles=(volatile const uint32_t*)0xe0001004u;
 CaptureTiming *timing=&s->timing;
#ifdef A17_CAPTURE_TARGET
 if(!s->cycle_clock)s->cycle_clock=capture_start_cycle_counter()?1:2;
 if(s->cycle_clock!=1)return feed_bound(&s->feed,s->epoch,1);
#endif
 uint32_t now=service_time();
 uint32_t start=*cycles;
 __asm__ volatile("mrs %0, primask\n\tcpsid i":"=r"(mask)::"memory");
 calibrate_capture_clock(timing,now,start);
 __asm__ volatile("msr primask, %0"::"r"(mask):"memory");
 start=*cycles;
#endif
 int result=feed_bound(&s->feed,s->epoch,1);
#ifdef TARGET_4486
 if(result==1){
   uint32_t elapsed=*cycles-start;
   __asm__ volatile("mrs %0, primask\n\tcpsid i":"=r"(mask)::"memory");
   record_capture_cycles(timing,elapsed);
   __asm__ volatile("msr primask, %0"::"r"(mask):"memory");
 }
#endif
 return result;
#endif
}
int service(Worker *s){
 Feed *f=&s->feed;
 if(s->phase==STOPPED)return -1;
 if(s->phase==BOOT)return stop_producer(s);
 if(s->phase==WAIT_IDLE){
   if(!poll_due(s,service_time()))return 0;
   uint32_t value;
   int valid=f->read24(f->ctx,IDLE_ADDR,&value)&&value<=1;
   if(!valid||++s->waits>16){
      note_fault(&f->engine->ep.g.a.board,valid?DSP_IDLE_TIMEOUT:DSP_IDLE);
      s->phase=STOPPED;return -1;
   }
   if(!value)return 0;
   if(!f->read24(f->ctx,SR_ADDR,&value)||value>0xffffff||(value&SR_SA)){
      note_fault(&f->engine->ep.g.a.board,DSP_ARITHMETIC_MODE);
      s->phase=STOPPED;return -1;
   }
#ifdef AUDIO_SPLIT
   f->engine->ep.g.a.board.ctl.dev.q.partial=0;
#endif
   s->phase=PAUSED;f->slot=f->halt=f->overrun_seen=0;
 }
 f->lock(f->ctx);
 unsigned epoch=f->engine->ep.g.a.board.ctl.epoch[0];
 int active=active_capture(f);
 f->unlock(f->ctx);
 if(s->phase==PAUSED){
#ifdef AUDIO_GUARDED29
   /* Let WAIT_IDLE finish first. Never rearm an unverified reader. */
   if(s->timing.burst>=2||s->timing.mode==TIMING_STOCK)return 0;
#endif
   if(!active)return 0;
   s->epoch=epoch;
#ifdef TARGET_4486
   (void)s->command(f->ctx,GAIN_ADDR,0);
#endif
   if(!s->command(f->ctx,RUN_ADDR,1)){note_fault(&f->engine->ep.g.a.board,DSP_COMMAND);stop_producer(s);return -1;}
   s->phase=STREAM;return 0;
 }
 if(!active||s->epoch!=epoch)return stop_producer(s);
 unsigned qic=f->engine->ep.g.a.board.ctl.dev.q.ic;
 int limit=qic<AUDIO_LOW_WATERMARK?6:(qic<AUDIO_PRIME_FRAMES-64?3:1);
 int done=0;
 while(done<limit){
   int result=service_capture_block(s);
   if(result<0){
     s->late++;
     if(s->timing.mode==TIMING_SPI&&s->timing.fault)s->phase=STOPPED;
     else stop_producer(s);
     return -1;
   }
   if(!result)break;
   done++;
#ifdef AUDIO_YIELD
   /* Return to the stock loop after one block when the queue is healthy.
      Retain the original two-block limit during startup and recovery. */
#ifdef AUDIO_YIELD32
   /* Avoid a second SPI block under the stock semaphore near steady state.
      Keep the two-block recovery path when more than 64 frames below prime. */
   if(f->engine->ep.g.a.board.ctl.dev.q.ic>=AUDIO_PRIME_FRAMES-64)break;
#else
   if(f->engine->ep.g.a.board.ctl.dev.q.ic>=AUDIO_LOW_WATERMARK)break;
#endif
#endif
 }
 return done;
}
/* The stock writer compares the requested word address with its cached
   auto-increment address. A stock read sends a new address command while
   leaving that cache untouched. Mark it invalid before a subsequent write. */
static inline void forget_dsp_write_address(volatile uint16_t *address_cache){
 *address_cache=UINT16_MAX;
}
#ifdef TARGET_4486
#include "target_spi.h"
/* The stock transfer functions have no reliable error status. These wrappers
   check address and alignment, not physical delivery. */
static int stock_read4486(void *ctx,unsigned address,uint32_t *v){
 (void)ctx;
#ifdef A17_CAPTURE_TARGET
 if(!dsp_read_address_allowed(address))return 0;
#else
 if(!((address>=0x3740u&&address<0x3b44u)||(address>=0x3c10u&&address<=0x3cebu)))return 0;
#endif
 typedef uint32_t (*Read)(unsigned,unsigned);
 *v=((Read)0x08029345u)(0,address)>>8;
 forget_dsp_write_address(DSP_WRITE_ADDRESS_4486);
 return 1;
}
static int stock_command(void *ctx,unsigned address,unsigned value){
 (void)ctx;
#ifdef A17_CAPTURE_TARGET
 if(address==RUN_ADDR||address==GAIN_ADDR){
   if(value>1)return 0;
 }else if(value||!wide_ready_address(address))return 0;
#else
 if(!((address==RUN_ADDR||address==GAIN_ADDR)&&value<=1)&&!(!value&&wide_ready_address(address)))return 0;
#endif
 typedef void (*Write)(unsigned,unsigned,unsigned);
 if(address==RUN_ADDR)value|=0x5a6cu;
 ((Write)0x080292f9u)(0,value<<8,address);
 return 1;
}
static int stock_ack(void *ctx,unsigned address){return stock_command(ctx,address,0);}
void attach_worker(Worker *s,Engine *e,void *context,void (*enter)(void*),void (*leave)(void*),
                   int (*read)(void*,unsigned,uint32_t*)){
 s->feed.engine=e;s->feed.ctx=context;s->feed.lock=enter;s->feed.unlock=leave;
 s->feed.read24=read;s->feed.ack=stock_ack;s->command=stock_command;
}
#endif
