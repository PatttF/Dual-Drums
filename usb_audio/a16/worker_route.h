/* The stock main loop owns the DSP semaphore across this call. Do not
   acquire it recursively. Caller overwrites r0 immediately after return. */
typedef void (*DspLoad)(unsigned);
typedef void (*DspPass)(void);
/* Only replace the primary program transfer. Keep the original table
   intact for unbound starts, alternate loads and recovery. */
uintptr_t select_program(State *s,uintptr_t original,unsigned channel,uintptr_t staged){
 if(!s||channel!=0||original!=0x080101f0u||s->e.ep.g.a.board.failed||
    !staged||(staged&3))return original;
 return staged;
}
void route_load(State *s,unsigned selector,DspLoad stock){
 if(s){
   s->main_loaded=0;s->w.spi_mode=0;
   Feed *f=&s->w.feed;
   if(f->engine==&s->e&&f->lock&&f->unlock){
     f->lock(f->ctx);
     Control *ctl=&s->e.ep.g.a.board.ctl;
     if(ctl->dev.rec){
       ctl->epoch[0]++;
       set_alt(&ctl->dev,3,1);
     }
     f->unlock(f->ctx);
   }
 }
 stock(selector);
 if(!s)return;
 s->w.phase=BOOT;s->w.probe=0;s->w.timing_valid=0;
 s->w.feed.halt=s->w.feed.overrun_seen=0;
 s->w.feed.slot=0;
 s->w.waits=0;
 if(selector!=0)s->main_loaded=0;
}
/* Stock loader selects BR=0, CPOL=CPHA=1 and enables SPI after load.
   Never alter its clock or access the peripheral from a MIDI callback. */
int capture_bus_ready(State *s,uint32_t cr1){
 s->w.spi_mode=(uint8_t)(cr1&127u);
 return (cr1&127u)==0x47u;
}
/* Check 272 words twice over 68 passes. Zeroes are a necessary
   condition here, not proof of exclusive DSP memory ownership. */
static int probe_conflict(Worker *w){
 w->probe=127;
 w->phase=STOPPED;
 return 0;
}
int probe_capture(Worker *w){
 Feed *f=&w->feed;
 if(w->probe==DSP_PROBE_DONE)return 1;
 if(w->probe>DSP_PROBE_DONE)return 0;
 f->lock(f->ctx);
 int live=active_capture(f);
 unsigned epoch=f->engine->ep.g.a.board.ctl.epoch[0];
 f->unlock(f->ctx);
 if(!live||w->epoch!=epoch){w->probe=0;w->epoch=epoch;return 0;}
#ifdef A17_CAPTURE_TARGET
 if(!probe_wide_windows(f,w->probe))return probe_conflict(w);
#else
 unsigned addr=0x3740u+(w->probe%34)*8;
 for(unsigned i=0;i<8;i++){
   uint32_t v;
   if(!f->read24(f->ctx,addr+i,&v)||v)return probe_conflict(w);
 }
#endif
 if(w->probe==DSP_PROBE_DONE-1){
   uint32_t command, idle;
   if(!f->read24(f->ctx,RUN_ADDR,&command)||command||
      !f->read24(f->ctx,IDLE_ADDR,&idle)||idle)return probe_conflict(w);
 }
 f->lock(f->ctx);
 live=active_capture(f)&&epoch==f->engine->ep.g.a.board.ctl.epoch[0];
 w->probe=live?w->probe+1:0;
 f->unlock(f->ctx);
 return w->probe==DSP_PROBE_DONE;
}
static inline void measure_service_gap(Worker *w,unsigned entry,unsigned before_capture){
 if(w->timing_valid){
   unsigned gap=before_capture-w->last_service_ms;
   if(gap>w->max_service_gap_ms){
     w->max_service_gap_ms=gap;
     w->gap_capture_ms=w->last_service_end_ms-w->last_service_ms;
     w->gap_stock_ms=before_capture-entry;
   }
 }
 w->last_service_ms=before_capture;
}
#ifdef TARGET_4486
static int rsmp_drain_standalone_fast(unsigned max_blocks);
#endif
int route_worker(State *s,DspPass stock){
#ifdef TARGET_4486
 unsigned entry=s&&s->main_loaded&&s->w.phase==STREAM?service_time():0;
#endif
 stock();
 /* Yield SPI2 cleanly while Dual Engine bulk sample upload or Mode-1 loader is active. */
 if(*(volatile const uint8_t*)0x2004600eu||*(volatile const uint8_t*)0x20046012u)return 0;
#ifdef TARGET_4486
 {
   RsmpTap *tap=(RsmpTap*)RSMP_TAP_ADDR;
   int usb_streaming=s&&s->main_loaded&&s->w.feed.engine==&s->e&&
                     s->w.phase==STREAM&&active_capture(&s->w.feed);
   if(tap->magic==RSMP_TAP_MAGIC){
     if(usb_streaming){
       if(tap->cap_armed){
         forget_dsp_write_address(DSP_WRITE_ADDRESS_4486);
         (void)stock_command(0,GAIN_ADDR,0);
       }
       tap->cap_armed=0u;
       tap->active=(tap->req==1u)?1u:0u;
     }else if(tap->req==1u){
       if((*(volatile const uint32_t*)0x40003800u&127u)!=0x47u)return 0;
       if(!tap->cap_armed){
         if(s&&s->main_loaded&&s->w.feed.engine==&s->e){
           if(s->w.phase==STREAM){(void)stop_producer(&s->w);return 0;}
           if(s->w.phase==WAIT_IDLE){(void)service(&s->w);return 0;}
         }
         forget_dsp_write_address(DSP_WRITE_ADDRESS_4486);
         if(!stock_command(0,GAIN_ADDR,1))return 0;
         if(!stock_command(0,RUN_ADDR,1))return 0;
         tap->cap_armed=1u;
         tap->cap_slot=0u;
         tap->active=1u;
         return 0;
       }
       (void)rsmp_drain_standalone_fast(2u);
       return 0;
     }else if(tap->cap_armed){
       uint32_t idle=0;
       forget_dsp_write_address(DSP_WRITE_ADDRESS_4486);
       (void)stock_command(0,GAIN_ADDR,0);
       (void)stock_command(0,RUN_ADDR,0);
       if(!stock_read4486(0,IDLE_ADDR,&idle)||!idle)return 0;
       tap->cap_armed=0u;
       tap->active=0u;
       if(s&&s->w.probe<DSP_PROBE_DONE)s->w.probe=DSP_PROBE_DONE;
     }
   }
 }
#endif
 if(!s||!s->main_loaded||s->w.feed.engine!=&s->e)return 0;
 Worker *w=&s->w;
 if(!w->feed.lock||!w->feed.unlock||!w->feed.read24||
    !w->command||!w->feed.ack)return 0;
#ifdef TARGET_4486
 if(!capture_bus_ready(s,*(volatile const uint32_t*)0x40003800u)||!probe_capture(w)){
   w->timing_valid=0;return 0;
 }
 if(w->phase==STREAM&&active_capture(&w->feed)){
   measure_service_gap(w,entry,service_time());
   int result=service(w);
   w->last_service_end_ms=service_time();
   w->timing_valid=result>=0&&w->phase==STREAM;
   return result;
 }
 w->timing_valid=0;
#endif
 return service(w);
}
#ifdef TARGET_4486
/* Non-nesting. Mask only queue and epoch accesses. Never mask SPI I/O. */
static void usb_enter4486(void *ctx){
 unsigned mask;
 __asm__ volatile("mrs %0, primask\n\tcpsid i":"=r"(mask)::"memory");
 ((State*)ctx)->saved_mask=(uint8_t)mask;
}
static void usb_leave4486(void *ctx){
 unsigned mask=((State*)ctx)->saved_mask;
 __asm__ volatile("msr primask, %0"::"r"(mask):"memory");
}
void transfer4486(uintptr_t original,unsigned channel){
 State *s=bound_state();
 /* Our DSP_TABLE[0] already points to CAPTURE_SLOT (Warps/Stock-S1 + LXR + Perf FX + USB Audio). */
 ((void(*)(uintptr_t,unsigned))0x08029201u)(original,channel);
 if(s&&s==bound_state()&&channel==0u)
   s->main_loaded=(original==CAPTURE_SLOT&&!s->e.ep.g.a.board.failed);
}
void loader4486(unsigned selector){
 route_load(bound_state(),selector,(DspLoad)0x08029261u);
}
void worker4486(void){
 (void)route_worker(bound_state(),(DspPass)0x08021393u);
}
#endif
