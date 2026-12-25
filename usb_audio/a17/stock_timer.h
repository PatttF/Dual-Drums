/* Read the stock 1 ms SysTick without clearing COUNTFLAG or changing it. */
typedef struct {uint32_t ms,down;} CaptureTick;

static inline uint32_t timer_forward(uint32_t before,uint32_t after,uint32_t period){
 return before>=after?before-after:period-(after-before);
}

static inline uint32_t capture_tick_delta(CaptureTick first,CaptureTick last,uint32_t period){
 unsigned ms=last.ms-first.ms;
 if(!period||first.down>=period||last.down>=period||ms>8)return 0;
 if(!ms&&last.down>first.down)return 0;
 return ms*period+first.down-last.down;
}

#ifdef TARGET_4486
#define CAPTURE_SYSTICK_RELOAD (*(volatile const uint32_t*)0xe000e014u)
#define CAPTURE_SYSTICK_VALUE (*(volatile const uint32_t*)0xe000e018u)
static CaptureTick read_capture_tick(void){
 /* An interrupt between the two millisecond reads invalidates that pair.
    A pending SysTick means VAL has reloaded before the stock tick advanced. */
 volatile const uint32_t *icsr=(volatile const uint32_t*)0xe000ed04u;
 for(unsigned retry=0;retry<3;retry++){
   uint32_t before=service_time(),down=CAPTURE_SYSTICK_VALUE;
   uint32_t pending=*icsr&(1u<<26);
   if(before==service_time()&&!pending)return (CaptureTick){before,down};
 }
 return (CaptureTick){0,UINT32_MAX};
}
#endif
