/* Main-loop diagnostic. DWT is owned and initialized by the stock app. */
typedef struct {
 uint32_t blocks,minimum,maximum;
 uint64_t total;
 uint32_t clock_cycles,clock_ms,clock_start,clock_start_ms;
 uint32_t cr2;
 uint8_t mode,fault,clock_started;
#ifdef AUDIO_BURST_PROBE
 uint8_t burst;
#endif
} CaptureTiming;
enum { TIMING_PENDING,TIMING_STOCK,TIMING_SPI };
enum { TIMING_CLOCK_OFF=1,TIMING_CONFIG,TIMING_NOT_IDLE,TIMING_EXCHANGE,TIMING_FENCE };

static inline void record_capture_cycles(CaptureTiming *timing,uint32_t cycles){
 if(!timing->blocks||cycles<timing->minimum)timing->minimum=cycles;
 if(cycles>timing->maximum)timing->maximum=cycles;
 timing->total+=cycles;
 timing->blocks++;
}

static inline void calibrate_capture_clock(CaptureTiming *timing,uint32_t now,uint32_t cycles){
 uint32_t elapsed=now-timing->clock_start_ms;
 if(timing->clock_started&&elapsed<1000)return;
 if(timing->clock_started&&elapsed<=2000){
   timing->clock_cycles=cycles-timing->clock_start;
   timing->clock_ms=elapsed;
 }
 timing->clock_started=1;
 timing->clock_start=cycles;
 timing->clock_start_ms=now;
}
