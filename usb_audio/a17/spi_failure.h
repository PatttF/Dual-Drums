/* Error-only telemetry for the experimental polling path. */
enum {
 TIMING_SPI_DEADLINE=6,TIMING_SPI_POLL_LIMIT,TIMING_SPI_OVERRUN,
 TIMING_SPI_MODE_FAULT,TIMING_SPI_FRAME_ERROR,TIMING_SPI_UNEXPECTED,
 TIMING_SPI_FENCE_DEADLINE
};
enum { SPI_STAGE_ADDRESS=1,SPI_STAGE_REPLY,SPI_STAGE_FENCE };

#ifdef AUDIO_LEAN
__attribute__((always_inline))
#endif
static inline uint8_t spi_status_fault(uint32_t status,unsigned sent,unsigned received){
 if(status&DSP_SPI_OVR)return TIMING_SPI_OVERRUN;
 if(status&DSP_SPI_MODF)return TIMING_SPI_MODE_FAULT;
 if(status&DSP_SPI_FRE)return TIMING_SPI_FRAME_ERROR;
 if((status&DSP_SPI_RXNE)&&sent==received)return TIMING_SPI_UNEXPECTED;
 return 0;
}

static inline void record_spi_failure(CaptureTiming *timing,uint8_t fault,
                                     unsigned stage,uint32_t status,unsigned sent,unsigned received){
 if(timing->fault)return;
 /* A18 and later use SysTick's fixed scale; the DWT calibration
    scratch fields are free in this implementation. */
 timing->clock_start=status;
 timing->clock_start_ms=stage|(sent<<8)|(received<<16);
 timing->fault=fault;
}
