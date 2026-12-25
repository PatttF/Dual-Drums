/* A26: two outstanding bytes at most. Complete each 24-bit request
   before starting the next, preserving the DSP reply boundaries. */
#ifndef SHORT_STATUS
#define SHORT_STATUS() (regs->sr)
#define SHORT_SEND(v) (*data=(v))
#define SHORT_GET() (*data)
#endif
#ifdef AUDIO_DIRECT36
__attribute__((always_inline)) static inline int short_exchange(
#else
static int short_exchange(
#endif
void *ctx,const uint8_t tx[3],uint8_t rx[3]){
 if(tx[0]!=0x40)return spi_capture_exchange(ctx,tx,rx);
 CaptureSpi *bus=ctx;
#ifndef SHORT_MODEL
 DspSpiRegisters *regs=bus->mmio.registers;
 volatile uint8_t *data=(volatile uint8_t*)&regs->dr;
#endif
 unsigned sent=0,received=0;
 uint32_t sr=0;
 uint8_t fault=0;
#define WAIT_FOR(flag) do { \
 unsigned polls=0; uint32_t start=0; \
 for(;;){ \
   sr=SHORT_STATUS(); \
   if((sr&DSP_SPI_ERRORS)||((sr&DSP_SPI_RXNE)&&sent==received)){ \
     fault=spi_status_fault(sr,sent,received);goto failed; \
   } \
   if(sr&(flag))break; \
   if(!polls)start=CAPTURE_SYSTICK_VALUE; \
   if(++polls>=SPI_POLL_LIMIT_4486){fault=TIMING_SPI_POLL_LIMIT;goto failed;} \
   if(!(polls&7u)&&timer_forward(start,CAPTURE_SYSTICK_VALUE,bus->period)>=bus->poll.cycle_limit){ \
     fault=TIMING_SPI_DEADLINE;goto failed; \
   } \
 } \
}while(0)
#define PUT(i) do { WAIT_FOR(DSP_SPI_TXE); SHORT_SEND(tx[i]);sent++; }while(0)
#define GET(i) do { WAIT_FOR(DSP_SPI_RXNE);rx[i]=SHORT_GET();received++; }while(0)
 PUT(0);PUT(1);GET(0);PUT(2);GET(1);GET(2);
#undef PUT
#undef GET
#undef WAIT_FOR
 return 1;
failed:
 record_spi_failure(bus->timing,fault,SPI_STAGE_REPLY,sr,sent,received);
 return 0;
}

#ifdef AUDIO_DIRECT36
/* Both preflight and capture use this one fixed-size read. Inline the
   word exchange, retaining all six status checks and the final RX drain. */
static __attribute__((noinline)) int direct36(void *ctx,uint8_t out[129]){
 const uint8_t reply[3]={0x40,0,0};
 for(unsigned i=0;i<43;i++)
   if(!short_exchange(ctx,reply,out+3*i))return 0;
 return 1;
}
#endif
