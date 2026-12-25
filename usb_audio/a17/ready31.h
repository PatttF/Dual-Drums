/* Keep the A26 wire order. Only enter the timeout loop on a missed
   readiness check. Never repeat a DR access after a wait or fault. */
#ifndef SHORT_STATUS
#define SHORT_STATUS() (regs->sr)
#define SHORT_SEND(v) (*data=(v))
#define SHORT_GET() (*data)
#endif
static __attribute__((noinline)) int wait31(CaptureSpi *bus,unsigned sr,
 unsigned flag,unsigned sent,unsigned received){
#ifndef SHORT_MODEL
 DspSpiRegisters *regs=bus->mmio.registers;
#endif
 uint32_t start=0;
 unsigned polls=0;
 uint8_t fault;
 for(;;){
   fault=spi_status_fault(sr,sent,received);
   if(fault)break;
   if(sr&flag)return 1;
   if(!polls)start=CAPTURE_SYSTICK_VALUE;
   if(++polls>=SPI_POLL_LIMIT_4486){fault=TIMING_SPI_POLL_LIMIT;break;}
   if(!(polls&7u)&&timer_forward(start,CAPTURE_SYSTICK_VALUE,bus->period)>=bus->poll.cycle_limit){
     fault=TIMING_SPI_DEADLINE;break;
   }
   sr=SHORT_STATUS();
 }
 record_spi_failure(bus->timing,fault,SPI_STAGE_REPLY,sr,sent,received);
 return 0;
}
static int short_exchange(void *ctx,const uint8_t tx[3],uint8_t rx[3]){
 if(tx[0]!=0x40)return spi_capture_exchange(ctx,tx,rx);
 CaptureSpi *bus=ctx;
#ifndef SHORT_MODEL
 DspSpiRegisters *regs=bus->mmio.registers;
 volatile uint8_t *data=(volatile uint8_t*)&regs->dr;
#endif
#define READY31(flag,s,r) do { \
 unsigned sr=SHORT_STATUS(); \
 unsigned mask=(flag)|DSP_SPI_ERRORS|((s)==(r)?DSP_SPI_RXNE:0); \
 if(__builtin_expect((sr&mask)!=(flag),0)&&!wait31(bus,sr,flag,s,r))return 0; \
} while(0)
 READY31(DSP_SPI_TXE,0,0);SHORT_SEND(tx[0]);
 READY31(DSP_SPI_TXE,1,0);SHORT_SEND(tx[1]);
 READY31(DSP_SPI_RXNE,2,0);rx[0]=SHORT_GET();
 READY31(DSP_SPI_TXE,2,1);SHORT_SEND(tx[2]);
 READY31(DSP_SPI_RXNE,3,1);rx[1]=SHORT_GET();
 READY31(DSP_SPI_RXNE,3,2);rx[2]=SHORT_GET();
#undef READY31
 return 1;
}
