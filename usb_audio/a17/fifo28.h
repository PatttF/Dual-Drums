/* One addressed payload, no DMA. Limit unread bytes even across preemption.
   The caller closes CS and invalidates the address cache on every exit. */
static int fifo28(void *ctx,uint8_t *out){
 CaptureSpi *bus=ctx;
#ifndef SHORT_MODEL
#define SHORT_STATUS() (regs->sr)
#define SHORT_GET() (*data)
#define SHORT_SEND(v) (*data=(v))
 DspSpiRegisters *regs=bus->mmio.registers;
 volatile uint8_t *data=(volatile uint8_t*)&regs->dr;
#endif
 unsigned sent=0,got=0,wait=0,phase=0;
 uint32_t start=0,sr;
 uint8_t fault;
 while(got<129){
   sr=SHORT_STATUS();
   if((sr&DSP_SPI_ERRORS)||((sr&DSP_SPI_RXNE)&&sent==got)){
     fault=spi_status_fault(sr,sent,got);goto fail;
   }
   if(sr&DSP_SPI_RXNE){out[got++]=SHORT_GET();wait=0;}
   if(sent<129&&sent-got<2&&(sr&DSP_SPI_TXE)){
     SHORT_SEND(phase?0:0x40);
     if(++phase==3)phase=0;
     sent++;wait=0;
   }else if(!(sr&DSP_SPI_RXNE)){
     if(!wait)start=CAPTURE_SYSTICK_VALUE;
     if(++wait>=SPI_POLL_LIMIT_4486){fault=TIMING_SPI_POLL_LIMIT;goto fail;}
     if(!(wait&7u)&&timer_forward(start,CAPTURE_SYSTICK_VALUE,bus->period)>=bus->poll.cycle_limit){
       fault=TIMING_SPI_DEADLINE;goto fail;
     }
   }
 }
 return 1;
fail:
 record_spi_failure(bus->timing,fault,SPI_STAGE_REPLY,sr,sent,got);
 return 0;
}
