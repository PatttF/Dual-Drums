/* Capture-only SPI2 path. The stock worker still owns the DSP semaphore.
   Stock startup, probe, DSP commands and acknowledgements keep their routes. */
#include "dsp_spi_mmio.h"
#include "dsp_wire_read.h"
#ifdef A19_SPI_DIAGNOSTIC
#include "../a17/spi_failure.h"
#endif

#define SPI2_4486 ((DspSpiRegisters*)0x40003800u)
#define DWT_CYCLES_4486 ((volatile const uint32_t*)0xe0001004u)
#define DSP_WRITE_ADDRESS_4486 ((volatile uint16_t*)0x20003d00u)
#define SPI_POLL_LIMIT_4486 4096u
#define SPI_CYCLE_LIMIT_4486 18000u
#define SPI_STOCK_GPIO(fn) (((void(*)(unsigned))(fn))(0))

typedef struct {
 DspSpiMmio mmio;
 DspSpiPoll poll;
 CaptureTiming *timing;
#ifdef A18_LOW_OVERHEAD
 uint32_t previous,elapsed,period;
#endif
} CaptureSpi;

static int spi_capture_begin(void *context){
 CaptureSpi *bus=context;
 uintptr_t interface=*(volatile const uintptr_t*)0x20000320u;
 if(interface<0x20000000u||interface>0x20044e50u||(interface&3u)||
    !*(volatile const uint8_t*)(interface+2)||
#ifdef A17_CAPTURE_TARGET
    !capture_spi2_idle()){
#else
    (bus->mmio.registers->sr&(DSP_SPI_ERRORS|DSP_SPI_BSY|DSP_SPI_RXNE|0x1e00u))){
#endif
   bus->timing->fault=TIMING_NOT_IDLE;
   return 0;
 }
 SPI_STOCK_GPIO(0x08029191u);
 SPI_STOCK_GPIO(0x080291b9u);
 return 1;
}

static int spi_capture_exchange(void *context,const uint8_t tx[3],uint8_t rx[3]){
 CaptureSpi *bus=context;
#ifdef A19_SPI_DIAGNOSTIC
 /* Keep both commands separate and preserve the stock chip select.
    Read SR and the byte data register directly inside the polling loop. */
 DspSpiRegisters *regs=bus->mmio.registers;
 volatile uint8_t *data=(volatile uint8_t*)&regs->dr;
#ifdef A21_PROGRESS_TIMEOUT
 unsigned stalled=0;
 uint32_t start=0,status=0;
#else
 uint32_t start=CAPTURE_SYSTICK_VALUE,status=0;
#endif
 unsigned sent=0,received=0;
 uint8_t fault=0;
 for(unsigned poll=0;poll<SPI_POLL_LIMIT_4486;poll++){
   status=regs->sr;
#ifdef AUDIO_YIELD
   /* Only classify errors on the slow path. Process ready bytes before
      bookkeeping. Do not keep clocking after an unexpected reply. */
   if((status&DSP_SPI_ERRORS)||((status&DSP_SPI_RXNE)&&sent==received)){
     fault=spi_status_fault(status,sent,received);
     break;
   }
   if((status&DSP_SPI_RXNE)||(sent<3&&(status&DSP_SPI_TXE))){
     if(status&DSP_SPI_RXNE){
       rx[received++]=*data;
       if(received==3)return 1;
     }
     if(sent<3&&(status&DSP_SPI_TXE))*data=tx[sent++];
     stalled=0;
     continue;
   }
   if(!stalled)start=CAPTURE_SYSTICK_VALUE;
   if(!(++stalled&7u)&&timer_forward(start,CAPTURE_SYSTICK_VALUE,bus->period)>=bus->poll.cycle_limit){
     fault=TIMING_SPI_DEADLINE;
     break;
   }
#else
   fault=spi_status_fault(status,sent,received);
   if(fault)break;
#ifdef A21_PROGRESS_TIMEOUT
   /* A preemption before the first byte is not evidence of a stalled bus.
      Only charge time while neither direction can make progress. */
   if((status&DSP_SPI_RXNE)||(sent<3&&(status&DSP_SPI_TXE))){
     stalled=0;
   }else{
     if(!stalled)start=CAPTURE_SYSTICK_VALUE;
     if((++stalled&7u)||timer_forward(start,CAPTURE_SYSTICK_VALUE,bus->period)<bus->poll.cycle_limit)
       continue;
#else
   if(!(poll&7u)&&timer_forward(start,CAPTURE_SYSTICK_VALUE,bus->period)>=bus->poll.cycle_limit){
#endif
     fault=TIMING_SPI_DEADLINE;
     break;
   }
   if(status&DSP_SPI_RXNE){
     rx[received++]=*data;
     if(received==3)return 1;
   }
   if(sent<3&&(status&DSP_SPI_TXE))*data=tx[sent++];
#endif
 }
 record_spi_failure(bus->timing,fault?fault:TIMING_SPI_POLL_LIMIT,
                    tx[0]==0x80?SPI_STAGE_ADDRESS:SPI_STAGE_REPLY,status,sent,received);
#else
 DspSpiResult result=dsp_spi_exchange3(&bus->poll,tx,rx);
 if(result==DSP_SPI_OK)return 1;
 bus->timing->fault=TIMING_EXCHANGE;
#endif
 return 0;
}

#ifdef A18_LOW_OVERHEAD
static uint32_t spi_capture_ticks(void *context){
 DspSpiMmio *mmio=context;
 CaptureSpi *bus=(CaptureSpi*)mmio;
 uint32_t now=CAPTURE_SYSTICK_VALUE;
 bus->elapsed+=timer_forward(bus->previous,now,bus->period);
 bus->previous=now;
 return bus->elapsed;
}
#endif

static int spi_capture_end(void *context){
 CaptureSpi *bus=context;
#ifdef A21_PROGRESS_TIMEOUT
 /* Test the same idle conditions before setting up the slow poller.
    Never retry a hardware error or discard an unexpected reply. */
 DspSpiResult fence=dsp_spi_idle_result(bus->mmio.registers->sr);
 if(fence!=DSP_SPI_OK){
   bus->previous=CAPTURE_SYSTICK_VALUE;
   bus->elapsed=0;
   bus->poll=dsp_mmio_poller(&bus->mmio,bus->period/8u,SPI_POLL_LIMIT_4486);
   bus->poll.cycles=spi_capture_ticks;
   if(fence==DSP_SPI_TIMEOUT)
     fence=dsp_spi_fence_recheck(&bus->poll,&bus->timing->clock_started);
 }
#elif defined(A20_FENCE_RECHECK)
 DspSpiResult fence=dsp_spi_fence_recheck(&bus->poll,&bus->timing->clock_started);
#else
 DspSpiResult fence=dsp_spi_fence(&bus->poll);
#endif
 int idle=fence==DSP_SPI_OK;
 if(!idle){
#ifdef A19_SPI_DIAGNOSTIC
   uint32_t failure_status=dsp_mmio_status(&bus->mmio);
#endif
   /* Give queued frames a bounded chance to finish, consuming outstanding
      replies before deselecting. Latch the error and stop capture traffic. */
#ifdef A18_LOW_OVERHEAD
   uint32_t start=spi_capture_ticks(&bus->mmio);
#else
   uint32_t start=*DWT_CYCLES_4486;
#endif
   for(unsigned i=0;i<SPI_POLL_LIMIT_4486;i++){
     uint32_t sr=dsp_mmio_status(&bus->mmio);
     if(sr&DSP_SPI_RXNE)(void)dsp_mmio_receive(&bus->mmio);
     else if(!(sr&DSP_SPI_BSY))break;
#ifdef A18_LOW_OVERHEAD
     if(spi_capture_ticks(&bus->mmio)-start>=bus->poll.cycle_limit)break;
#else
     if(*DWT_CYCLES_4486-start>=SPI_CYCLE_LIMIT_4486)break;
#endif
   }
#ifdef A19_SPI_DIAGNOSTIC
   uint8_t fault=spi_status_fault(failure_status,0,0);
   if(fence==DSP_SPI_UNEXPECTED_RX)fault=TIMING_SPI_UNEXPECTED;
   if(!fault)fault=fence==DSP_SPI_TIMEOUT?TIMING_SPI_FENCE_DEADLINE:TIMING_FENCE;
   record_spi_failure(bus->timing,fault,SPI_STAGE_FENCE,failure_status,0,0);
#else
   if(!bus->timing->fault)bus->timing->fault=TIMING_FENCE;
#endif
 }
 SPI_STOCK_GPIO(0x080291cbu);
 SPI_STOCK_GPIO(0x080291a3u);
 return idle;
}

static int spi_read4486(CaptureTiming *timing,unsigned address,uint32_t *value){
 DspSpiRegisters *regs=SPI2_4486;
#ifndef A17_CAPTURE_TARGET
 if(!dsp_spi_compatible(regs->cr1,regs->cr2)){
   timing->fault=TIMING_CONFIG;
   return 0;
 }
#endif
#ifdef A21_PROGRESS_TIMEOUT
 CaptureSpi bus;
 bus.mmio=(DspSpiMmio){regs,DWT_CYCLES_4486};
 bus.timing=timing;
 bus.period=CAPTURE_SYSTICK_RELOAD+1u;
 bus.poll.cycle_limit=bus.period/8u;
#else
 CaptureSpi bus={.mmio={regs,DWT_CYCLES_4486},.timing=timing};
 bus.poll=dsp_mmio_poller(&bus.mmio,SPI_CYCLE_LIMIT_4486,SPI_POLL_LIMIT_4486);
#ifdef A18_LOW_OVERHEAD
 bus.previous=CAPTURE_SYSTICK_VALUE;
 bus.period=CAPTURE_SYSTICK_RELOAD+1u;
 bus.poll.cycles=spi_capture_ticks;
 bus.poll.cycle_limit=bus.period/8u;
#endif
#endif
 DspWire wire={&bus,spi_capture_begin,spi_capture_exchange,spi_capture_end,DSP_WRITE_ADDRESS_4486};
 return dsp_read_packed_word(&wire,address,value);
}
