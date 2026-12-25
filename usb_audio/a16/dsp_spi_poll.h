/* Offline STM32F7 SPI polling backend for the split DSP exchanges.
   The caller owns the DSP semaphore, SPI configuration and GPIO selection.
   On failure it must fence or recover the peripheral before releasing it. */
#include <stdint.h>

enum {
 DSP_SPI_RXNE=1u<<0, DSP_SPI_TXE=1u<<1, DSP_SPI_MODF=1u<<5,
 DSP_SPI_OVR=1u<<6, DSP_SPI_BSY=1u<<7, DSP_SPI_FRE=1u<<8,
 DSP_SPI_ERRORS=DSP_SPI_MODF|DSP_SPI_OVR|DSP_SPI_FRE
};
typedef enum {
 DSP_SPI_OK, DSP_SPI_TIMEOUT, DSP_SPI_FAULT, DSP_SPI_UNEXPECTED_RX
} DspSpiResult;

typedef struct {
 void *context;
 uint32_t (*status)(void*);
 uint8_t (*receive)(void*);
 void (*transmit)(void*,uint8_t);
 uint32_t (*cycles)(void*);
 uint32_t cycle_limit;
 unsigned poll_limit;
} DspSpiPoll;

static inline int dsp_spi_compatible(uint32_t cr1,uint32_t cr2){
 /* Enabled 8-bit, MSB-first, full duplex master, mode 3, divide by two.
    The receive threshold must be one byte, with DMA disabled. */
 const uint32_t prohibited=(1u<<15)|(1u<<13)|(1u<<10)|(1u<<7);
 return (cr1&127u)==0x47u&&!(cr1&prohibited)&&(cr2&0x1f03u)==0x1700u;
}

static inline DspSpiResult dsp_spi_exchange3(const DspSpiPoll *spi,
                                              const uint8_t output[3],uint8_t input[3]){
 uint32_t start=spi->cycles(spi->context);
 unsigned sent=0,received=0;
 for(unsigned poll=0;poll<spi->poll_limit;poll++){
#ifdef A18_LOW_OVERHEAD
   if(!(poll&7u)&&spi->cycles(spi->context)-start>=spi->cycle_limit)return DSP_SPI_TIMEOUT;
#else
   if(spi->cycles(spi->context)-start>=spi->cycle_limit)return DSP_SPI_TIMEOUT;
#endif
   uint32_t status=spi->status(spi->context);
   if(status&DSP_SPI_ERRORS)return DSP_SPI_FAULT;
   if(status&DSP_SPI_RXNE){
     if(received==sent)return DSP_SPI_UNEXPECTED_RX;
     input[received++]=spi->receive(spi->context);
     if(received==3)return DSP_SPI_OK;
   }
   if(sent<3&&(status&DSP_SPI_TXE))spi->transmit(spi->context,output[sent++]);
 }
 return DSP_SPI_TIMEOUT;
}

static inline DspSpiResult dsp_spi_fence(const DspSpiPoll *spi){
 uint32_t start=spi->cycles(spi->context);
 for(unsigned poll=0;poll<spi->poll_limit;poll++){
#ifdef A18_LOW_OVERHEAD
   if(!(poll&7u)&&spi->cycles(spi->context)-start>=spi->cycle_limit)return DSP_SPI_TIMEOUT;
#else
   if(spi->cycles(spi->context)-start>=spi->cycle_limit)return DSP_SPI_TIMEOUT;
#endif
   uint32_t status=spi->status(spi->context);
   if(status&DSP_SPI_ERRORS)return DSP_SPI_FAULT;
   if(!(status&DSP_SPI_BSY))return status&DSP_SPI_RXNE?DSP_SPI_UNEXPECTED_RX:DSP_SPI_OK;
 }
 return DSP_SPI_TIMEOUT;
}


#ifdef A20_FENCE_RECHECK
/* Completion can occur while the core is preempted. If the wait budget
   expired, sample SR again before deciding that the bus is still busy. */
static inline DspSpiResult dsp_spi_idle_result(uint32_t status){
 if(status&DSP_SPI_ERRORS)return DSP_SPI_FAULT;
 if(status&DSP_SPI_RXNE)return DSP_SPI_UNEXPECTED_RX;
 if(status&(DSP_SPI_BSY|0x1e00u))return DSP_SPI_TIMEOUT;
 return DSP_SPI_OK;
}

static inline DspSpiResult dsp_spi_fence_recheck(const DspSpiPoll *spi,uint8_t *recovered){
 uint32_t start=spi->cycles(spi->context);
 for(unsigned poll=0;poll<spi->poll_limit;poll++){
   DspSpiResult result=dsp_spi_idle_result(spi->status(spi->context));
   if(result!=DSP_SPI_TIMEOUT)return result;
   if(!(poll&7u)&&spi->cycles(spi->context)-start>=spi->cycle_limit)break;
 }
 DspSpiResult result=dsp_spi_idle_result(spi->status(spi->context));
 if(result==DSP_SPI_OK&&*recovered<UINT8_MAX)(*recovered)++;
 return result;
}
#endif
