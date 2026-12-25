/* Compile-only adapter for SPI2. It reads the existing register setup and
   uses byte accesses to DR. It does not change configuration or GPIO. */
#include <stddef.h>
#include "dsp_spi_poll.h"

typedef struct {
 volatile uint32_t cr1,cr2,sr,dr;
} DspSpiRegisters;

typedef struct {
 DspSpiRegisters *registers;
 volatile const uint32_t *cycle_counter;
} DspSpiMmio;

_Static_assert(offsetof(DspSpiRegisters,sr)==8&&offsetof(DspSpiRegisters,dr)==12,
               "STM32F7 SPI register offsets");

static inline uint32_t dsp_mmio_status(void *ctx){
 const DspSpiMmio *mmio=ctx;
 return mmio->registers->sr;
}
static inline uint8_t dsp_mmio_receive(void *ctx){
 const DspSpiMmio *mmio=ctx;
 return *(volatile uint8_t*)&mmio->registers->dr;
}
static inline void dsp_mmio_transmit(void *ctx,uint8_t byte){
 const DspSpiMmio *mmio=ctx;
 *(volatile uint8_t*)&mmio->registers->dr=byte;
}
static inline uint32_t dsp_mmio_cycles(void *ctx){
 const DspSpiMmio *mmio=ctx;
 return *mmio->cycle_counter;
}

static inline DspSpiPoll dsp_mmio_poller(DspSpiMmio *mmio,uint32_t cycles,unsigned polls){
 return (DspSpiPoll){.context=mmio,.status=dsp_mmio_status,.receive=dsp_mmio_receive,
                     .transmit=dsp_mmio_transmit,.cycles=dsp_mmio_cycles,
                     .cycle_limit=cycles,.poll_limit=polls};
}
