/* Source-only platform checks. Capture calls run in thread mode with the
   stock DSP semaphore held. Never change SPI or DMA configuration. */
#include <stdint.h>

static inline int capture_spi_idle(uint32_t cr1,uint32_t cr2,uint32_t sr,
                                   uint32_t receive_dma,uint32_t send_dma){
 const uint32_t prohibited=(1u<<15)|(1u<<13)|(1u<<10)|(1u<<7);
 const uint32_t busy_or_dirty=(1u<<0)|(1u<<5)|(1u<<6)|(1u<<7)|(1u<<8)|0x1e00u;
 return (cr1&127u)==0x47u&&!(cr1&prohibited)&&(cr2&~3u)==0x1700u&&
        !(sr&busy_or_dirty)&&!((receive_dma|send_dma)&1u);
}

static inline int capture_cycle_counter_available(uint32_t control,uint32_t before,uint32_t after){
 return (control&1u)&&!(control&(1u<<25))&&before!=after;
}

#ifdef __ARM_ARCH_7EM__
#ifndef A18_LOW_OVERHEAD
static int capture_start_cycle_counter(void){
 volatile uint32_t *demcr=(volatile uint32_t*)0xe000edfcu;
 volatile uint32_t *control=(volatile uint32_t*)0xe0001000u;
 volatile const uint32_t *cycles=(volatile const uint32_t*)0xe0001004u;
 /* Enable trace access before touching DWT. Preserve debugger settings
    and the existing count. Roll back only changes made here on failure. */
 const uint32_t trace=1u<<24;
 unsigned mask;
 __asm__ volatile("mrs %0, primask\n\tcpsid i":"=r"(mask)::"memory");
 uint32_t original_demcr=*demcr;
 if(!(original_demcr&trace))*demcr=original_demcr|trace;
 __asm__ volatile("dsb sy\n\tisb sy":::"memory");
 uint32_t original_control=*control;
 if(!(original_control&((1u<<25)|1u)))*control=original_control|1u;
 uint32_t before=*cycles;
 __asm__ volatile("dsb sy\n\tisb sy":::"memory");
 int ready=capture_cycle_counter_available(*control,before,*cycles);
 if(!ready){
   if(!(original_control&((1u<<25)|1u)))*control=original_control;
   if(!(original_demcr&trace))*demcr=original_demcr;
 }
 __asm__ volatile("msr primask, %0"::"r"(mask):"memory");
 return ready;
}

#endif

/* Call before the first byte with exclusive DSP ownership established.
   Refuse capture if clock-gated instead of reading DMA registers then. */
static int capture_spi2_idle(void){
 const volatile uint32_t *rcc_ahb1enr=(const volatile uint32_t*)0x40023830u;
 if(!(*rcc_ahb1enr&(1u<<21)))return 0;
 const volatile uint32_t *spi=(const volatile uint32_t*)0x40003800u;
 const volatile uint32_t *rx=(const volatile uint32_t*)0x40026058u;
 const volatile uint32_t *tx=(const volatile uint32_t*)0x40026070u;
 return capture_spi_idle(spi[0],spi[1],spi[2],*rx,*tx);
}
#endif
