/* Offline prototype for the channel-0 PCM reader. Retain the stock address
   and reply exchanges as separate transfers under the same selection. No
   live adapter is supplied here. Its end callback must fence or recover the
   peripheral before releasing the DSP semaphore, including after a timeout. */
#include <stdint.h>

typedef struct {
 void *context;
 int (*begin)(void *context);
 int (*exchange3)(void *context,const uint8_t tx[3],uint8_t rx[3]);
 int (*end)(void *context);
 volatile uint16_t *write_cache;
} DspWire;

static inline int dsp_read_address_allowed(unsigned address){
 return (address>=0x3740u&&address<0x3b44u)||(address>=0x3c10u&&address<=0x3cebu);
}

static inline int dsp_read_packed_word(const DspWire *wire,unsigned address,uint32_t *word){
 if(!dsp_read_address_allowed(address)||!wire->begin(wire->context))return 0;
 const uint8_t request[3]={0x80,(uint8_t)(address>>8),(uint8_t)address};
 const uint8_t reply[3]={0x40,0,0};
 uint8_t received[3];
 int ok=wire->exchange3(wire->context,request,received)&&
        wire->exchange3(wire->context,reply,received);
 /* The first command may have changed the stock auto-increment cursor,
    even if the reply failed. Invalidate before the next stock write. */
 *wire->write_cache=UINT16_MAX;
 if(!wire->end(wire->context)||!ok)return 0;
 *word=((uint32_t)received[0]<<16)|((uint32_t)received[1]<<8)|received[2];
 return 1;
}
