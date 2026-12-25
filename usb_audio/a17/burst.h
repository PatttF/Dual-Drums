#if defined(AUDIO_STREAM_BURST) || defined(BURST_HOST_TEST)
/* Only commit complete stereo frames after the wire fence and pad check. */
static int decode_burst_pcm(const uint8_t bytes[129],int16_t pcm[64]){
 if(bytes[128])return 0;
 for(unsigned i=0;i<64;i++)
   pcm[i]=(int16_t)(((unsigned)bytes[2*i]<<8)|bytes[2*i+1]);
 return 1;
}
#endif
/* Candidate protocol. Caller owns the DSP semaphore and a published slot.
   Do not acknowledge or publish the scratch data after any failure. */
static int read_slot_burst(const DspWire *wire,unsigned slot,uint8_t scratch[129]){
 if(slot>=DSP_CAPTURE_SLOTS)return 0;
 unsigned base=slot_payload(slot);
 if(!dsp_read_address_allowed(base)||!dsp_read_address_allowed(base+43)||
    slot_ready(slot)!=base+43||!wire->begin(wire->context))return 0;
 const uint8_t address[3]={0x80,base>>8,base};

 uint8_t discard[3];
 int ok=wire->exchange3(wire->context,address,discard);
#ifdef AUDIO_DIRECT36
 if(ok)ok=direct36(wire->context,scratch);
#elif defined(AUDIO_FIFO28)
 if(ok)ok=fifo28(wire->context,scratch);
#else
 const uint8_t reply[3]={0x40,0,0};
 for(unsigned i=0;ok&&i<43;i++)
   ok=wire->exchange3(wire->context,reply,scratch+3*i);
#endif
 *wire->write_cache=UINT16_MAX;
 return wire->end(wire->context)&&ok;
}
