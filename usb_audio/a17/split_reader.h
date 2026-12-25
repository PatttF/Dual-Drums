/* A27 cooperative reader. An addressed range is one complete bus transaction.
   A ready slot remains immutable until feed_bound acknowledges it. */
static int slice_read(const DspWire *w,unsigned slot,unsigned offset,unsigned count,uint8_t *out){
 if(slot>=DSP_CAPTURE_SLOTS||!count||offset>=43||count>43-offset)return 0;
 unsigned base=slot_payload(slot)+offset;
 if(!dsp_read_address_allowed(base)||!dsp_read_address_allowed(base+count-1)||
    base+count>slot_ready(slot)||!w->begin(w->context))return 0;
 uint8_t cmd[3]={0x80,base>>8,base},reply[3]={0x40,0,0},discard[3];
 int ok=w->exchange3(w->context,cmd,discard);
 for(unsigned i=0;ok&&i<count;i++)ok=w->exchange3(w->context,reply,out+3*i);
 *w->write_cache=UINT16_MAX;
 return w->end(w->context)&&ok;
}
/* -1 stop, 0 retry addressed, 1 complete, 2 yield without ACK. */
static int split_payload(const DspWire *w,Audio *q,unsigned slot,unsigned epoch,int16_t *pcm){
 uint8_t bytes[129];
 if(q->partial){
   unsigned saved=q->partial;
   q->partial=0;
   if(saved!=slot+1||q->partial_epoch!=epoch)return -1;
#ifdef TARGET_4486
   CaptureTick previous={q->resume_ms,q->resume_down};
   uint32_t period=CAPTURE_SYSTICK_RELOAD+1u;
   uint32_t gap=capture_tick_delta(previous,read_capture_tick(),period);
   if(!gap||gap>period*14u/100u)q->cooldown=64;
#endif
   if(!slice_read(w,slot,22,21,bytes+66))return -1;
   for(unsigned i=0;i<66;i++)bytes[i]=q->prefix[i];
   if(!decode_burst_pcm(bytes,pcm))return 0;
   q->split_blocks++;
   return 1;
 }
 if(q->cooldown||q->ic<AUDIO_LOW_WATERMARK){
   if(q->cooldown)q->cooldown--;
   if(!read_slot_burst(w,slot,bytes))return -1;
   return decode_burst_pcm(bytes,pcm);
 }
 if(!slice_read(w,slot,0,22,q->prefix))return -1;
#ifdef TARGET_4486
 CaptureTick tick=read_capture_tick();
 q->resume_down=tick.down;q->resume_ms=tick.ms;
#endif
 q->partial_epoch=epoch;
 q->partial=slot+1;
 return 2;
}
