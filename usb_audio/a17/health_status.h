/* Read-only status. The DSP overflow latch counts runs with at least one
   observed loss. It deliberately does not estimate the number of blocks lost. */
static unsigned capture_health_status(const volatile State *s,uint8_t *p){
 p[0]=240;p[1]=125;p[2]=67;p[3]=66;p[4]=86;p[5]=1;
 p[6]=s?(s->w.phase&127):127;
#ifdef AUDIO_BURST_PROBE
 if(s)p[6]|=s->w.timing.burst<<4;
#endif
 p[7]=s?(s->w.probe&127):0;
 uint32_t metrics[]={
   s?s->w.feed.ring_full_sessions:0,
   s?s->w.checkpoint_attempts:0,
   s?s->w.checkpoint_blocks:0,
   s?s->w.checkpoint_busy:0,
   s?s->e.ep.g.a.board.ctl.dev.q.missing_frames:0
#ifdef AUDIO_PACE30
   ,s?s->e.ep.g.a.board.ctl.dev.q.deferred:0
#elif defined(AUDIO_SPLIT)
   ,s?s->e.ep.g.a.board.ctl.dev.q.split_blocks:0
#endif
 };
 unsigned n=8;
 for(unsigned i=0;i<sizeof metrics/sizeof *metrics;i++)
   for(unsigned j=0;j<5;j++){p[n++]=metrics[i]&127;metrics[i]>>=7;}
 p[n++]=247;
 return n;
}
