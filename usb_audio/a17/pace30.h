/* The stock worker always runs. Only skip optional checkpoints. A stale
   hint can defer at most one available block. Never rely on it for safety. */
static inline int defer_extra(Audio *q){
 unsigned frames=*(volatile unsigned *)&q->ic;
 unsigned empty=q->empty_hint;
 q->empty_hint=0;
 if(frames>N)return 0;
 if(frames>N-32||(empty&&frames>=AUDIO_LOW_WATERMARK)){
   q->deferred++;
   return 1;
 }
 return 0;
}
#ifdef AUDIO_YIELD32
/* Reuse the single-use deferral hint. The next stock worker is never
   skipped. defer_extra cancels the hint if USB drains the reserve. */
static inline void after_optional32(Audio *q){
 if(q->ic>=AUDIO_PRIME_FRAMES)q->empty_hint=1;
}
#endif
#ifdef AUDIO_PRIORITY33
/* Task C immediately precedes the stock DSP acquire. Defer this
   optional read only while USB has its reserve. No stock call is skipped. */
static inline int defer33(Audio *q,unsigned before_stock){
 if(defer_extra(q))return 1;
#ifdef AUDIO_RESERVE34
 /* Above prime leave A and B to stock tasks too. C retains A33's
    lower threshold. The regular stock worker can still collect audio. */
 unsigned frames=*(volatile unsigned *)&q->ic;
#ifdef AUDIO_MARGIN35
 /* A35 lets A and B read for another 16 frames above prime. */
 unsigned threshold=before_stock?AUDIO_LOW_WATERMARK:AUDIO_PRIME_FRAMES+16;
#else
 unsigned threshold=before_stock?AUDIO_LOW_WATERMARK:AUDIO_PRIME_FRAMES;
#endif
 if(frames<threshold||frames>N)return 0;
#else
 if(!before_stock)return 0;
 unsigned frames=*(volatile unsigned *)&q->ic;
 if(frames<AUDIO_LOW_WATERMARK||frames>N)return 0;
#endif
 q->deferred++;
 return 1;
}
#endif
static inline int sample_overrun(unsigned blocks,unsigned frames){
 /* The DSP latch persists to idle. Sample frequently during recovery. */
 return !(blocks&7u)||frames<AUDIO_LOW_WATERMARK;
}
