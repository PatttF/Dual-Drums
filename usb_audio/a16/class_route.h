/* Stock setup sends status automatically only for zero-length success.
   The outer setup handler must call ep0_begin for all requests. */
typedef int (*SetupFallback)(void *,const uint8_t *);
typedef int (*InFallback)(void *,uint8_t);
int route_setup(State *s,void *usb,const uint8_t *q,unsigned now,SetupFallback stock){
 if(!s||!s->advertised)return stock(usb,q);
 int rc=engine_setup(&s->e,usb,q,now);
 if(rc==STOCK)return stock(usb,q);
 return rc==CLASS_OK?0:rc==CLASS_BUSY?1:2;
}
int route_in(State *s,void *usb,uint8_t num,InFallback stock){
 if(!s||!s->advertised)return stock(usb,num);
 int rc=engine_irq(&s->e,usb,1,num);
 if(rc==NOT_AUDIO)return stock(usb,num);
 return rc==HANDLED?0:2;
}
typedef int (*FrameFallback)(void *);
typedef int (*DispatchFallback)(void *,uint8_t *);
typedef unsigned (*ReadTick)(void);
/* Every SETUP supersedes the previous control transfer, including requests
   handled entirely by the stock device or MIDI path. */
int route_dispatch(State *s,void *usb,uint8_t *q,DispatchFallback stock){
 if(s&&usb==s->e.ep.g.a.board.usb&&s->e.ep.owned)ep0_begin(&s->e.ep);
 return stock(usb,q);
}
/* The original callback owns the return code. Recheck ownership after it. */
int route_frame(State *s,void *usb,FrameFallback stock,ReadTick tick){
 int result=stock(usb);
 if(s&&s->e.ep.owned&&!s->e.ep.g.suspended&&s->e.ep.g.stopping&&
    usb==s->e.ep.g.a.board.usb&&!s->e.ep.g.a.board.failed)
   engine_poll(&s->e,tick());
 return result;
}
/* Pause the pending control deadline while the bus supplies no frames.
   The original callbacks still own the hardware suspend/resume sequence. */
int route_power(State *s,void *usb,unsigned suspend,FrameFallback stock,ReadTick tick){
 int rc=stock(usb);
 if(rc||!s||!s->e.ep.owned)return rc;
 Gate *g=&s->e.ep.g;
 Board *b=&g->a.board;
 if(usb!=b->usb||b->failed||g->suspended==suspend)return rc;
 if(suspend){
   g->paused_at=tick();
   if(b->ctl.dev.rec){
     b->ctl.epoch[0]++;
     set_alt(&b->ctl.dev,3,1);
   }
 }else if(g->stopping)g->deadline+=tick()-g->paused_at;
 g->suspended=suspend;
 return rc;
}
#ifdef TARGET_4486
static unsigned tick4486(void){
 return ((unsigned(*)(void))0x0801bd91u)();
}
int suspend4486(void *usb){
 return route_power(bound_state(),usb,1,(FrameFallback)0x0803814bu,tick4486);
}
int resume4486(void *usb){
 return route_power(bound_state(),usb,0,(FrameFallback)0x0803815bu,tick4486);
}
int class_frame4486(void *usb){
 return route_frame(bound_state(),usb,(FrameFallback)0x080228efu,tick4486);
}
/* Candidate wrap at dispatch entry caller, not at the stock callee. */
int setup_dispatch4486(void *usb,uint8_t *q){
 return route_dispatch(bound_state(),usb,q,(DispatchFallback)0x08037f55u);
}
int class_in4486(void *usb,uint8_t num){
 return route_in(bound_state(),usb,num,(InFallback)0x080228d7u);
}
int class_setup4486(void *usb,const uint8_t *q){
 State *s=bound_state();

 unsigned now=s?tick4486():0;
 return route_setup(s,usb,q,now,(SetupFallback)0x080228c1u);
}
#endif

/* Invalidate before stock reset can re-enter class handlers. No endpoint
   or FIFO writes here. Keep all transfer storage intact until fenced. */
int route_loss(State *s,void *usb,FrameFallback stock){
 if(s&&s->e.ep.owned&&s->e.ep.g.a.board.usb==usb){
   Board *b=&s->e.ep.g.a.board;
   b->ctl.epoch[0]++;
   set_alt(&b->ctl.dev,3,0);
   s->advertised=0;
   ep0_retire(&s->e.ep);
 }
 return stock(usb);
}
/* Only at a new cold controller initialization, with DSP worker serialized,
   USB callbacks excluded and a platform fence covering EP0 and audio IN.
   Never use a class reset alone as evidence of hardware quiescence. */
int cold_reclaim(State *s,void *usb,int (*drained)(void *)){
 if(!s||!usb||!drained||s->e.ep.owned||!s->e.ep.g.a.board.failed||
    s->e.ep.g.a.board.usb!=usb||s->w.feed.engine!=&s->e||
    s->w.phase!=PAUSED||s->e.owns||drained(usb)!=1)return 0;
 volatile unsigned char *p=(volatile unsigned char *)s;
 for(unsigned i=0;i<sizeof *s;i++)p[i]=0;
 return 1;
}
/* Before first configuration there is no audio traffic to drain.
   Keep the prepared FIFO and descriptor buffer, require a new getter call. */
int route_reset(State *s,void *usb,FrameFallback stock){
 if(s&&s->e.ep.owned){
   Board *b=&s->e.ep.g.a.board;
   if(usb==b->usb&&!b->failed&&!b->ctl.configured&&!b->pending&&
      !b->ctl.epoch[0]&&!s->e.ep.g.stopping&&!s->e.ep.g.suspended){
     s->advertised=0;
     ep0_begin(&s->e.ep);
     int rc=stock(usb);
     if(rc)ep0_retire(&s->e.ep);
     return rc;
   }
 }
 if(s&&s->e.ep.owned&&s->e.ep.g.a.board.usb==usb)note_fault(&s->e.ep.g.a.board,USB_RESET);
 return route_loss(s,usb,stock);
}
int route_init(State *s,void *usb,uint8_t cfg,InFallback stock){
 int rc=stock(usb,cfg);
 if(rc||!s||!s->advertised||!s->e.ep.owned||cfg!=1)return rc;
 Board *b=&s->e.ep.g.a.board;
 if(b->usb==usb&&!b->failed&&!b->pending&&!b->ctl.configured)
   configure(&b->ctl,1);
 return rc;
}
#ifdef TARGET_4486
int class_init4486(void *usb,uint8_t cfg){
 return route_init(bound_state(),usb,cfg,(InFallback)0x080228a9u);
}
int bus_reset4486(void *usb){
 return route_reset(bound_state(),usb,(FrameFallback)0x080380f9u);
}
int session_end4486(void *usb){
 State *s=bound_state();
 if(s&&s->e.ep.owned&&s->e.ep.g.a.board.usb==usb)note_fault(&s->e.ep.g.a.board,USB_SESSION_END);
 return route_loss(s,usb,(FrameFallback)0x0803818bu);
}
#endif
