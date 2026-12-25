/* Prototype at the stock class Setup boundary. All calls serialized.
   ep0_begin must run on EVERY new SETUP, including device requests. */
#include "drain.c"
typedef struct {
 Gate g;
 int (*data)(void*,uint8_t*,uint16_t);
 int (*status)(void*);
 int (*halt)(void*,uint8_t);
 unsigned owned,reply_due;
 _Alignas(4) uint8_t response[4];
} EP0;
enum Action { STOCK, CLASS_OK, CLASS_BUSY, CLASS_ERROR };
/* Only accept a composite MIDI+audio descriptor generated for these ports.
   Check the active configuration, not a pointer to an inactive template. */
static int matches(const uint8_t *p,unsigned len){
 if(!p||len!=94+sizeof extension||p[0]!=9||p[1]!=2||p[4]!=4||
    p[2]+256u*p[3]!=len||p[5]!=1)return 0;
 unsigned flags=0;
 for(unsigned i=9;i<94;){
    unsigned n=p[i];
    if(n<2||n>94-i)return 0;
    if(p[i+1]==4){
      if(n!=9||p[i+3]||p[i+5]!=1)return 0;
      if(!flags&&p[i+2]==0&&p[i+4]==0&&p[i+6]==1)flags=1;
      else if(flags==1&&p[i+2]==1&&p[i+4]==2&&p[i+6]==3)flags=3;
      else return 0;
    }else if(p[i+1]==5){
      if(n<7||(flags&3)!=3||(p[i+3]&3)!=2)return 0;
      unsigned f=p[i+2]==1?4:p[i+2]==129?8:0;
      if(!f||(flags&f))return 0;
      flags|=f;
    }
    i+=n;
 }
 if(flags!=15)return 0;
 for(unsigned i=0;i<sizeof extension;i++)if(p[94+i]!=extension[i])return 0;
 return 1;
}
/* Invoke once after a cold bus reset with a fresh, bound Board. */
int ep0_claim(EP0 *e,const uint8_t *cfg,unsigned len){
 Board *b=&e->g.a.board;
 if(e->owned||b->ctl.configured||b->pending||b->failed||
    !e->data||!e->status||!e->halt||!e->g.quiet||!e->g.cancel||
    !b->open||!b->close||!b->flush||!b->send||!b->usb||
    !matches(cfg,len))return 0;
 if(!allocate_audio(b))return 0;
 e->owned=1;return 1;
}
void ep0_begin(EP0 *e){e->reply_due=0;}
static int reject(EP0 *e){
 Board *b=&e->g.a.board;
 int h=e->halt(b->usb,128); if(e->halt(b->usb,0)||h){note_fault(b,USB_CONTROL);b->failed=1;}
 return CLASS_ERROR;
}
int ep0_class(EP0 *e,void *usb,const uint8_t q[8],unsigned now){
 Board *b=&e->g.a.board;
 if(!e->owned||usb!=b->usb||(q[0]&31)!=1||q[4]<2)return STOCK;
 if(q[0]==129&&q[1]==0&&q[2]==0&&q[3]==0&&q[4]<=3&&!q[5]&&
    q[6]==2&&!q[7]&&b->ctl.configured){
    e->response[0]=e->response[1]=0;
    return e->data(usb,e->response,2)?reject(e):CLASS_OK;
 }
 if(q[1]==0)return reject(e);
 int rc=gated_setup(&e->g,q,e->response,now);
 if(rc==ACK)return CLASS_OK; /* stock automatically sends status */
 if(rc==SEND)return e->data(usb,e->response,1)?reject(e):CLASS_OK;
 if(rc==DEFER){e->reply_due=1;return CLASS_BUSY;}
 return reject(e);
}
int ep0_poll(EP0 *e,unsigned now){
 if(!e->owned||!e->g.stopping||e->g.a.board.failed)return STOCK;
 int rc=service_stop(&e->g,now);
 if(rc==DEFER)return CLASS_BUSY;
 if(!e->reply_due)return STOCK;
 e->reply_due=0;
 if(rc!=ACK||e->status(e->g.a.board.usb))return reject(e);
 return CLASS_OK;
}
int ep0_completion(EP0 *e,void *usb,int in,unsigned num){
 if(!e->owned)return NOT_AUDIO;
 return direct_irq(&e->g,usb,in,num);
}
#ifdef TARGET_4486
void bind_control(EP0 *e,void *usb,void *pcd){
 irq_bind(&e->g.a,usb,pcd);
 e->data=(int(*)(void*,uint8_t*,uint16_t))0x0803b7a9u;
 e->status=(int(*)(void*))0x0803b7d5u;
 e->halt=(int(*)(void*,uint8_t))0x080246e1u;
}
#endif
/* After physical bus reset and confirmed interrupt retirement only.
   Reconstruct a fresh EP0 object before configuring a new session. */
void ep0_retire(EP0 *e){
 e->owned=e->reply_due=e->g.stopping=0;
 e->g.a.board.ctl.configured=0;
 e->g.a.board.failed=1;
}
