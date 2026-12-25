/* Build 4486 only. Offline integration candidate. No interrupt hooks installed.
   Driver calls must be serialized. Buffer ownership returns on completion. */
#include "stream_control.c"
typedef uint32_t (*Open)(void*,uint8_t,uint8_t,uint16_t);
typedef uint32_t (*Ep)(void*,uint8_t);
typedef uint32_t (*IO)(void*,uint8_t,uint8_t*,uint32_t);
typedef uint32_t (*TxFifo)(void*,uint8_t,uint16_t);
typedef struct {
 Control ctl;
 void *usb,*pcd;
 Open open;
 Ep close,flush;
 IO send,recv;
 TxFifo tx;
 uint32_t token[1],serial;
 unsigned pending,failed;
 uint32_t first_faults;
 _Alignas(4) uint8_t in[98*CAP];
} Board;
enum Fault {
 DSP_OVERRUN_BEFORE=1,DSP_OVERRUN_DURING,DSP_READ,DSP_READY,DSP_PAYLOAD,
 DSP_ACK,DSP_EPOCH,DSP_QUEUE,DSP_IDLE,DSP_COMMAND,DSP_IDLE_TIMEOUT,DSP_RING_FULL,DSP_ARITHMETIC_MODE,
 USB_OPEN=32,USB_CLOSE,USB_FLUSH,USB_FIFO,USB_SUBMIT,USB_EMPTY_PACKET,
 USB_STOP_TIMEOUT,USB_CANCEL,USB_IDLE,USB_RESET,USB_SESSION_END,USB_CONTROL
};
/* USB IRQ and DSP worker can both report. Preserve the first code overall
   and the first in each subsystem without a global interrupt mask. */
static void note_fault(Board *b,enum Fault fault){
 unsigned shift=(fault<32)?8:16;
 uint32_t previous=__atomic_load_n(&b->first_faults,__ATOMIC_RELAXED);
 for(;;){
   uint32_t update=previous;
   if(!(update&0xffu))update|=fault;
   if(!(update&(0xffu<<shift)))update|=(uint32_t)fault<<shift;
   if(update==previous||__atomic_compare_exchange_n(&b->first_faults,&previous,
      update,0,__ATOMIC_RELAXED,__ATOMIC_RELAXED))return;
 }
}
static int channel(uint8_t ep){return ep==130?0:-1;}
static int open_audio(void *ctx,uint8_t ep,unsigned size){
 Board *b=ctx;
 if(b->failed||channel(ep)<0)return 0;
 if(!b->open(b->usb,ep,1,size))return 1;
 note_fault(b,USB_OPEN);return 0;
}
static void close_audio(void *ctx,uint8_t ep){
 Board *b=ctx;int i=channel(ep);
 if(i<0){note_fault(b,USB_CLOSE);b->failed=1;return;}
 /* Never flush the shared receive FIFO while MIDI OUT is active. */
 if(b->close(b->usb,ep)){note_fault(b,USB_CLOSE);b->failed=1;}
 if((ep&128)&&b->flush(b->usb,ep)){note_fault(b,USB_FLUSH);b->failed=1;}
 b->pending&=~(1u<<i);
}
enum {RX_WORDS=512,EP0_WORDS=16,MIDI_WORDS=CAP==2?384:256,
      AUDIO_WORDS=CAP==2?64:208,FEEDBACK_WORDS=16};
_Static_assert(RX_WORDS+EP0_WORDS+MIDI_WORDS+AUDIO_WORDS+FEEDBACK_WORDS<=1024,"FIFO");
_Static_assert(AUDIO_WORDS*4>=98*CAP,"packet");
/* Call only during hardware init after RX and EP0, before any endpoint opens.
   Resize only TX2 after the stock FIFO setup. Never apply to storage mode. */
int allocate_audio(Board *b){
 if(b->ctl.configured||b->pending||b->failed||!b->pcd||!b->tx)return 0;
 if(b->tx(b->pcd,2,AUDIO_WORDS)){note_fault(b,USB_FIFO);b->failed=1;return 0;}
 b->ctl.context=b;b->ctl.open_iso=open_audio;b->ctl.drain_close=close_audio;
 b->ctl.dev.ports=(Ports){130,0,0};
 return 1;
}
int submit(Board *b,uint8_t ep){
 int i=channel(ep);
 if(i<0||b->failed||!b->ctl.configured||(b->pending&(1u<<i)))return 0;
 if(!get_alt(&b->ctl.dev,i==0?3:4))return 0;
 uint32_t t=b->ctl.epoch[i!=0];
 uint8_t *p=b->in;
 unsigned len=next_in(&b->ctl,ep,t,p,sizeof b->in);
 if(!len){note_fault(b,USB_EMPTY_PACKET);return 0;}
 b->token[i]=++b->serial;b->pending|=1u<<i;
 if(b->send(b->usb,ep,p,len)){
   note_fault(b,USB_SUBMIT);b->pending&=~(1u<<i);b->failed=1;return 0;
 }
 return 1;
}
/* Tag must be from submission, not fetched from the current transfer slot. */
int finish(Board *b,uint8_t ep,uint32_t tag,unsigned n){
 int i=channel(ep);
 if(i<0||b->failed||!(b->pending&(1u<<i))||b->token[i]!=tag)return 0;
 b->pending&=~(1u<<i);
 (void)n;return 1;
}
#ifdef TARGET_4486
/* Hypothesized ABI from disassembly. Link only after device-specific tests. */
void bind4486(Board *b,void *usb,void *pcd){
 b->usb=usb;b->pcd=pcd;
 b->open=(Open)0x08024669u;b->close=(Ep)0x080246a9u;
 b->flush=(Ep)0x080246c5u;b->send=(IO)0x08024755u;
 b->recv=(IO)0x08024771u;b->tx=(TxFifo)0x08038b05u;
}
#endif
