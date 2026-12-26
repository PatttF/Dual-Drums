/* USB Audio 1.0 extension for a two-interface MIDI configuration.
   Compile as one translation unit. No hardware registers or flash writes. */
#include "tracks_duplex.c"
#define LE(x) ((x)&255),((x)>>8)
#define IFACE(i,a,n,s) 9,4,i,a,n,1,s,0,0
#define AS(i,e,t,n) IFACE(i,0,0,2), IFACE(i,1,e,2), \
  7,36,1,t,1,1,0, 11,36,2,1,n,2,16,1,0x80,0xbb,0
#define CS_EP 7,37,1,0,0,0,0
static const uint8_t extension[]={
 8,11,2,2,1,0,0,0, IFACE(2,0,0,1), 9,36,1,0,1,30,0,1,3,
 12,36,2,1,LE(0x603),0,CAP,LE(CAP==2?3:0),0,0,
 9,36,3,2,LE(0x101),0,1,0,
 AS(3,1,2,CAP), 9,5,0x82,5,LE(98*CAP),1,0,0, CS_EP,
};
_Static_assert(sizeof extension==99,"descriptor size");
/* Extend a writable COPY. Reject unexpected layout or endpoint collisions. */
typedef struct {uint8_t in,out,fb;} Ports;
unsigned extend_config(uint8_t *d,unsigned len,unsigned capacity,Ports *ports){
 unsigned midi_in=0,midi_out=0;
 if(!ports||!d)return 0;
 if(len<9||len>65535-sizeof extension||capacity<len+sizeof extension||
    d[0]!=9||d[1]!=2||d[2]+256u*d[3]!=len||d[4]!=2)return 0;
 unsigned seen=0,ep=0;
 for(unsigned i=9;i<len;){
    unsigned n=d[i];
    if(n<2||n>len-i)return 0;
    if(d[i+1]==4){
       if(n!=9||seen>=2||d[i+2]!=seen||d[i+3]||d[i+5]!=1||
          d[i+6]!=(seen?3:1)||d[i+4]!=(seen?2:0))return 0;
       seen++;
    }else if(d[i+1]==5){
       if(n<7||seen!=2||(d[i+3]&3)!=2)return 0;
       unsigned addr=d[i+2],num=addr&15;
       if(!num||num>5||(addr&112))return 0;
       unsigned bit=addr&128?2:1;
       if(bit==2)midi_in=num;else midi_out=num;
       if(!bit||(ep&bit))return 0;
       ep|=bit;
    }
    i+=n;
 }
 if(seen!=2||ep!=3)return 0;
 unsigned a=1;
 while(a==midi_in||a==midi_out)a++;
 *ports=(Ports){128+a,0,0};
 unsigned start=len;
 for(unsigned i=0;i<sizeof extension;i++)d[len++]=extension[i];
 for(unsigned i=start;i<len;i+=d[i])if(d[i+1]==5){
    if(d[i+2]==130)d[i+2]=ports->in;
    else if(d[i+2]==2){d[i+2]=ports->out;d[i+8]=ports->fb;}
    else d[i+2]=ports->fb;
 }
 d[2]=len&255;d[3]=len>>8;d[4]=4;
 return len;
}
typedef struct {Audio q;Ports ports;volatile uint8_t tone_ms;unsigned rec; volatile uint32_t tone_check;} Device;
static void set_tone(Device *d,unsigned ms){
 d->tone_ms=(uint8_t)ms;
 d->tone_check=ms*0x01010101u;
}
static int tone_valid(const Device *d){
 unsigned n=d->tone_ms;
 return n<=250&&d->tone_check==n*0x01010101u;
}
/* Serialize with DMA and endpoint callbacks. Driver must flush stale packets. */
int set_alt(Device *d,unsigned iface,unsigned alt){
 if(alt>1)return 0;
 if(iface==3){
    if(!alt)set_tone(d,0);
    d->rec=alt;d->q.stamp=d->q.ic=d->q.ir=0;
#ifdef AUDIO_PACE30
    d->q.fade_in=0;
    for(int c=0;c<CAP;c++)d->q.last_sample[c]=0;
#endif
 }
 else return 0;
 return 1;
}
unsigned usb_in(Device *d,unsigned ep,uint8_t *buf,unsigned room){
 if(ep==d->ports.in&&d->rec){
    if(d->rec==1&&d->q.ic<AUDIO_PRIME_FRAMES)return 0;
    d->rec=2;
    return transmit(&d->q,buf,room);
 }
 return 0;
}
int record32(Device *d,const int16_t *src){
 if(!d->rec)return 0;
 if(capture(&d->q,src))return 1;
 set_alt(d,3,1);
 return 0;
}
int get_alt(const Device *d,unsigned iface){
 if(iface==3)return !!d->rec;

 return -1;
}
