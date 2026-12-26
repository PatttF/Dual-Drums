#include <stdint.h>
#ifndef CAP
#define CAP 2
#endif
#ifndef AUDIO_QUEUE_FRAMES
#define AUDIO_QUEUE_FRAMES 224
#define AUDIO_PRIME_FRAMES 128
#define AUDIO_LOW_WATERMARK 96
#define AUDIO_HIGH_WATERMARK 176
#endif
_Static_assert(CAP==2 || CAP==8,"select stereo or eight stems");
enum {N=AUDIO_QUEUE_FRAMES, OUT=2, SCALE=16384};
_Static_assert(N>=64&&N<65536&&N%32==0,"queue requires whole PCM blocks and 16-bit counters");
_Static_assert(AUDIO_LOW_WATERMARK>=48&&AUDIO_LOW_WATERMARK<=AUDIO_PRIME_FRAMES&&
               AUDIO_PRIME_FRAMES<=AUDIO_HIGH_WATERMARK&&AUDIO_HIGH_WATERMARK<N,
               "invalid capture watermarks");
typedef struct {
    int16_t in[N][CAP];
    unsigned ir,ic,stamp;
#ifdef AUDIO_PACE30
    int16_t last_sample[CAP];
    uint16_t fade_in,pad30;
    unsigned empty_hint,deferred,reserved30[N/32-4];
#elif defined(AUDIO_SPLIT)
    /* Reuse exactly the 144 bytes reserved by the A24 lean queue. */
    unsigned partial,partial_epoch,split_blocks,first_cycles;
    unsigned resume_ms,resume_down,cooldown;
    uint8_t prefix[66],reserved[50];
#else
    unsigned hash[N/32];
#endif
    unsigned fault,missing_frames;
} Audio;
#ifndef AUDIO_LEAN
static uint32_t frame_hash(const Audio *a,unsigned block){
    uint32_t h=2166136261u^block;
    for(unsigned i=block*32;i<block*32+32;i++)
        for(unsigned c=0;c<CAP;c++)h=(h^(uint16_t)a->in[i][c])*16777619u;
    return h;
}
#endif
static int queue_ok(const Audio *a){
    return !a->fault&&a->ir<N&&a->ic<=N&&a->stamp==(a->ir|(a->ic<<16))&&
        !((a->ir+a->ic)&31);
}
int capture(Audio *a,const int16_t *src){
    if(!queue_ok(a)){a->fault=1;return 0;}
    unsigned block=((a->ir+a->ic)%N)/32;
    if(a->ic>N-32)return 0;
#ifdef AUDIO_LEAN
    /* queue_ok guarantees an aligned 32-frame write with no wrap.
       Keep the old hash storage reserved for layout compatibility. */
    for(unsigned i=0;i<32;i++)
        for(int c=0;c<CAP;c++)a->in[block*32+i][c]=*src++;
    a->ic+=32;
#else
    for(unsigned i=0;i<32;i++){
        unsigned k=(a->ir+a->ic++)%N;
        for(int c=0;c<CAP;c++)a->in[k][c]=*src++;
    }
    a->hash[block]=frame_hash(a,block);
#endif
    a->stamp=a->ir|(a->ic<<16);
    return 1;
}
unsigned transmit(Audio *a,uint8_t *p,unsigned space){
    if(!queue_ok(a)){a->fault=1;return 0;}
    unsigned n=48+(a->ic>AUDIO_HIGH_WATERMARK)-(a->ic<AUDIO_LOW_WATERMARK);
    unsigned available=a->ic<n?a->ic:n;
    if(available<n)n=48;
    if(space<n*2*CAP)return 0;
#ifndef AUDIO_LEAN
    for(unsigned k=0;k<available;k+=32-((a->ir+k)&31)){
        unsigned block=((a->ir+k)%N)/32;
        if(a->hash[block]!=frame_hash(a,block)){a->fault=1;return 0;}
    }
#endif
#ifdef AUDIO_PACE30
    if(a->fade_in){
        for(unsigned i=0;i<available;i++){
            unsigned gain=9u-a->fade_in;
            for(int c=0;c<CAP;c++){
                int16_t s=(int16_t)(((int32_t)a->in[a->ir][c]*(int32_t)gain)>>3);
                a->last_sample[c]=s;
                uint16_t v=(uint16_t)s; *p++=v; *p++=v>>8;
            }
            if(--a->fade_in==0){
                if(++a->ir==N)a->ir=0;
                for(unsigned j=i+1;j<available;j++){
                    for(int c=0;c<CAP;c++){
                        uint16_t v=(uint16_t)a->in[a->ir][c]; *p++=v; *p++=v>>8;
                    }
                    if(++a->ir==N)a->ir=0;
                }
                if(i+1<available){
                    unsigned prev=a->ir?a->ir-1:N-1;
                    for(int c=0;c<CAP;c++)a->last_sample[c]=a->in[prev][c];
                }
                break;
            }
            if(++a->ir==N)a->ir=0;
        }
    }else{
        for(unsigned i=0;i<available;i++){
            for(int c=0;c<CAP;c++){
                uint16_t v=(uint16_t)a->in[a->ir][c]; *p++=v; *p++=v>>8;
            }
            if(++a->ir==N)a->ir=0;
        }
        if(available){
            unsigned prev=a->ir?a->ir-1:N-1;
            for(int c=0;c<CAP;c++)a->last_sample[c]=a->in[prev][c];
        }
    }
    if(available<n){
        for(unsigned i=available;i<n;i++){
            for(int c=0;c<CAP;c++){
                int16_t v=a->last_sample[c];
                v=(int16_t)(v-(v>>4)-(v>0?1:(v<0?-1:0)));
                a->last_sample[c]=v;
                uint16_t u=(uint16_t)v; *p++=u; *p++=u>>8;
            }
        }
        a->fade_in=8;
    }
#else
    for(unsigned i=0;i<available;i++){
        for(int c=0;c<CAP;c++){
            uint16_t v=a->in[a->ir][c]; *p++=v; *p++=v>>8;
        }
#ifdef AUDIO_LEAN
        if(++a->ir==N)a->ir=0;
#else
        a->ir=(a->ir+1)%N;
#endif
    }
    for(unsigned i=available*2*CAP;i<n*2*CAP;i++)*p++=0;
#endif
    a->missing_frames+=n-available;
    a->ic-=available;a->stamp=a->ir|(a->ic<<16);
    return n*2*CAP;
}
