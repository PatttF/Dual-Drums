/* Offline replay uses the same slot addresses as the DSP writer model.
   Both windows still require a live ownership check before writes. */
enum { DSP_CAPTURE_SLOTS=28 };
static inline unsigned slot_payload(unsigned slot){
 unsigned stride=DSP_PACKED_WORDS+1;
 if(slot<23)return 0x3750u+slot*stride;
 return 0x3c10u+(slot-23u)*stride;
}
static inline unsigned slot_ready(unsigned slot){
 return slot_payload(slot)+DSP_PACKED_WORDS;
}

static inline int wide_ready_address(unsigned address){
 unsigned stride=DSP_PACKED_WORDS+1;
 unsigned base=address<0x3c10u?0x3750u:0x3c10u;
 unsigned first=base+DSP_PACKED_WORDS;
 unsigned last=slot_ready(base==0x3750u?22u:DSP_CAPTURE_SLOTS-1u);
 return address>=first&&address<=last&&!((address-first)%stride);
}
