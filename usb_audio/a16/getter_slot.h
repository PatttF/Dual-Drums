/* Included after runtime types. No target RAM is claimed. The binding word
   is read-only in the ARM layout and must remain zero for offline builds. */
#ifdef TARGET_4486
const volatile uintptr_t state_binding=0;
#include "boot_region.h"
#define STOCK_GET ((GetConfig)0x080228f9u)
#define STOCK_REF ((const uint8_t*)0x08059a90u)
#else
static uintptr_t state_binding;
static State *bound_state(void){return (State*)state_binding;}
#define STOCK_GET get
#define STOCK_REF ref
#endif
uint8_t *full_speed_get(uint16_t *length){
 State *s=bound_state();
 if(!length)return 0;
 if(!s)return STOCK_GET(length);
 return capture_get(s,STOCK_GET,STOCK_REF,length);
}
_Static_assert(_Generic(&full_speed_get,GetConfig:1,default:0),"stock getter signature");
#undef STOCK_GET
#undef STOCK_REF
