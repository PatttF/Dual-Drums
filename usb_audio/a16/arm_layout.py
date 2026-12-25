"""Relocate the subset of ARM ELF used by the capture extension."""
import struct as st

def require(v):
 if not v:raise ValueError('invalid layout, relocation or source')
def align(x,a=4):return (x+a-1)//a*a
def word(b,i):return st.unpack_from('<I',b,i)[0]
def link(obj,base):
 require(obj[:6]==b'\x7fELF\x01\x01' and st.unpack_from('<H',obj,18)[0]==40)
 h=word(obj,32);count,stridx=st.unpack_from('<HH',obj,48)
 sections=[st.unpack_from('<10I',obj,h+i*40) for i in range(count)]
 def raw(i):
  s=sections[i];return obj[s[4]:s[4]+s[5]]
 def name(i,j):return raw(i)[j:].split(b'\0')[0].decode()
 names=[name(stridx,s[0]) for s in sections]
 offsets={};data=bytearray()
 for i,s in enumerate(sections):
  if not s[2]&2 or not s[5] or names[i]=='.ARM.exidx':continue
  require(names[i] in ('.text','.rodata') and s[1]==1)
  data+=bytes(align(base+len(data),s[8])-base-len(data))
  offsets[i]=len(data);data+=raw(i)
 sym=names.index('.symtab');symbols=[];export={}
 for n,v,size,info,_,sec in st.iter_unpack('<IIIBBH',raw(sym)):
  target=base+offsets[sec]+v if sec in offsets else None
  symbols.append(target)
  if info>>4==1 and target is not None:export[name(sections[sym][6],n)]=target
 reloc=0
 for i,s in enumerate(sections):
  if s[1] not in (4,9) or s[7] not in offsets:continue
  require(s[1]==9 and s[6]==sym)
  for off,r in st.iter_unpack('<II',raw(i)):
   target=symbols[r>>8];kind=r&255;p=offsets[s[7]]+off
   require(target is not None and 0<=p<=len(data)-4)
   if kind==2:
    val=target+word(data,p);require(base<=val<base+len(data))
    st.pack_into('<I',data,p,val)
   else:
    require(kind in (10,30) and target&1)
    a,b=st.unpack_from('<HH',data,p)
    require(a==0xf7ff and b==(0xfffe if kind==10 else 0xbffe))
    delta=(target&~1)-(base+p+4)
    require(-0x400000<=delta<0x400000 and not delta%2)
    a=0xf000|((delta>>12)&0x7ff);b=(0xf800 if kind==10 else 0xb800)|((delta>>1)&2047)
    st.pack_into('<HH',data,p,a,b)
    signed=((a&1023)<<12)|((b&2047)<<1)
    if a&1024:signed-=1<<22
    require(base+p+4+signed==target-1)
   reloc+=1
 require('service' in export and 'candidate_descriptor' in export)
 return data,export,reloc
