.syntax unified
.thumb
.cpu cortex-m7
.text
.thumb_func
entry:
 // Replace only the call to the stock identity handler.
 push {r0-r2,r4-r7,lr}
 cmp r0,#1
 bhi pass
 ldr r4,[r1]
 ldr r5,[r1,#4]
 cmp r5,#6
 bne pass
 ldrb r3,[r4]
 cmp r3,#240
 bne pass
 ldrb r3,[r4,#1]
 cmp r3,#125
 bne pass
 ldrb r3,[r4,#2]
 cmp r3,#67
 bne pass
 ldrb r3,[r4,#3]
 cmp r3,#65
 bne pass
 ldrb r3,[r4,#5]
 cmp r3,#247
 bne pass
 ldrb r5,[r4,#4]
 cmp r5,#77
 beq snapshot
 cmp r5,#80
 beq ping
pass:
 pop.w {r0-r2,r4-r7,lr}
 ldr r3,=0x0801ec55
 bx r3
ping:
 sub sp,#80
 adr r4,marker
 movs r7,#8
 b send
.align 2
marker:
 .byte 240,125,67,66,80,2,1,247
snapshot:
 sub sp,#80
 add r4,sp,#8
 ldr r3,=0x42437df0
 str r3,[r4]
 movs r3,#77
 strb r3,[r4,#4]
 movs r7,#6
 ldr r5,=0x20002b40
 ldr r0,[r5]
 bl put
 ldr r0,[r5,#4]
 bl put
 ldr r0,[r5,#8]
 bl put
 mrs r0,msp
 bl put
 mrs r0,psp
 bl put
 ldr r5,=0x2000081c
 ldr r0,[r5]
 bl put
 ldr r5,=0x20044e60
 movs r6,#7
region:
 movs r0,#0
 movs r2,#64
fingerprint:
 ldr r1,[r5],#4
 eor r0,r1,r0,ror #5
 subs r2,#1
 bne fingerprint
 bl put
 subs r6,#1
 bne region
 movs r0,#0
 strb r0,[r4,#5]
 movs r0,#66
 strb r0,[r4,#3]
 movs r0,#247
 strb r0,[r4,r7]
 adds r7,#1
send:
 str r4,[sp]
 str r7,[sp,#4]
 ldr r0,=0x200069f4
 ldr r0,[r0]
 ldr r6,[sp,#80]
 movs r1,#1
 lsls r1,r6
 mov r2,sp
 ldr r3,=0x08020c91
 blx r3
 add sp,#80
 pop {r0-r2,r4-r7,pc}
put:
 movs r3,#5
digits:
 and r1,r0,#127
 strb r1,[r4,r7]
 adds r7,#1
 lsrs r0,r0,#7
 subs r3,#1
 bne digits
 bx lr
.ltorg
