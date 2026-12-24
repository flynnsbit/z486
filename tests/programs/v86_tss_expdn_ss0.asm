; v86_tss_expdn_ss0.asm - VM86 -> Ring-0 trap onto an expand-down TSS.SS0 stack
;
; Origin Systems' JEMM (Pacific Strike, Privateer, Wing Commander III/IV) runs
; DOS in Virtual-8086 mode with a 16-bit expand-down Ring-0 kernel stack in
; TSS.SS0 (Type=0x7, limit=0x0000, B=0, valid offsets 0x0001..0xFFFF, ESP0=0x1400).
; When VM86 executes INT 2Fh with IOPL=3 against a DPL=0 IDT gate, the CPU raises
; #GP(0x017A) and switches to TSS.SS0:ESP0 while EFLAGS.VM is still 1 in SYS_INFO.
; pseq_ss_tss must always evaluate TSS.SS0 as a protected-mode descriptor (never
; skip the expand-down check because VM==1), otherwise #GP immediately faults with
; #SS(SS0) -> #DF -> triple fault.

BITS 16
org 0

STATUS_PORT equ 0xE0
DATA_PORT   equ 0xE4

STATUS_PASS equ 0x01
STATUS_FAIL equ 0xFF

VEC_GP      equ 0x0D
VEC_INT2F   equ 0x2F

SEL_CODE0   equ 0x08
SEL_DATA0   equ 0x10
SEL_STACK0  equ 0x18
SEL_TSS     equ 0x20

STACK0_TOP  equ 0x1400

VM86_SEG    equ 0x1000
VM86_SP     equ 0xE100

start:
    cli
    cld

    mov ax, cs
    mov ds, ax

    lgdt [gdt_desc]
    lidt [idt_desc]

    mov eax, cr0
    or  eax, 1
    mov cr0, eax

    jmp SEL_CODE0:pm16_entry

pm16_entry:
    mov ax, SEL_DATA0
    mov ds, ax
    mov es, ax
    mov ax, SEL_STACK0
    mov ss, ax
    mov sp, STACK0_TOP

    mov ax, SEL_TSS
    ltr ax

    ; Enter VM86 with IOPL=3 (matches Origin JEMM EFLAGS=0x00023202).
    ; INT 2Fh targets a DPL=0 gate -> must raise #GP(0x017A) onto expand-down SS0.
    push dword VM86_SEG          ; GS
    push dword VM86_SEG          ; FS
    push dword VM86_SEG          ; DS
    push dword VM86_SEG          ; ES
    push dword VM86_SEG          ; SS
    push dword VM86_SP           ; ESP
    push dword 0x00023202        ; EFLAGS: VM=1, IOPL=3, IF=1
    push dword VM86_SEG          ; CS
    push dword vm86_entry        ; EIP
    iretd

vm86_entry:
    mov ax, cs
    mov ds, ax
    mov es, ax
    mov ss, ax
    mov sp, VM86_SP

vm86_int2f:
    int VEC_INT2F
vm86_after_int2f:
    ; Trigger a second #GP via HLT in VM86 to prove IRETD back to VM86 worked!
    hlt
    jmp $

gp_handler:
    mov bp, sp
    mov ax, SEL_DATA0
    mov ds, ax

    cmp byte [stage], 0
    jne stage1_check

    ; Stage 0: expect #GP(0x017A) from INT 2Fh
    cmp dword [ss:bp + 0x00], 0x017A
    jne fail_err0
    cmp dword [ss:bp + 0x04], vm86_int2f
    jne fail_eip0
    cmp dword [ss:bp + 0x08], VM86_SEG
    jne fail_cs0
    mov eax, [ss:bp + 0x0c]
    test eax, 0x00020000
    jz fail_efl0
    cmp dword [ss:bp + 0x10], VM86_SP
    jne fail_esp0
    cmp dword [ss:bp + 0x14], VM86_SEG
    jne fail_ss0

    ; Advance saved VM86 EIP past `CD 2F` and return to VM86 via IRETD!
    mov byte [stage], 1
    mov dword [ss:bp + 0x04], vm86_after_int2f
    add sp, 4                   ; pop error code
    iretd

stage1_check:
    ; Stage 1: expect #GP(0) from HLT at vm86_after_int2f
    cmp dword [ss:bp + 0x00], 0
    jne fail_err1
    cmp dword [ss:bp + 0x04], vm86_after_int2f
    jne fail_eip1

    mov al, STATUS_PASS
    mov dx, STATUS_PORT
    out dx, al
    hlt
    jmp $

int2f_handler:
    mov eax, 0x2F000001
    jmp fail

fail_err0:
    mov eax, [ss:bp + 0x00]
    or  eax, 0x01000000
    jmp fail
fail_eip0:
    mov eax, [ss:bp + 0x04]
    or  eax, 0x02000000
    jmp fail
fail_cs0:
    mov eax, 0x03000000
    jmp fail
fail_efl0:
    mov eax, 0x04000000
    jmp fail
fail_esp0:
    mov eax, 0x05000000
    jmp fail
fail_ss0:
    mov eax, 0x06000000
    jmp fail
fail_err1:
    mov eax, [ss:bp + 0x00]
    or  eax, 0x11000000
    jmp fail
fail_eip1:
    mov eax, [ss:bp + 0x04]
    or  eax, 0x12000000
    jmp fail

fail:
    mov dx, DATA_PORT
    out dx, eax
    mov al, STATUS_FAIL
    mov dx, STATUS_PORT
    out dx, al
    hlt
    jmp $

stage:
    db 0

align 8
gdt:
    dq 0x0000000000000000

    ; 0x08: Ring-0 USE16 code, base=0x10000, limit=0xffff
    dw 0xffff
    dw 0x0000
    db 0x01
    db 10011011b
    db 00000000b
    db 0x00

    ; 0x10: Ring-0 USE16 data, base=0x10000, limit=0xffff
    dw 0xffff
    dw 0x0000
    db 0x01
    db 10010011b
    db 00000000b
    db 0x00

    ; 0x18: Ring-0 USE16 EXPAND-DOWN stack, base=0x12000, limit=0x0000, B=0 (exact JEMM GDT[0x50]!)
    dw 0x0000
    dw 0x2000
    db 0x01
    db 10010111b                ; P=1, DPL=0, S=1, Type=0x7 (expand-down, writable, accessed)
    db 00000000b                ; G=0, B=0 -> valid offsets 0x0001..0xFFFF
    db 0x00

    ; 0x20: 32-bit TSS, base=0x10000+tss, limit=0x67
tss_desc:
    dw 0x0067
    dw tss
    db 0x01
    db 10001001b
    db 00000000b
    db 0x00
gdt_end:

gdt_desc:
    dw gdt_end - gdt - 1
    dd gdt + 0x00010000

align 8
idt:
    times VEC_GP dq 0

    ; #GP (0x0D): 386 interrupt gate, DPL=0
    dw gp_handler
    dw SEL_CODE0
    db 0
    db 10001110b
    dw 0

    times (VEC_INT2F - VEC_GP - 1) dq 0

    ; INT 2Fh (0x2F): 386 interrupt gate, DPL=0 (forces #GP(0x017A) from VM86 IOPL=3)
    dw int2f_handler
    dw SEL_CODE0
    db 0
    db 10001110b
    dw 0

    times (256 - VEC_INT2F - 1) dq 0
idt_end:

idt_desc:
    dw idt_end - idt - 1
    dd idt + 0x00010000

align 4
tss:
    dd 0                    ; +00 backlink
    dd STACK0_TOP           ; +04 ESP0 = 0x1400
    dd SEL_STACK0           ; +08 SS0  = 0x0018 (expand-down!)
    dd 0                    ; +0C ESP1
    dd 0                    ; +10 SS1
    dd 0                    ; +14 ESP2
    dd 0                    ; +18 SS2
    dd 0                    ; +1C CR3
    dd 0                    ; +20 EIP
    dd 0                    ; +24 EFLAGS
    dd 0                    ; +28 EAX
    dd 0                    ; +2C ECX
    dd 0                    ; +30 EDX
    dd 0                    ; +34 EBX
    dd 0                    ; +38 ESP
    dd 0                    ; +3C EBP
    dd 0                    ; +40 ESI
    dd 0                    ; +44 EDI
    dd 0                    ; +48 ES
    dd 0                    ; +4C CS
    dd 0                    ; +50 SS
    dd 0                    ; +54 DS
    dd 0                    ; +58 FS
    dd 0                    ; +5C GS
    dd 0                    ; +60 LDTR
    dw 0                    ; +64 debug trap
    dw 104                  ; +66 IOPB offset
