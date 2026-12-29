; pop_esp16_b2b.asm - Regression test for back-to-back POP [ESP+disp] under 16-bit stack (s32 == 0)
;
; Reproduces the Flash-Tek X-32VM #PF handler exit sequence used by
; Beneath a Steel Sky, Comanche 3, Ishar 3, Noctropolis, Pirates! Gold:
;   67 66 8F 44 24 08   a32 pop dword [esp+8]
;   67 66 8F 44 24 08   a32 pop dword [esp+8]
;   66 9D               popfd
;   66 CB               retfd
;
; With 16-bit stack (SS.B == 0 / real mode), POP [ESP+disp] uses ADDR_STACK for
; the primary pop while also computing an EA referencing ESP. The pipeline must
; stall on in-flight ESP-modifying ops in E/M (ex_esp_no_fwd / m_esp_no_fwd)
; because calc_uop_addr_fn does not forward e_sp_delta/m_sp_delta when s32==0.

BITS 16
org 0

STATUS_PORT equ 0xE0
DATA_PORT   equ 0xE4
STATUS_PASS equ 0x01
STATUS_FAIL equ 0xFF

start:
    cli
    cld
    xor ax, ax
    mov ds, ax
    mov es, ax
    mov ss, ax

    ; ---- Case 1: Back-to-back `a32 pop dword [esp+8]` (exact X-32VM sequence) ----
    mov esp, 0x00008000
    mov dword [0x8000], 0x11111111
    mov dword [0x8004], 0x22222222
    mov dword [0x8008], 0x33333333
    mov dword [0x800C], 0xAAAAAAAA
    mov dword [0x8010], 0xBBBBBBBB

    a32 pop dword [esp+8]   ; pops 0x11111111 (ESP -> 0x8004), stores to [0x800C]
    a32 pop dword [esp+8]   ; pops 0x22222222 (ESP -> 0x8008), stores to [0x8010]

    cmp esp, 0x00008008
    jne fail_c1_esp
    cmp dword [0x800C], 0x11111111
    jne fail_c1_slot1
    cmp dword [0x8010], 0x22222222
    jne fail_c1_slot2

    ; ---- Case 2: PUSH immediately followed by `a32 pop dword [esp+8]` ----
    mov esp, 0x00008108
    mov dword [0x810C], 0xCCCCCCCC
    mov dword [0x8110], 0xDDDDDDDD

    push dword 0x44444444   ; ESP -> 0x8104
    a32 pop dword [esp+8]   ; pops 0x44444444 (ESP -> 0x8108), stores to [0x8110]

    cmp esp, 0x00008108
    jne fail_c2_esp
    cmp dword [0x8110], 0x44444444
    jne fail_c2_slot

    ; ---- Case 3: POP reg immediately followed by `a32 pop dword [esp+8]` ----
    mov esp, 0x00008200
    mov dword [0x8200], 0x55555555
    mov dword [0x8204], 0x66666666
    mov dword [0x820C], 0xEEEEEEEE
    mov dword [0x8210], 0xFFFFFFFF

    pop eax                 ; pops 0x55555555 (ESP -> 0x8204)
    a32 pop dword [esp+8]   ; pops 0x66666666 (ESP -> 0x8208), stores to [0x8210]

    cmp eax, 0x55555555
    jne fail_c3_eax
    cmp esp, 0x00008208
    jne fail_c3_esp
    cmp dword [0x8210], 0x66666666
    jne fail_c3_slot

    ; ---- Case 4: Back-to-back 16-bit `a32 pop word [esp+4]` ----
    mov esp, 0x00008300
    mov word [0x8300], 0x1234
    mov word [0x8302], 0x5678
    mov word [0x8306], 0xAAAA
    mov word [0x8308], 0xBBBB

    a32 pop word [esp+4]    ; pops 0x1234 (ESP -> 0x8302), stores to [0x8306]
    a32 pop word [esp+4]    ; pops 0x5678 (ESP -> 0x8304), stores to [0x8308]

    cmp esp, 0x00008304
    jne fail_c4_esp
    cmp word [0x8306], 0x1234
    jne fail_c4_slot1
    cmp word [0x8308], 0x5678
    jne fail_c4_slot2

    ; ---- Case 5: 1-instruction gap (M-stage hazard) between two `a32 pop dword [esp+8]` ----
    mov esp, 0x00008400
    mov dword [0x8400], 0x77777777
    mov dword [0x8404], 0x88888888
    mov dword [0x840C], 0xAAAAAAAA
    mov dword [0x8410], 0xBBBBBBBB

    a32 pop dword [esp+8]   ; pops 0x77777777 (ESP -> 0x8404), stores to [0x840C]
    nop
    a32 pop dword [esp+8]   ; pops 0x88888888 (ESP -> 0x8408), stores to [0x8410]

    cmp esp, 0x00008408
    jne fail_c5_esp
    cmp dword [0x840C], 0x77777777
    jne fail_c5_slot1
    cmp dword [0x8410], 0x88888888
    jne fail_c5_slot2

    ; All passed!
    mov al, STATUS_PASS
    mov dx, STATUS_PORT
    out dx, al
    hlt
    jmp $

fail_c1_esp:
    mov ebx, 0x0001
    mov eax, esp
    jmp fail
fail_c1_slot1:
    mov ebx, 0x0002
    mov eax, [0x800C]
    jmp fail
fail_c1_slot2:
    mov ebx, 0x0003
    mov eax, [0x8010]
    jmp fail
fail_c2_esp:
    mov ebx, 0x0004
    mov eax, esp
    jmp fail
fail_c2_slot:
    mov ebx, 0x0005
    mov eax, [0x8110]
    jmp fail
fail_c3_eax:
    mov ebx, 0x0006
    jmp fail
fail_c3_esp:
    mov ebx, 0x0007
    mov eax, esp
    jmp fail
fail_c3_slot:
    mov ebx, 0x0008
    mov eax, [0x8210]
    jmp fail
fail_c4_esp:
    mov ebx, 0x0009
    mov eax, esp
    jmp fail
fail_c4_slot1:
    mov ebx, 0x000A
    movzx eax, word [0x8306]
    jmp fail
fail_c4_slot2:
    mov ebx, 0x000B
    movzx eax, word [0x8308]
    jmp fail
fail_c5_esp:
    mov ebx, 0x000C
    mov eax, esp
    jmp fail
fail_c5_slot1:
    mov ebx, 0x000D
    mov eax, [0x840C]
    jmp fail
fail_c5_slot2:
    mov ebx, 0x000E
    mov eax, [0x8410]
    jmp fail

fail:
    mov dx, 0xDC
    push eax
    mov eax, ebx
    out dx, eax
    pop eax
    mov dx, DATA_PORT
    out dx, eax
    mov al, STATUS_FAIL
    mov dx, STATUS_PORT
    out dx, al
    hlt
    jmp $
