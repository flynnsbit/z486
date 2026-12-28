#!/usr/bin/env python3
"""Clean-Room Unified 68-Bit Microcoded x87 FPU: ISA Definitions, 80-bit
Constant Table Generator (200-bit mpmath), and Horizontal Microcode Assembler.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import mpmath

mpmath.mp.prec = 220

# ---------------------------------------------------------------------------
# Operand classes (match x87_fpu_pkg.sv)
# ---------------------------------------------------------------------------
XC_ZERO, XC_DEN, XC_NORM, XC_INF, XC_QNAN, XC_SNAN, XC_UNS = range(7)

# Exception & C1 bitmask: {C1, SF, PE, UE, OE, ZE, DE, IE}
XE_IE = 0x01
XE_DE = 0x02
XE_ZE = 0x04
XE_OE = 0x08
XE_UE = 0x10
XE_PE = 0x20
XE_SF = 0x40
XE_C1 = 0x80

# ---------------------------------------------------------------------------
# 40-bit Horizontal Microcode Encodings (match x87_fpu_pkg.sv)
#   [39:35] op    (5b)
#   [34:31] sub   (4b)
#   [30:27] ra    (4b)
#   [26:23] rb    (4b)
#   [22:20] rw    (3b)
#   [19:18] flow  (2b)
#   [17:12] cond  (6b)  -- bit 5 = invert, bits [4:0] = UC_*
#   [11:0]  imm12 (12b)
# ---------------------------------------------------------------------------
UOP = {
    "NOP":     0,
    "UNPACK":  1,
    "PREP_AD": 2,
    "ALIGN":   3,
    "ADD":     4,
    "NORM":    5,
    "ROUND":   6,
    "MUL":     7,
    "DIV":     8,
    "SQRT":    9,
    "CMP":     10,
    "FILD":    11,
    "FIST":    12,
    "PACKST":  13,
    "PREM":    14,
    "FSCALE":  15,
    "BCD":     16,
    "SPECIAL": 17,
    "FLAG":    18,
    "REG":     19,
    "ENV":     20,
    "LOOP":    21,
}

# Sub-opcodes per UOP
SUB_UNPACK = {
    "XY_RR":     0,   # X=ra(80), Y=rb(80)
    "XY_M32":    1,   # X=ra(80), Y=mem(32)
    "XY_M64":    2,   # X=ra(80), Y=mem(64)
    "X_RA":      3,   # X=ra(80), raw80=ra
    "Y_RB":      4,   # Y=rb(80)
    "R_M32":     5,   # R=mem(32)
    "R_M64":     6,   # R=mem(64)
    "R_M80":     7,   # R=mem(80), raw80=mem
    "XY_RR_REV": 8,   # X=ra, Y=rb, swap if fop_rev
    "XY_M32_R":  9,   # X=ra, Y=mem(32), swap if fop_rev
    "XY_M64_R":  10,  # X=ra, Y=mem(64), swap if fop_rev
    "XY_RINT":   11,  # X=ra, Y=R (from FILD), swap if fop_rev
    "R_RA":      12,  # R=ra(80), raw80=ra
    "X_MEM80":   13,  # X=mem(80)
    "R_KON_RC":  14,  # R=ra(80) with CW.RC irrational-constant rounding (+1 on UP)
    "R_RB_AD":   15,  # Merged PREP_AD of R_r and rb(80) -> sorted X,Y + eff_sub + shamt + R.e/s!
}

SUB_PREP_AD = {
    "FOP": 0,   # eff_sub = X.s ^ Y.s ^ fop_sub
    "ADD": 1,   # eff_sub = X.s ^ Y.s
    "SUB": 2,   # eff_sub = X.s ^ Y.s ^ 1
}

SUB_ALIGN = {
    "Y_SHR":  0,   # Y.m = shr68_sticky(Y.m, shamt)
    "R_SHR":  1,   # R.m = shr68_sticky(R.m, shamt)
    "R_SHL":  2,   # R.m = R.m << shamt
    "X_SHR":  3,   # X.m = shr68_sticky(X.m, shamt)
}

SUB_ADD = {
    "EFF":      0,  # R.m = eff_sub ? (X.m - Y.m) : (X.m + Y.m)
    "PLUS":     1,  # R.m = X.m + Y.m
    "MINUS":    2,  # R.m = X.m - Y.m
    "COPY_X":   3,  # R = X
    "NEG_X":    4,  # R = -X
    "ABS_X":    5,  # R = |X|
    "ZERO_SUM":  6,  # R = exact 0 with IEEE-754 sum sign
    "COPY_Y":    7,  # R = Y
    "ZERO_FAST": 8,  # Fast zero-operand FADD/FSUB: X+/-0, 0+/-Y, or 0+/-0 -> R!
}

SUB_NORM = {
    "CLZ": 0,  # R.m[67] -> shift right 1, else R.m==0 -> XC_ZERO, else shamt_r <= clz64(R.m[66:3])
    "SHL": 1,  # If shamt_r != 0: R.m <= R.m << shamt_r (shared barrel shifter!), R.e -= shamt_r
}

SUB_ROUND = {
    "STD":     0,  # CW.PC, CW.RC, 80-bit exp range [1..32766] (traps on boundary!)
    "EXT64":   1,  # 64-bit, CW.RC, 80-bit exp range (traps on boundary!)
    "M32":     2,  # 24-bit, CW.RC, m32 exp range [16257..16510] (traps on boundary!)
    "M64":     3,  # 53-bit, CW.RC, m64 exp range [15361..17406] (traps on boundary!)
    "INT64N":  4,  # 64-bit, RN (round-to-nearest), internal transcendental (no flags!)
    "BND_PRP": 5,  # Boundary stage 1: denorm shamt/wrap-up prep from pure-FF R_r.e & rnd_fmt_r
    "BND_RND": 6,  # Boundary stage 2: pure mantissa round + +1 carry into R_r.e, save {rup,inx}
    "BND_OVF": 7,  # Boundary stage 3: post-round denorm-zero / overflow sat / wrap-dn from pure FFs
}

SUB_MUL = {
    "LAUNCH":       0,  # Launch 68x68 DSP mul (X.m[66:3] * Y.m[66:3]), R.e = X.e+Y.e-16383, R.s = X.s^Y.s
    "COLLECT":      1,  # Collect 128-bit product -> normalized R.m[67:0] (adjusts R.e+1 if P[127])
    "UNP_Y_LAUNCH": 2,  # Unpack Y=rb(80) + launch X*Y DSP mul + flag_q=(X==0||Y==0) (Horner fast path!)
}

SUB_DIV = {
    "INIT":    0,  # Radix-2 FDIV init (CW.PC -> 24/53/64 bits)
    "INIT64":  1,  # Radix-2 FDIV init (forced 64-bit)
    "STEP":    2,  # Radix-2 step (1 quotient bit/cycle, dec cnt_r)
    "FIN":     3,  # Stage 1: R <= X, shamt <= pc shift, flag_q <= (rem!=0)
    "STEP0":   4,  # First restoring trial (handles X < Y without 64-bit comparator!)
    "ALIGN":   5,  # Stage 2: R.m <= sh_out_w | flag_q (reuses shared barrel shifter!)
}

SUB_SQRT = {
    "INIT":    0,  # 1-bit FSQRT init (CW.PC -> 26/55/66 steps)
    "INIT64":  1,  # 1-bit FSQRT init (forced 64-bit)
    "STEP":    2,  # 1-bit restoring sqrt step, dec cnt_r
    "FIN":     3,  # Align Q_r + sticky -> R.m[67:0]
}

SUB_CMP = {
    "ORD":   0,  # Ordered FCOM/FCOMP/FCOMPP/FTST -> SW C3,C2,C0 (+ IE on any NaN/UNS)
    "UNORD": 1,  # Unordered FUCOM -> SW C3,C2,C0 (+ IE only on SNaN/UNS)
    "INT":   2,  # Internal compare |X| vs |Y| -> cmp_lt_r, cmp_eq_r (no SW change)
    "INT_S": 3,  # Internal signed compare X vs Y -> cmp_lt_r, cmp_eq_r
}

SUB_FILD = {
    "I16": 0,   # Signed 16-bit cmd_mem[15:0] -> R (needs NORM R if non-zero)
    "I32": 1,   # Signed 32-bit cmd_mem[31:0] -> R
    "I64": 2,   # Signed 64-bit cmd_mem[63:0] -> R
}

SUB_FIST = {
    "PREP16": 0,  # Compute shamt & range check for int16 from X
    "PREP32": 1,  # Compute shamt & range check for int32 from X
    "PREP64": 2,  # Compute shamt & range check for int64 from X
    "ROUND":  3,  # Stage 1: R.m <= R.m[66:3] + fint_rup_w (via shared ALU), save inx/rup in aux_s_r
    "INDEF":  4,  # Emit integer indefinite (0x8000 / 0x80000000 / 0x8000...0000) + IE
    "PACK":   5,  # Stage 2: Check FF R.m[64:0] overflow + negate via shared ALU -> st_d & st_v
}

SUB_PACKST = {
    "M32":   0,  # pack32(R) -> st_d, assert st_v
    "M64":   1,  # pack64(R) -> st_d, assert st_v
    "M80":   2,  # pack80(R) -> st_d, assert st_v
    "RAW80": 3,  # raw80_r -> st_d, assert st_v (FSTP m80 exact bits!)
    "CW":    4,  # cw_r -> st_d[15:0], assert st_v
    "SW":    5,  # sw_out -> st_d[15:0], assert st_v (FNSTSW m16/AX)
    "BCD":   6,  # bcd80 -> st_d, assert st_v (FBSTP)
}

SUB_PREM = {
    "INIT":    0,  # Setup FPREM/FPREM1 loop (rem=X.m[66:3], D=Y.m[66:3], cnt=min(ediff,63))
    "STEP":    1,  # 1-bit subtract step via shared div_s1_w
    "FIN":     2,  # Finalize FPREM/FPREM1: shift R.m<<3 + write SW C3,C1,C0,C2
    "CHK1":    3,  # FPREM1 check via div_s1_w (2*rem vs D, or R vs Y for ediff==-1) -> flag_q_r
    "ADJ1":    4,  # FPREM1 adjust via div_s1_w (D - rem or 2*D - rem), flip sign, inc prem_q3_r
}

SUB_FSCALE = {
    "SCALE":    0,  # Truncate Y to signed int32, add to X.e -> R (handles overflow/underflow/pseudo-denorm!)
    "FXTRACT":  1,  # Split X: R = unbiased exp (as float), X.e <= 16383 (mantissa in [1,2))
    "FRND_PRP": 2,  # Setup FRNDINT: if X.e >= 16383+63 -> flag_q=1 (already int); else shamt = 16383+63 - X.e
    "FRND_FIN": 3,  # Apply CW.RC integer rounding at bit (66 - (X.e - 16383)) -> R
    "TRIG_RNG": 4,  # Check |X| >= 2^63 (X.e >= 16383+63) -> flag_q=1
    "TRIG_Q":   5,  # Extract integer quotient q[1:0] & quadrant from R (nearest int of X * 2/pi) -> quad_r
    "EXP_SPLIT": 6, # Extract integer k = round(X) into exp_k_r and R = float(k) (for F2XM1/FYL2X)
    "ADD_K":    7,  # R.e <= R.e + exp_k_r (multiply R by 2^k in 1 cycle!)
    "LOG_RED":  8,  # Extract unbiased exp k of X -> exp_k_r, set X.e <= 16383 (if X.m >= sqrt(2) -> X.e=16382, exp_k_r++)
    "K_TO_R":   9,  # Convert signed exp_k_r -> float in R (needs NORM R if != 0)
    "EXP_TBL":  10, # From X in [-1, 1], compute k = round(X * 8) in [-8..+8], idx_r = K_2POW_BASE + k + 8, R = k/8
    "SCALE_PRP":11, # Stage 1 of FSCALE: truncate Y -> signed exp_k_r (0 carry chain on Y.e!)
}

SUB_BCD = {
    "DEC_INIT":   0,  # st_d_r <= {8'd0, act_mem_r[71:0]}, bcd_sign_r <= act_mem_r[79], R <= +0.0, cnt=17
    "DEC_NIB":    1,  # idx_r <= imm + st_d_r[71:68], st_d_r[71:0] <<= 4, X <= R
    "DEC_FIN":    2,  # Apply bcd_sign_r to R.s
    "ENC_INIT":   3,  # Round |X| into R.m[64:0] via shared ALU, save inx/rup in aux_s_r, bcd_sign_r <= R.s
    "ENC_CHK":    4,  # Load X.m <= R.m[59:0], st_d <= 0, idx <= 17 (while unconditional bcd_ovf_r latches!)
    "DIV10_INIT": 5,  # R.m <= 0, cnt <= 59
    "DIV10_STEP": 6,  # 5-bit div-by-10 step on {R.m[3:0], X.m[59]}, dec cnt
    "DIV10_PUSH": 7,  # Shift BCD digit R.m[3:0] into st_d_r[71:0] + attach sign, dec idx -> flag_q_r
    "ENC_INDEF":  8,  # st_d_r <= 80'hFFFF_C000_0000_0000_0000
    "ENC_CHK2":   9,  # Stage 2: flag_q <= pure-FF bcd_ovf_r, commit PE/C1 if !bcd_ovf_r
}

SUB_SPECIAL = {
    "NAN_XY":   0,  # IEEE-754 / 387 NaN propagation between X and Y (larger payload wins, quieten SNaN + IE)
    "NAN_X":    1,  # Quiet X (if SNaN set IE) -> R
    "INDEF":    2,  # R <= -QNaN indefinite (FFFF_C0000000_00000000)
    "ZERO_S":   3,  # R <= 0 with sign = imm12[1:0] (0:+0, 1:X.s, 2:X.s^Y.s, 3:-0)
    "INF_S":    4,  # R <= INF with sign = imm12[1:0] (0:+inf, 1:X.s, 2:X.s^Y.s, 3:-inf)
    "FXAM":     5,  # Compute exact FXAM {C3,C2,C1,C0} for ST(0) (including empty/uns/den/pseudo-den)
    "ONE_S":    6,  # R <= +/-1.0 with sign = imm12[0] ? X.s : 0
    "PI_S":     7,  # R <= +/-pi or +/-pi/2 (imm12 selects)
}

SUB_FLAG = {
    "ADD_EXC":   0,  # pend_exc_r |= imm12[7:0]
    "SET_SF_OV": 1,  # Stack overflow: pend_exc |= IE|SF|C1, R <= INDEF
    "SET_SF_UN": 2,  # Stack underflow: pend_exc |= IE|SF (C1=0), R <= INDEF
    "CLR_C1":    3,  # Clear C1 in pend/SW
    "SET_C2":    4,  # Set SW.C2 = imm12[0]
    "LOAD_CW":   5,  # cw_r <= sanitize_cw(cmd_mem[15:0])
    "FNINIT":    6,  # Full FNINIT (CW=037F, SW=0, empty=FF, top=0, rmap=0..7)
    "FNCLEX":    7,  # Clear SW[7:0], SW[15]
    "INC_TOP":   8,  # top <= top + 1, clear C1
    "DEC_TOP":   9,  # top <= top - 1, clear C1
    "FREE_STI":  10, # empty[top+i] <= 1 (and pop if imm12[0])
    "FXCH_RAW":  11, # Swap rmap[top] <-> rmap[top+i] (+ empty & slot_tag)
    "CLR_PEND":  12, # Clear pend_exc_r (keeps SW)
    "SET_QUAD":  13, # quad_r <= imm12[1:0] (or invert bits)
    "SET_FLAG":  14, # flag_q_r <= imm12[0]
    "SET_IDX":   15, # idx_r <= imm12[7:0]
}

SUB_REG = {
    "SWAP_XY":   0,  # X <-> Y
    "R_TO_X":    1,  # X <= R
    "R_TO_Y":    2,  # Y <= R
    "X_TO_Y":    3,  # Y <= X
    "Y_TO_X":    4,  # X <= Y
    "NEG_X":     5,  # X.s <= !X.s
    "ABS_X":     6,  # X.s <= 0
    "NEG_Y":     7,  # Y.s <= !Y.s
    "ABS_Y":     8,  # Y.s <= 0
    "NEG_R":     9,  # R.s <= !R.s
    "SAVE_SGN":  10, # aux_s_r <= {Y.s, X.s}
    "APPL_SGN":  11, # Apply saved sign / quad sign to R (imm12[2:0])
    "X_EXP_M":   12, # X.e <= X.e - imm12[7:0] (signed)
    "R_EXP_M":   13, # R.e <= R.e + signed(imm12[7:0])
    "INC_IDX":   14, # idx_r <= idx_r + 1
    "DEC_IDX":   15, # idx_r <= idx_r - 1
}

SUB_ENV = {
    "TX_TW":     0,  # Emit architectural tag word -> st_d[15:0], st_v=1
    "TX_CW":     1,  # Emit CW -> st_d[15:0], st_v=1
    "TX_SW":     2,  # Emit SW -> st_d[15:0], st_v=1
    "TX_REG":    3,  # Emit raw80 from ra_q -> st_d[79:0], st_v=1 (for FSAVE ST(0)..ST(7))
    "RX_SW":     4,  # Consume in_q: sw_r <= in_data[15:0], top <= in_data[13:11]
    "RX_CW":     5,  # Consume in_q: cw_r <= sanitize_cw(in_data[15:0])
    "RX_TW":     6,  # Consume in_q: apply TW[15:0] -> empty_r (and slot_tag_r if FLDENV)
    "RX_REG":    7,  # Consume in_q: write in_data[79:0] -> RAM[top + cnt_r], update slot_tag_r
    "ST_WAIT":   8,  # Stall until !st_v_r || st_ack
    "IN_WAIT":   9,  # Stall until in_q_r
}

SUB_LOOP = {
    "SET_CNT":    0,  # cnt_r <= imm12[6:0]
    "DEC_BR":     1,  # If cnt_r != 0: cnt_r <= cnt_r - 1, branch to imm12[10:0]
    "POLY_INIT":  2,  # idx_r <= imm12[7:0], cnt_r <= cond[5:0]
    "DEC_INC_BR": 3,  # If cnt_r != 0: cnt--, idx++, X<=R, branch to imm12[10:0] (Horner loop!)
}

RSEL = {
    "NONE": 0, "ST0": 1, "ST1": 2, "STI": 3, "STM1": 4,
    "T0": 5, "T1": 6, "T2": 7, "T3": 8, "T4": 9, "T5": 10, "T6": 11, "T7": 12,
    "KON": 13, "IDX": 14, "DST": 15,
}

RW = {
    "NONE":    0,
    "R_DST":   1,  # Pack R -> dst stack slot (if wok)
    "R_PUSH":  2,  # Push & pack R -> new ST(0) (if wok)
    "R_TEMP":  3,  # Pack R -> temp slot rb (T0..T7)
    "X_DST":   4,  # Pack X -> dst stack slot (if wok)
    "X_PUSH":  5,  # Push & raw80_r/X -> new ST(0) (if wok)
    "POP1":    6,  # Pop 1 (if wok)
    "POP_FOP": 7,  # Pop fop_pops (0/1/2) (if wok)
}

FLOW = {"NEXT": 0, "BR": 1, "CALL": 2, "END": 3}

UC = {
    "TRUE":       0,
    "BOTH_NORM":  1,
    "X_NORM":     2,
    "X_ZERO":     3,
    "X_DEN":      4,
    "X_INF":      5,
    "X_NAN":      6,
    "X_UNS":      7,
    "Y_NORM":     8,
    "Y_ZERO":     9,
    "Y_DEN":      10,
    "Y_INF":      11,
    "Y_NAN":      12,
    "X_SIGN":     13,
    "Y_SIGN":     14,
    "R_ZERO":     15,
    "R_NEED_NRM": 16,
    "ST0_EMPTY":  17,
    "STI_EMPTY":  18,
    "ST1_EMPTY":  19,
    "STM1_FULL":  20,
    "EFF_SUB":    21,
    "FOP_REV":    22,
    "FOP_POP":    23,
    "CNT_NZ":     24,
    "UNM_EXC":    25,
    "CMP_LT":     26,
    "CMP_EQ":     27,
    "FLAG_Q":     28,
    "IN_VALID":   29,
    "ST_BUSY":    30,
    "MISC":       31,
}

# ---------------------------------------------------------------------------
# 80-bit Extended-Precision Conversion Helpers (200-bit mpmath -> exact 80b)
# ---------------------------------------------------------------------------
def mpf_to_80(x: mpmath.mpf) -> int:
    """Convert mpmath value to IEEE-754 80-bit extended (round-to-nearest-even)."""
    x = mpmath.mpf(x)
    if x == 0:
        return 0
    sign = 1 if x < 0 else 0
    ax = abs(x)
    m, e = mpmath.frexp(ax)  # ax = m * 2^e, 0.5 <= m < 1
    # Significand in [2^63, 2^64): sig = round_even(m * 2^64)
    scaled = m * (1 << 64)
    sig_lo = int(mpmath.floor(scaled))
    frac = scaled - sig_lo
    if frac > mpmath.mpf("0.5") or (frac == mpmath.mpf("0.5") and (sig_lo & 1)):
        sig = sig_lo + 1
    else:
        sig = sig_lo
    exp_unbiased = e - 1
    if sig == (1 << 64):
        sig >>= 1
        exp_unbiased += 1
    exp_biased = exp_unbiased + 16383
    assert 1 <= exp_biased <= 32766, f"Constant out of normal range: {x} (exp={exp_biased})"
    return (sign << 79) | (exp_biased << 64) | sig


def tag4_from_80(w80: int) -> int:
    ex = (w80 >> 64) & 0x7FFF
    sg = w80 & ((1 << 64) - 1)
    is_z = 1 if (ex == 0 and sg == 0) else 0
    is_inf = 1 if (ex == 0x7FFF and sg == (1 << 63)) else 0
    is_norm = 1 if (ex != 0 and ex != 0x7FFF and ((sg >> 63) & 1)) else 0
    is_mid = 1 if (is_norm and (((ex >> 12) & 7) in (3, 4))) else 0
    return (is_norm << 3) | (is_z << 2) | (is_inf << 1) | is_mid


def pack_ram84(w80: int) -> int:
    return (tag4_from_80(w80) << 80) | (w80 & ((1 << 80) - 1))


def build_constant_table() -> Tuple[List[int], Dict[str, int]]:
    """Build the 256 x 84-bit RAM initialization table (0..15 zeroed, 16..255 constants).
    Returns (ram84_list_of_256, name_to_addr_dict).
    """
    ram = [0] * 256
    addr_map: Dict[str, int] = {}

    def put(idx: int, name: str, w80: int) -> None:
        assert 16 <= idx < 256
        assert ram[idx] == 0 or name == "K_ZERO", f"Duplicate RAM slot {idx}: {name}"
        ram[idx] = pack_ram84(w80)
        addr_map[name] = idx

    # Exact Intel 80387/487 architectural constants (round-to-nearest; RC=UP adds 1 for L2T/L2E/PI/LG2/LN2)
    # Note: In round-to-nearest, L2T rounds UP (true value < RN), while L2E/PI/LG2/LN2 round DOWN (true value > RN)!
    # Let's store the exact RN values and handle RC in SUB_UNPACK["R_KON_RC"]!
    put(16, "K_ONE",  0x3FFF_8000_0000_0000_0000)
    put(17, "K_L2T",  mpf_to_80(mpmath.log(10) / mpmath.log(2)))  # 4000 D49A784BCD1B8AFE
    put(18, "K_L2E",  mpf_to_80(1 / mpmath.log(2)))               # 3FFF B8AA3B295C17F0BC
    put(19, "K_PI",   mpf_to_80(mpmath.pi))                       # 4000 C90FDAA22168C235
    put(20, "K_LG2",  mpf_to_80(mpmath.log(2) / mpmath.log(10)))  # 3FFD 9A209A84FBCFF799
    put(21, "K_LN2",  mpf_to_80(mpmath.log(2)))                   # 3FFE B17217F7D1CF79AC
    put(22, "K_ZERO", 0x0000_0000_0000_0000_0000)

    # Core helper constants (23..31)
    put(23, "K_HALF",     mpf_to_80(mpmath.mpf("0.5")))
    put(24, "K_TWO",      mpf_to_80(mpmath.mpf("2.0")))
    put(25, "K_INDEF",    0xFFFF_C000_0000_0000_0000)
    # 3-part exact pi/2 = P0 + P1 + P2 (each 64-bit exact, ~192 bits total!)
    pio2 = mpmath.pi / 2
    p0_80 = mpf_to_80(pio2)
    # Reconstruct exact value of p0_80 in mpmath:
    def u80_to_mpf(w: int) -> mpmath.mpf:
        if w == 0:
            return mpmath.mpf(0)
        s = -1 if (w >> 79) else 1
        ex = ((w >> 64) & 0x7FFF) - 16383
        sg = w & ((1 << 64) - 1)
        return s * mpmath.ldexp(mpmath.mpf(sg), ex - 63)

    # Split pi/2 into 3 non-overlapping 42-bit-clean chunks so Cody-Waite (n * P0) is exact for |n| < 2^21!
    # Wait: for |x| < 2^63, we use exact 128-bit shift-subtract reduction for large |x| and Cody-Waite for small |x|!
    # Even cleaner: store P0_hi (top 32b of pi/2), P0_mid (next 32b), P0_lo (full 64b residual) -> exact for |n| < 2^32!
    def split32(val: mpmath.mpf) -> Tuple[int, mpmath.mpf]:
        m, e = mpmath.frexp(abs(val))
        sg32 = int(mpmath.floor(m * (1 << 32))) << 32
        ex_b = (e - 1) + 16383
        sgn = 1 if val < 0 else 0
        w = (sgn << 79) | (ex_b << 64) | sg32
        return w, val - u80_to_mpf(w)

    pio2_0, rem1 = split32(pio2)
    pio2_1, rem2 = split32(rem1)
    pio2_2 = mpf_to_80(rem2)
    put(26, "K_PIO2_0",   pio2_0)
    put(27, "K_PIO2_1",   pio2_1)
    put(28, "K_PIO2_2",   pio2_2)
    put(29, "K_PIO4",     mpf_to_80(mpmath.pi / 4))
    put(30, "K_INV_PIO2", mpf_to_80(2 / mpmath.pi))
    put(31, "K_TWO_LN2",  mpf_to_80(2 / mpmath.log(2)))

    # 32..: Transcendental tables & 64-bit-accurate polynomial coefficients!
    nxt = 32

    def alloc(name: str, val: mpmath.mpf) -> int:
        nonlocal nxt
        a = nxt
        put(a, name, mpf_to_80(val))
        nxt += 1
        return a

    # --- SIN(r) on |r| <= pi/4: r + r * r^2 * P(r^2), Taylor degree 19 (9 terms -> < 2^-72 err!) ---
    # Store from highest degree down to lowest for Horner loop!
    sin_terms = [mpmath.mpf((-1) ** k) / mpmath.factorial(2 * k + 1) for k in range(1, 10)]  # k=1..9 (r^3..r^19)
    addr_map["K_SIN_POLY"] = nxt
    for i, c in enumerate(reversed(sin_terms)):
        alloc(f"K_SIN_C{len(sin_terms)-1-i}", c)
    addr_map["K_SIN_N"] = len(sin_terms)

    # --- COS(r) on |r| <= pi/4: 1 + r^2 * Q(r^2), Taylor degree 18 (9 terms -> < 2^-71 err!) ---
    cos_terms = [mpmath.mpf((-1) ** k) / mpmath.factorial(2 * k) for k in range(1, 10)]  # k=1..9 (r^2..r^18)
    addr_map["K_COS_POLY"] = nxt
    for i, c in enumerate(reversed(cos_terms)):
        alloc(f"K_COS_C{len(cos_terms)-1-i}", c)
    addr_map["K_COS_N"] = len(cos_terms)

    # --- ATAN(v) on |v| <= tan(pi/16) ~ 0.1989 (via 2-step reduction: 0, pi/8, pi/4 -> |v| <= 0.199!):
    #     atan(v) = v + v * v^2 * P(v^2), Taylor (-1)^k / (2k+1) for k=1..14 (|v|^31 / 31 < 2^-77!) ---
    atan_terms = [mpmath.mpf((-1) ** k) / (2 * k + 1) for k in range(1, 15)]  # 14 terms
    addr_map["K_ATAN_POLY"] = nxt
    for i, c in enumerate(reversed(atan_terms)):
        alloc(f"K_ATAN_C{len(atan_terms)-1-i}", c)
    addr_map["K_ATAN_N"] = len(atan_terms)
    alloc("K_TAN_PI16",  mpmath.tan(mpmath.pi / 16))
    alloc("K_TAN_3PI16", mpmath.tan(3 * mpmath.pi / 16))
    alloc("K_TAN_PI8",   mpmath.tan(mpmath.pi / 8))
    alloc("K_PI8",       mpmath.pi / 8)
    alloc("K_PIO2_FULL", mpmath.pi / 2)

    # --- F2XM1(x) on |x| <= 1:
    #     Split x = k/8 + r with k in [-8..+8], |r| <= 1/16:
    #     2^x - 1 = (2^(k/8) - 1) + 2^(k/8) * (2^r - 1)
    #     2^r - 1 = r * sum_{j=1..11} (ln2)^j / j! * r^(j-1) (|r*ln2|^12 / 12! < 2^-82!) ---
    exp2_terms = [(mpmath.log(2) ** j) / mpmath.factorial(j) for j in range(1, 12)]  # 11 terms
    addr_map["K_EXP2_POLY"] = nxt
    for i, c in enumerate(reversed(exp2_terms)):
        alloc(f"K_EXP2_C{len(exp2_terms)-1-i}", c)
    addr_map["K_EXP2_N"] = len(exp2_terms)

    # Table of 2^(k/8) for k = -8..+8 (17 entries)
    addr_map["K_2POW_TBL"] = nxt
    for k in range(-8, 9):
        alloc(f"K_2POW_{k+8}", mpmath.power(2, mpmath.mpf(k) / 8))
    # Table of (2^(k/8) - 1) for k = -8..+8 (17 entries, full 64-bit precision with no cancellation!)
    addr_map["K_2POWM1_TBL"] = nxt
    for k in range(-8, 9):
        if k == 0:
            put(nxt, f"K_2POWM1_{k+8}", 0)
            nxt += 1
        else:
            alloc(f"K_2POWM1_{k+8}", mpmath.power(2, mpmath.mpf(k) / 8) - 1)

    # --- FYL2X / FYL2XP1:
    #     For m in [sqrt(2)/2, sqrt(2)], t = (m - 1)/(m + 1), |t| <= 0.1716, w = t^2 <= 0.02944:
    #     log2(m) = (2/ln2) * t * (1 + w/3 + w^2/5 + ... + w^11/23) (|w|^12 / 25 < 2^-66!) ---
    log_terms = [mpmath.mpf(1) / (2 * k + 1) for k in range(1, 13)]  # 12 terms (w..w^12)
    addr_map["K_LOG_POLY"] = nxt
    for i, c in enumerate(reversed(log_terms)):
        alloc(f"K_LOG_C{len(log_terms)-1-i}", c)
    addr_map["K_LOG_N"] = len(log_terms)

    alloc("K_SQRT2",    mpmath.sqrt(2))
    alloc("K_SQRT2_2",  mpmath.sqrt(2) / 2)
    alloc("K_EIGHT",    mpmath.mpf(8))
    alloc("K_INV8",     mpmath.mpf("0.125"))
    alloc("K_THRESH_XP1", mpmath.mpf("0.29"))  # |x| <= 0.29 uses direct t = x/(2+x) for FYL2XP1!

    # Extra high-precision pi/2 chunks for large-argument trig reduction (2^63 > |x| >= 2^20):
    # Full 128-bit pi/2 = K_PIO2_H64 + K_PIO2_L64
    p_hi64 = mpf_to_80(pio2)
    p_lo64 = mpf_to_80(pio2 - u80_to_mpf(p_hi64))
    put(nxt, "K_PIO2_H64", p_hi64); nxt += 1
    put(nxt, "K_PIO2_L64", p_lo64); nxt += 1

    # Packed BCD microcode helper constants (10.0 and nibbles 0.0..15.0 in free M10K slots -> 0 LUTs!)
    alloc("K_TEN", mpmath.mpf(10))
    addr_map["K_NIB_TBL"] = nxt
    for d in range(16):
        if d == 0:
            put(nxt, "K_NIB_0", 0)
            nxt += 1
        else:
            alloc(f"K_NIB_{d}", mpmath.mpf(d))

    assert nxt <= 256, f"Constant table overflow: {nxt} > 256!"
    addr_map["_USED"] = nxt
    return ram, addr_map


# ---------------------------------------------------------------------------
# Horizontal Microcode Assembler
# ---------------------------------------------------------------------------
class Asm:
    def __init__(self, const_map: Dict[str, int]):
        self.cmap = const_map
        self.words: List[Tuple[int, int, int, int, int, int, int, Optional[object], str]] = []
        self.labels: Dict[str, int] = {}

    def label(self, name: str) -> int:
        assert name not in self.labels, f"Duplicate label: {name}"
        self.labels[name] = len(self.words)
        return self.labels[name]

    def emit(
        self,
        op: str = "NOP",
        sub: int = 0,
        ra: str = "NONE",
        rb: str = "NONE",
        rw: str = "NONE",
        flow: str = "NEXT",
        cond: int = 0,
        imm: object = 0,
        comment: str = "",
    ) -> int:
        pc = len(self.words)
        self.words.append((
            UOP[op], sub, RSEL[ra], RSEL[rb], RW[rw], FLOW[flow], cond, imm, comment
        ))
        return pc

    def br(self, cond_name: str, target: str, inv: bool = False, **kw) -> int:
        c = (0x20 if inv else 0) | UC[cond_name]
        return self.emit(flow="BR", cond=c, imm=target, **kw)

    def jmp(self, target: str, **kw) -> int:
        return self.emit(flow="BR", cond=UC["TRUE"], imm=target, **kw)

    def call(self, target: str, **kw) -> int:
        return self.emit(flow="CALL", imm=target, **kw)

    def ret(self, **kw) -> int:
        return self.emit(flow="END", cond=0, **kw)

    def done(self, **kw) -> int:
        return self.emit(flow="END", cond=1, **kw)

    def finalize(self) -> List[int]:
        out: List[int] = []
        for idx, (op, sub, ra, rb, rw, flow, cond, imm, _cmt) in enumerate(self.words):
            if isinstance(imm, str):
                if imm in self.labels:
                    imm_v = self.labels[imm]
                elif imm in self.cmap:
                    imm_v = self.cmap[imm]
                else:
                    raise KeyError(f"Unknown label/const {imm!r} at pc={idx}")
            else:
                imm_v = int(imm) & 0xFFF
            assert 0 <= op < 32
            assert 0 <= sub < 16
            assert 0 <= ra < 16
            assert 0 <= rb < 16
            assert 0 <= rw < 8
            assert 0 <= flow < 4
            assert 0 <= cond < 64
            assert 0 <= imm_v < 4096
            w = (
                (op << 35)
                | (sub << 31)
                | (ra << 27)
                | (rb << 23)
                | (rw << 20)
                | (flow << 18)
                | (cond << 12)
                | imm_v
            )
            # Pre-decoded 40-bit critical horizontal control word [79:40] (80b total = 16 M10Ks, -4 M10Ks!)
            cond5 = cond & 0x1F
            is_fint = (
                (op == UOP["FIST"] and sub == 3)
                or (op == UOP["FSCALE"] and sub in (3, 5))
                or (op == UOP["BCD"] and sub == 3)
            )
            is_div_alu = (op in (UOP["DIV"], UOP["SQRT"])) or (op == UOP["PREM"] and sub == 1)
            is_prem_cold = (op == UOP["PREM"] and sub in (3, 4))
            h_alu_a_sel = (
                1 if is_div_alu else
                2 if is_fint else
                3 if (is_prem_cold or op == UOP["FILD"] or (op == UOP["FIST"] and sub == 5)) else
                0
            )
            h_alu_b_sel = (
                1 if ((op == UOP["DIV"]) or (op == UOP["PREM"] and sub in (1, 3))) else
                2 if ((op == UOP["SQRT"]) or (op == UOP["PREM"] and sub == 4) or op == UOP["FILD"] or (op == UOP["FIST"] and sub == 5)) else
                3 if is_fint else
                0
            )
            h_alu_sub_m = (
                3 if op == UOP["FILD"] else
                2 if (op == UOP["ADD"] and sub == 0) else
                1 if (is_div_alu or is_prem_cold or op == UOP["CMP"] or (op == UOP["FIST"] and sub == 5) or (op == UOP["ADD"] and sub == 2)) else
                0
            )

            h_unp_mem = 1 if (op == UOP["UNPACK"] and sub in (1, 2, 5, 6, 7, 9, 10, 13)) else 0
            h_unp_ad  = 1 if (op == UOP["UNPACK"] and sub in (8, 9, 10, 15)) else 0
            h_unp_rrb = 1 if (op == UOP["UNPACK"] and sub == 15) else 0

            # Direct 1-LUT M10K RAM write-data selects (act_mem_r shared by FLD m32/64/80 & FRSTOR!)
            #   When h_ram_use_ra==0: h_ram_ff_sel[0] = 0:pack_r80, 1:act_mem_r
            #   When h_ram_use_ra==1: h_ram_ff_sel    = 0:ra_q[79], 1:!ra_q[79](FCHS), 2:1'b0(FABS)
            h_ram_def_rw   = 1 if (op == UOP["ROUND"] and rw == RW["R_DST"]) else 0
            h_ram_use_zero = 1 if (op == UOP["SPECIAL"] and sub == 3 and rw == RW["R_DST"]) else 0
            if op == UOP["ADD"] and sub == 4 and rw == RW["X_DST"]:
                h_ram_use_ra, h_ram_ff_sel = 1, 1
            elif op == UOP["ADD"] and sub == 5 and rw == RW["X_DST"]:
                h_ram_use_ra, h_ram_ff_sel = 1, 2
            elif op == UOP["UNPACK"] and rw in (RW["X_PUSH"], RW["X_DST"]):
                h_ram_use_ra, h_ram_ff_sel = 1, 0
            elif (op == UOP["ENV"] and sub == 7) or (op == UOP["UNPACK"] and rw == RW["R_PUSH"]):
                h_ram_use_ra, h_ram_ff_sel = 0, 1
            else:
                h_ram_use_ra, h_ram_ff_sel = 0, 0

            if flow != FLOW["BR"]:
                h_br_kind = 0
            elif cond5 == UC["STM1_FULL"]:
                h_br_kind = 4 if (op == UOP["UNPACK"] and sub in (5, 6)) else (5 if (op == UOP["UNPACK"] and sub == 3) else 3)
            elif cond5 == UC["ST0_EMPTY"]:
                h_br_kind = 2
            elif cond5 == UC["MISC"]:
                h_br_kind = 6 if op == UOP["SPECIAL"] else 7
            elif cond5 == UC["R_NEED_NRM"]:
                h_br_kind = 7
            else:
                h_br_kind = 1
            h_br_need_nrm       = 1 if (flow == FLOW["BR"] and cond5 == UC["R_NEED_NRM"]) else 0
            h_is_cond_done_cand = 1 if (flow == FLOW["BR"] and rw != RW["NONE"]) else 0

            h_x_m_sel = (
                1 if ((op == UOP["ALIGN"] and sub == 0) or (op == UOP["REG"] and sub in (0, 4))) else
                2 if ((op == UOP["UNPACK"] and sub == 15) or (op == UOP["BCD"] and sub in (1, 4)) or (op == UOP["REG"] and sub == 1) or (op == UOP["LOOP"] and sub == 3)) else
                3 if ((op == UOP["DIV"] and sub in (2, 4)) or (op == UOP["SQRT"] and sub == 2) or (op == UOP["BCD"] and sub == 6)) else
                0
            )
            h_y_m_sel = (
                1 if (op == UOP["REG"] and sub in (0, 3)) else
                2 if ((op == UOP["UNPACK"] and sub == 11) or (op == UOP["REG"] and sub == 2)) else
                3 if (op == UOP["ALIGN"] and sub == 0) else
                0
            )

            h_r_m_we = 1 if (
                (op == UOP["UNPACK"] and sub in (5, 6, 7, 12, 14))
                or (op == UOP["ALIGN"] and sub == 1)
                or (op == UOP["ADD"] and sub in (0, 1, 2, 3, 4, 5, 6, 7))
                or (op == UOP["MUL"] and sub == 1)
                or (op == UOP["DIV"] and sub in (0, 1, 2, 3, 4, 5))
                or (op == UOP["SQRT"] and sub in (0, 1, 2, 3))
                or (op == UOP["FILD"])
                or (op == UOP["FIST"] and sub in (0, 1, 2, 3))
                or (op == UOP["PREM"] and sub in (0, 2, 4))
                or (op == UOP["FSCALE"] and sub in (0, 1, 2, 3, 5, 9, 10))
                or (op == UOP["BCD"] and sub in (0, 3, 5, 6))
                or (op == UOP["SPECIAL"] and sub in (0, 1, 2, 3, 4, 6))
                or (op == UOP["FLAG"] and sub in (1, 2))
            ) else 0
            is_shift_rm = (op == UOP["ALIGN"] and sub == 1) or (op == UOP["NORM"] and sub == 1) or (op == UOP["DIV"] and sub == 5)
            if (op == UOP["ADD"] and sub in (0, 1, 2)) or (op == UOP["FIST"] and sub == 3) or (op == UOP["BCD"] and sub == 3):
                h_r_m_sel = 0
            elif is_shift_rm or (op == UOP["ADD"] and sub == 8) or (op == UOP["SPECIAL"] and sub == 0):
                # 1 = sh_out when h_r_m_top==2, else zfast (u_op[0]==0) / nanxy (u_op[0]==1)
                h_r_m_sel = 1
            elif op == UOP["MUL"] and sub == 1:
                h_r_m_sel = 2
            elif (op == UOP["UNPACK"] and sub in (5, 6, 7, 12, 14)) or (op == UOP["FIST"] and sub in (0, 1, 2)):
                h_r_m_sel = 3
            elif (op == UOP["ADD"] and sub in (3, 4, 5)) or (op == UOP["DIV"] and sub == 3) or (op == UOP["SQRT"] and sub == 3) or (op == UOP["FSCALE"] and sub in (0, 2)) or (op == UOP["SPECIAL"] and sub == 1):
                h_r_m_sel = 4
            elif op == UOP["ADD"] and sub == 7:
                h_r_m_sel = 5
            elif (op == UOP["DIV"] and sub in (0, 1, 2, 4)) or (op == UOP["SQRT"] and sub in (0, 1, 2)) or (op == UOP["PREM"] and sub in (0, 1, 2, 4)) or (op == UOP["BCD"] and sub == 6):
                h_r_m_sel = 6
            else:
                h_r_m_sel = 7

            is_div_sh_step = (
                (op == UOP["DIV"] and sub in (2, 4))
                or (op == UOP["SQRT"] and sub == 2)
                or (op == UOP["PREM"] and sub in (1, 4))
            )
            if is_div_sh_step:
                h_r_m_top = 3
            elif is_shift_rm:
                h_r_m_top = 2
            elif op == UOP["ROUND"] and sub in (0, 1, 2, 3, 4, 6):
                h_r_m_top = 1
            else:
                h_r_m_top = 0

            h_is_done_uncond = 1 if (flow == FLOW["END"] and (cond & 1) == 1) else 0
            h_is_ret         = 1 if (flow == FLOW["END"] and (cond & 1) == 0) else 0

            if op == UOP["SQRT"] and sub == 2:
                h_div_r_sel = 1
            elif op == UOP["PREM"] and sub == 4:
                h_div_r_sel = 2
            elif op == UOP["PREM"] and sub == 3:
                h_div_r_sel = 3
            else:
                h_div_r_sel = 0

            h_shamt_we = 1 if (
                h_unp_ad
                or (op == UOP["FIST"] and sub in (0, 1, 2))
                or (op == UOP["PREP_AD"])
                or (op == UOP["ROUND"] and sub == 5)
                or (op == UOP["DIV"] and sub == 3)
                or (op == UOP["SQRT"] and sub == 3)
                or (op == UOP["FSCALE"] and sub == 2)
            ) else 0
            if h_unp_ad:
                h_shamt_sel = 0
            elif op == UOP["FIST"] and sub in (0, 1, 2):
                h_shamt_sel = 1
            elif op == UOP["PREP_AD"]:
                h_shamt_sel = 2
            else:
                h_shamt_sel = 3

            if (op == UOP["ROUND"] and sub in (0, 1, 2, 3, 4, 6)) or (op == UOP["ADD"] and sub in (0, 1, 2)):
                h_r_e_top, h_r_e_sub = 0, 0
            elif h_unp_ad:
                h_r_e_top, h_r_e_sub = 1, 0
            elif (op == UOP["UNPACK"] and sub in (0, 1, 2)) or (op == UOP["MUL"] and sub in (0, 2)):
                h_r_e_top, h_r_e_sub = 1, 1
            elif (op == UOP["UNPACK"] and sub in (5, 6, 7, 12, 14)) or (op == UOP["FIST"] and sub in (0, 1, 2)):
                h_r_e_top, h_r_e_sub = 1, 2
            elif (op == UOP["NORM"] and sub == 1) or (op == UOP["MUL"] and sub == 1) or (op == UOP["DIV"] and sub == 4):
                h_r_e_top, h_r_e_sub = 1, 3
            elif (op == UOP["ADD"] and sub in (3, 4, 5)) or (op == UOP["FSCALE"] and sub == 2) or (op == UOP["SPECIAL"] and sub == 1):
                h_r_e_top, h_r_e_sub = 2, 0
            elif op == UOP["ADD"] and sub == 7:
                h_r_e_top, h_r_e_sub = 2, 1
            elif op == UOP["PREM"] and sub == 0:
                h_r_e_top, h_r_e_sub = 2, 2
            elif op == UOP["FSCALE"] and sub in (3, 5):
                h_r_e_top, h_r_e_sub = 2, 3
            else:
                h_r_e_top, h_r_e_sub = 3, 0

            w |= (
                (h_unp_mem << 40)
                | (h_unp_ad << 41)
                | (h_unp_rrb << 42)
                | (h_ram_ff_sel << 43)
                | (h_ram_use_ra << 45)
                | (h_ram_use_zero << 46)
                | (h_ram_def_rw << 47)
                | (h_br_kind << 48)
                | (h_br_need_nrm << 51)
                | (h_is_cond_done_cand << 52)
                | (h_r_m_we << 53)
                | (h_r_m_top << 54)
                | (h_is_done_uncond << 56)
                | (h_is_ret << 57)
                | (h_shamt_we << 58)
                | (h_shamt_sel << 59)
                | (h_r_e_top << 61)
                | (h_r_e_sub << 63)
                | (h_alu_a_sel << 65)
                | (h_alu_b_sel << 67)
                | (h_alu_sub_m << 69)
                | (h_r_m_sel << 71)
                | (h_div_r_sel << 74)
                | (h_x_m_sel << 76)
                | (h_y_m_sel << 78)
            )
            out.append(w)
        assert len(out) <= 1024, f"Microcode ROM overflow: {len(out)} > 1024!"
        return out


# ---------------------------------------------------------------------------
# ROM & MIF Emitters
# ---------------------------------------------------------------------------
def write_hex(path: Path, words: List[int], width_bits: int, depth: int) -> None:
    hex_w = (width_bits + 3) // 4
    padded = list(words) + [0] * (depth - len(words))
    with path.open("w") as f:
        for w in padded:
            f.write(f"{w:0{hex_w}X}\n")


def write_mif(path: Path, words: List[int], width_bits: int, depth: int) -> None:
    hex_w = (width_bits + 3) // 4
    padded = list(words) + [0] * (depth - len(words))
    with path.open("w") as f:
        f.write(f"WIDTH={width_bits};\nDEPTH={depth};\nADDRESS_RADIX=HEX;\nDATA_RADIX=HEX;\nCONTENT BEGIN\n")
        for i, w in enumerate(padded):
            f.write(f"  {i:04X} : {w:0{hex_w}X};\n")
        f.write("END;\n")


if __name__ == "__main__":
    ram, cmap = build_constant_table()
    print(f"Constant table built cleanly: {cmap['_USED']}/256 slots used")
    for k in ("K_ONE", "K_L2T", "K_L2E", "K_PI", "K_LG2", "K_LN2", "K_PIO2_0", "K_PIO2_1", "K_PIO2_2"):
        print(f"  {k:12s} @ {cmap[k]:3d} = {ram[cmap[k]]:021X}")
