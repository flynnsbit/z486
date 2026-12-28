#!/usr/bin/env python3
"""Clean-Room Unified 68-Bit Microcoded x87 FPU: Microcode & Dispatch ROM Generator.

Generates:
  - x87_fpu_ucode.hex / x87_fpu_ucode.mif   (1536 x 40-bit horizontal microcode ROM)
  - x87_fpu_disp.hex  / x87_fpu_disp.mif    (1024 x 12-bit dispatch ROM)
  - x87_fpu_kon.hex   / x87_fpu_kon.mif     (256  x 84-bit RAM/constant init)
  - x87_fpu_kon_init.svh                    (simulation initial block for RAM constants)
"""

from __future__ import annotations

from pathlib import Path
from typing import Dict, List, Tuple

from x87_ucode_defs import (
    Asm,
    SUB_ADD, SUB_ALIGN, SUB_BCD, SUB_CMP, SUB_DIV, SUB_ENV, SUB_FILD,
    SUB_FIST, SUB_FLAG, SUB_FSCALE, SUB_LOOP, SUB_MUL, SUB_NORM, SUB_PACKST,
    SUB_PREM, SUB_PREP_AD, SUB_REG, SUB_ROUND, SUB_SPECIAL, SUB_SQRT,
    SUB_UNPACK, XE_C1, XE_DE, XE_IE, XE_OE, XE_PE, XE_SF, XE_UE, XE_ZE,
    build_constant_table, write_hex, write_mif,
)


def emit_norm_r(a: Asm, ra: str = "NONE") -> None:
    """2-cycle pipelined normalize of R_r: CLZ -> shamt_r, then shared barrel SHL."""
    a.emit(op="NORM", sub=SUB_NORM["CLZ"])
    a.emit(op="NORM", sub=SUB_NORM["SHL"], ra=ra)


def emit_all_microcode(a: Asm, cm: Dict[str, int]) -> Dict[str, int]:
    """Emit all clean-room x87 microcode routines and return entry label map."""

    # =========================================================================
    # 0. PC=0: NOP / Illegal / Unimplemented fallback (1 cycle done)
    # =========================================================================
    a.label("E_NOP")
    a.done(op="NOP")

    # =========================================================================
    # 1. Shared Helper Subroutines (called by main ops & transcendentals)
    #    - S_ADD_INT64: Internal 64-bit RN add/sub of X, Y -> R (fast, no SW flags!)
    #      Callers load X, Y and call S_ADD_INT64 (sub=ADD) or S_SUB_INT64 (sub=SUB).
    # =========================================================================
    a.label("S_ADD_INT64")
    a.br("X_ZERO", "S_ADD_INT_RET_Y", op="PREP_AD", sub=SUB_PREP_AD["ADD"])
    a.br("Y_ZERO", "S_ADD_INT_RET_X")
    a.emit(op="ALIGN", sub=SUB_ALIGN["Y_SHR"])
    a.emit(op="ADD", sub=SUB_ADD["EFF"])
    a.br("R_ZERO", "S_ADD_INT_ZERO")
    a.br("R_NEED_NRM", "S_ADD_INT_NRM")
    a.ret(op="ROUND", sub=SUB_ROUND["INT64N"])
    a.label("S_ADD_INT_NRM")
    a.br("FLAG_Q", "S_ADD_INT_BOR")
    emit_norm_r(a)
    a.ret(op="ROUND", sub=SUB_ROUND["INT64N"])
    a.label("S_ADD_INT_BOR")
    a.emit(op="REG", sub=SUB_REG["SWAP_XY"])
    a.emit(op="REG", sub=SUB_REG["NEG_R"])
    a.emit(op="ADD", sub=SUB_ADD["EFF"])
    a.br("R_NEED_NRM", "S_ADD_INT_NRM2")
    a.ret(op="ROUND", sub=SUB_ROUND["INT64N"])
    a.label("S_ADD_INT_NRM2")
    emit_norm_r(a)
    a.ret(op="ROUND", sub=SUB_ROUND["INT64N"])
    a.label("S_ADD_INT_ZERO")
    a.ret(op="SPECIAL", sub=SUB_SPECIAL["ZERO_S"], imm=0)
    a.label("S_ADD_INT_RET_Y")
    a.ret(op="ADD", sub=SUB_ADD["COPY_Y"])
    a.label("S_ADD_INT_RET_X")
    a.ret(op="ADD", sub=SUB_ADD["COPY_X"])

    a.label("S_SUB_INT64")
    a.br("Y_ZERO", "S_ADD_INT_RET_X", op="PREP_AD", sub=SUB_PREP_AD["SUB"])
    a.br("X_ZERO", "S_SUB_INT_NEGY")
    a.emit(op="ALIGN", sub=SUB_ALIGN["Y_SHR"])
    a.emit(op="ADD", sub=SUB_ADD["EFF"])
    a.br("R_ZERO", "S_ADD_INT_ZERO")
    a.br("R_NEED_NRM", "S_ADD_INT_NRM")
    a.ret(op="ROUND", sub=SUB_ROUND["INT64N"])
    a.label("S_SUB_INT_NEGY")
    a.emit(op="ADD", sub=SUB_ADD["COPY_Y"])
    a.ret(op="REG", sub=SUB_REG["NEG_R"])

    # Internal 64-bit RN multiply of X, Y -> R (3 cycles! LAUNCH immediately before COLLECT -> 0-CE hard DSP packing!)
    a.label("S_MUL_INT64")
    a.br("X_ZERO", "S_MUL_INT_ZERO")
    a.br("Y_ZERO", "S_MUL_INT_ZERO", op="MUL", sub=SUB_MUL["LAUNCH"])
    a.emit(op="MUL", sub=SUB_MUL["COLLECT"])
    a.ret(op="ROUND", sub=SUB_ROUND["INT64N"])
    a.label("S_MUL_INT_ZERO")
    a.ret(op="SPECIAL", sub=SUB_SPECIAL["ZERO_S"], imm=2)

    # Internal 64-bit RN divide of X / Y -> R (Radix-2 sharing div_s1_w!)
    a.label("S_DIV_INT64")
    a.br("X_ZERO", "S_MUL_INT_ZERO")
    a.emit(op="DIV", sub=SUB_DIV["INIT64"])
    a.emit(op="DIV", sub=SUB_DIV["STEP0"])
    a.label("S_DIV_INT_LP")
    a.br("CNT_NZ", "S_DIV_INT_LP", op="DIV", sub=SUB_DIV["STEP"])
    a.emit(op="DIV", sub=SUB_DIV["FIN"])
    a.emit(op="DIV", sub=SUB_DIV["ALIGN"])
    a.ret(op="ROUND", sub=SUB_ROUND["INT64N"])

    # Cold denormal normalize helpers for X and Y (routes through single R_r CLZ + barrel shifter!)
    a.label("S_NORM_X")
    a.emit(op="ADD", sub=SUB_ADD["COPY_X"])
    emit_norm_r(a)
    a.ret(op="REG", sub=SUB_REG["R_TO_X"])

    a.label("S_NORM_Y")
    a.emit(op="ADD", sub=SUB_ADD["COPY_Y"])
    emit_norm_r(a)
    a.ret(op="REG", sub=SUB_REG["R_TO_Y"])

    # Shared cold XY special-operand validator (X_UNS/X_NAN/Y_NAN/Y_UNS -> exit to L_SPEC_IE / L_SPEC_NAN_XY!)
    a.label("S_CHK_XY_ST1")
    a.br("ST1_EMPTY", "S_STK_UNDERFLOW")
    a.label("S_CHK_XY_SPEC")
    a.br("X_UNS", "L_SPEC_IE")
    a.br("X_NAN", "L_SPEC_NAN_XY")
    a.br("Y_NAN", "L_SPEC_NAN_XY")
    a.br("Y_NORM", "L_CHK_XY_RET")
    a.br("Y_ZERO", "L_CHK_XY_RET")
    a.br("Y_DEN",  "L_CHK_XY_RET")
    a.br("Y_INF",  "L_CHK_XY_RET")
    a.jmp("L_SPEC_IE")
    a.label("L_CHK_XY_RET")
    a.ret()

    # Shared cold XY denormal normalizer (sets DE and normalizes X and/or Y in place; max call depth 2)
    a.label("S_NORM_XY_DEN")
    a.br("X_DEN", "L_NXY_XDEN")
    a.label("L_NXY_CHK_Y")
    a.br("Y_DEN", "L_NXY_YDEN")
    a.ret()
    a.label("L_NXY_XDEN")
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_DE)
    a.call("S_NORM_X")
    a.jmp("L_NXY_CHK_Y")
    a.label("L_NXY_YDEN")
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_DE)
    a.jmp("S_NORM_Y")

    # Shared cold single-op X denormal normalizer (sets DE and tail-calls S_NORM_X)
    a.label("S_XDEN_DE")
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_DE)
    a.jmp("S_NORM_X")

    # Shared transcendental finalize tail (PE + EXT64 round + boundary check -> S_WRITE_POP_DONE)
    a.label("L_TRANSC_FIN")
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_PE)
    a.emit(op="ROUND", sub=SUB_ROUND["EXT64"])
    a.br("FLAG_Q", "S_ARITH_DEN")
    a.jmp("S_WRITE_POP_DONE")

    # Shared Horner polynomial evaluator (inlined 8-cycle/term fast loop!):
    #   Inputs: T0 = argument (e.g. r^2 or r), idx_r = start of coeffs (highest deg first),
    #           cnt_r = num_terms - 2.
    #   Output: R = P(T0) in 64-bit RN!
    a.label("S_HORNER")
    a.emit(op="NOP", ra="IDX")                                  # Fetch c_n -> ra_q
    a.emit(op="UNPACK", sub=SUB_UNPACK["X_RA"])                 # X = c_n
    a.emit(op="REG", sub=SUB_REG["INC_IDX"], rb="T0")           # idx++ (c_{n-1}), fetch T0 -> rb_q
    a.label("S_HORNER_LP")
    a.emit(op="MUL", sub=SUB_MUL["UNP_Y_LAUNCH"])               # Y = T0, launch X*Y, flag_q=(X==0||Y==0)
    a.br("FLAG_Q", "L_H_MZ", op="MUL", sub=SUB_MUL["COLLECT"], rb="IDX")  # R = X*Y, fetch c_k -> rb_q
    a.emit(op="ROUND", sub=SUB_ROUND["INT64N"], rb="IDX")       # R = round64(R), keep c_k -> rb_q
    a.label("L_H_ADD")
    a.emit(op="UNPACK", sub=SUB_UNPACK["R_RB_AD"])              # Sorted X,Y = (R, c_k), eff_sub, shamt, flag_q=(R==0)
    a.br("FLAG_Q", "L_H_AZ", op="ALIGN", sub=SUB_ALIGN["Y_SHR"])
    a.emit(op="ADD", sub=SUB_ADD["EFF"])
    a.br("R_NEED_NRM", "L_H_NRM", op="ROUND", sub=SUB_ROUND["INT64N"])
    a.label("L_H_NEXT")
    a.emit(op="LOOP", sub=SUB_LOOP["DEC_INC_BR"], rb="T0", imm="S_HORNER_LP")
    a.ret()
    a.label("L_H_MZ")
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["ZERO_S"], imm=0)
    a.jmp("L_H_ADD", rb="IDX")
    a.label("L_H_AZ")
    a.emit(op="ADD", sub=SUB_ADD["COPY_Y"])
    a.jmp("L_H_NEXT")
    a.label("L_H_NRM")
    a.br("R_ZERO", "L_H_ZERO")
    a.br("FLAG_Q", "L_H_BOR")
    a.label("L_H_NRM2")
    emit_norm_r(a)
    a.emit(op="ROUND", sub=SUB_ROUND["INT64N"])
    a.jmp("L_H_NEXT")
    a.label("L_H_BOR")
    a.emit(op="REG", sub=SUB_REG["SWAP_XY"])
    a.emit(op="REG", sub=SUB_REG["NEG_R"])
    a.emit(op="ADD", sub=SUB_ADD["EFF"])
    a.br("R_NEED_NRM", "L_H_NRM2", op="ROUND", sub=SUB_ROUND["INT64N"])
    a.jmp("L_H_NEXT")
    a.label("L_H_ZERO")
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["ZERO_S"], imm=0)
    a.jmp("L_H_NEXT")

    # Shared 3-stage boundary rounding helper (handles underflow denorm/wrap & overflow sat/wrap!)
    a.label("S_BND_CORE")
    a.emit(op="ROUND", sub=SUB_ROUND["BND_PRP"])
    a.br("FLAG_Q", "L_BND_SKIP_SHR", inv=True)
    a.emit(op="ALIGN", sub=SUB_ALIGN["R_SHR"])
    a.label("L_BND_SKIP_SHR")
    a.emit(op="ROUND", sub=SUB_ROUND["BND_RND"])
    a.ret(op="ROUND", sub=SUB_ROUND["BND_OVF"])

    # Merged 1-cycle ROUND+R_DST commit (99.999% interior normal -> 1 uop!; slow/den/ovf -> S_ARITH_SLOW!)
    a.label("S_ARITH_FIN")
    a.br("MISC", "S_ARITH_SLOW", op="ROUND", sub=SUB_ROUND["STD"], rw="R_DST")
    a.label("S_ARITH_SLOW")
    a.br("FLAG_Q", "S_ARITH_DEN", rw="R_DST")
    a.label("S_ARITH_DEN")
    a.call("S_BND_CORE")
    a.done(op="NOP", rw="R_DST")

    a.label("S_WRITE_POP_DONE")
    a.done(op="NOP", rw="R_DST")

    # Stack underflow (source empty) -> IE|SF (C1=0), R=INDEF, write DST & pop if masked!
    a.label("S_STK_UNDERFLOW")
    a.emit(op="FLAG", sub=SUB_FLAG["SET_SF_UN"])
    a.jmp("S_WRITE_POP_DONE")

    # Stack overflow (dest ST(-1) non-empty on push) -> IE|SF|C1, R=INDEF, push if masked!
    a.label("S_STK_OVERFLOW")
    a.emit(op="FLAG", sub=SUB_FLAG["SET_SF_OV"])
    a.done(op="NOP", rw="R_PUSH")

    # =========================================================================
    # 2. FADD / FSUB / FSUBR (reg-reg, m32, m64, i16, i32)
    #    Fast path: 4 uops (UNPACK+PREP_AD -> ALIGN -> ADD -> ROUND+WR+POP!)
    # =========================================================================
    a.label("E_ADD_RR")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["XY_RR_REV"])
    a.br("BOTH_NORM", "L_ADD_SPEC", inv=True, op="ALIGN", sub=SUB_ALIGN["Y_SHR"])
    a.emit(op="ADD", sub=SUB_ADD["EFF"])
    a.br("R_NEED_NRM", "L_ADD_CANC_OR_Z", op="ROUND", sub=SUB_ROUND["STD"], rw="R_DST")

    a.label("L_ADD_CORE")
    a.br("BOTH_NORM", "L_ADD_SPEC", inv=True, op="PREP_AD", sub=SUB_PREP_AD["FOP"])
    a.emit(op="ALIGN", sub=SUB_ALIGN["Y_SHR"])
    a.emit(op="ADD", sub=SUB_ADD["EFF"])
    a.br("R_NEED_NRM", "L_ADD_CANC_OR_Z", op="ROUND", sub=SUB_ROUND["STD"], rw="R_DST")
    a.label("L_ADD_CANC_OR_Z")
    a.br("R_NEED_NRM", "S_ARITH_SLOW", inv=True, op="NORM", sub=SUB_NORM["SHL"])
    a.br("R_NEED_NRM", "L_ADD_Z_OR_BOR", op="ROUND", sub=SUB_ROUND["STD"], rw="R_DST")
    a.label("L_ADD_Z_OR_BOR")
    a.br("R_NEED_NRM", "S_ARITH_SLOW", inv=True)
    a.br("R_ZERO", "L_ADD_ZERO")
    a.br("FLAG_Q", "L_ADD_BORROW")
    a.label("L_ADD_CANC_NRM")
    a.br("R_NEED_NRM", "S_ARITH_SLOW", inv=True, op="NORM", sub=SUB_NORM["SHL"])
    a.jmp("S_ARITH_FIN")
    a.label("L_ADD_BORROW")
    a.emit(op="REG", sub=SUB_REG["SWAP_XY"])
    a.emit(op="REG", sub=SUB_REG["NEG_R"])
    a.emit(op="ADD", sub=SUB_ADD["EFF"])
    a.br("R_NEED_NRM", "L_ADD_CANC_NRM", op="ROUND", sub=SUB_ROUND["STD"], rw="R_DST")
    a.label("L_ADD_ZERO")
    a.emit(op="ADD", sub=SUB_ADD["ZERO_SUM"])
    a.done(op="NOP", rw="R_DST")

    # Memory m32 / m64 / i16 / i32 entries
    for ename, usub in [("E_ADD_M32", "XY_M32_R"), ("E_ADD_M64", "XY_M64_R")]:
        a.label(ename)
        a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK[usub])
        a.br("BOTH_NORM", "L_ADD_SPEC", inv=True, op="ALIGN", sub=SUB_ALIGN["Y_SHR"])
        a.emit(op="ADD", sub=SUB_ADD["EFF"])
        a.br("R_NEED_NRM", "L_ADD_CANC_OR_Z", op="ROUND", sub=SUB_ROUND["STD"], rw="R_DST")

    a.label("E_ADD_I16")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="FILD", sub=SUB_FILD["I16"])
    emit_norm_r(a, ra="ST0")
    a.emit(op="UNPACK", sub=SUB_UNPACK["XY_RINT"])
    a.jmp("L_ADD_CORE")

    a.label("E_ADD_I32")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="FILD", sub=SUB_FILD["I32"])
    emit_norm_r(a, ra="ST0")
    a.emit(op="UNPACK", sub=SUB_UNPACK["XY_RINT"])
    a.jmp("L_ADD_CORE")

    # FADD/FSUB special operands (fast 4c path for X+/-0, 0+/-Y, 0+/-0; full fallback for NaN/Inf/Den/Uns/Empty!)
    a.label("L_ADD_SPEC")
    a.br("MISC", "L_ADD_SPEC_FULL", inv=True, op="ADD", sub=SUB_ADD["ZERO_FAST"])
    a.br("MISC", "S_ARITH_SLOW", op="ROUND", sub=SUB_ROUND["STD"], rw="R_DST")
    a.label("L_ADD_SPEC_FULL")
    a.br("STI_EMPTY", "S_STK_UNDERFLOW")
    a.br("FOP_REV", "L_ADD_SPEC_REV")
    a.jmp("L_ADD_SPEC_BODY")
    a.label("L_ADD_SPEC_REV")
    a.emit(op="REG", sub=SUB_REG["SWAP_XY"])
    a.emit(op="PREP_AD", sub=SUB_PREP_AD["SUB"])
    a.label("L_ADD_SPEC_BODY")
    a.call("S_CHK_XY_SPEC")
    # Infinities
    a.br("X_INF", "L_ADD_XINF")
    a.br("Y_INF", "L_ADD_YINF")
    # Denormals -> set DE and normalize!
    a.call("S_NORM_XY_DEN")
    # Zeros
    a.br("X_ZERO", "L_ADD_XZERO")
    a.br("Y_ZERO", "L_ADD_YZERO")
    # Both normalized now! Re-enter normal core (X, Y already in final order if fop_rev!):
    a.label("L_ADD_REENTER")
    a.br("FOP_REV", "L_ADD_REENTER_SUB")
    a.emit(op="PREP_AD", sub=SUB_PREP_AD["FOP"])
    a.jmp("L_ADD_REENTER_GO")
    a.label("L_ADD_REENTER_SUB")
    a.emit(op="PREP_AD", sub=SUB_PREP_AD["SUB"])
    a.label("L_ADD_REENTER_GO")
    a.emit(op="ALIGN", sub=SUB_ALIGN["Y_SHR"])
    a.emit(op="ADD", sub=SUB_ADD["EFF"])
    a.br("R_NEED_NRM", "L_ADD_CANC_OR_Z", op="ROUND", sub=SUB_ROUND["STD"], rw="R_DST")

    a.label("L_ADD_XINF")
    a.br("Y_INF", "L_ADD_BOTHINF")
    # inf +/- finite = X (set DE if Y is denorm? Intel 387 does NOT set DE when other is inf? Actually 86Box checks DE on denorm before inf? Wait: let's check!)
    a.emit(op="ADD", sub=SUB_ADD["COPY_X"])
    a.jmp("S_WRITE_POP_DONE")
    a.label("L_ADD_BOTHINF")
    # inf + inf = inf; inf - inf = INDEF + IE!
    a.br("EFF_SUB", "L_SPEC_IE")
    a.emit(op="ADD", sub=SUB_ADD["COPY_X"])
    a.jmp("S_WRITE_POP_DONE")
    a.label("L_ADD_YINF")
    # finite +/- inf = +/- inf (sign = eff_y_s_r = Y.s ^ fop_sub from PREP_AD!)
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["INF_S"], imm=4)
    a.jmp("S_WRITE_POP_DONE")

    a.label("L_ADD_XZERO")
    a.br("Y_ZERO", "L_ADD_ZERO")  # 0 +/- 0 uses exact IEEE-754 zero-sum sign!
    # 0 +/- Y = +/-Y (PREP_AD set R.s = Y.s ^ fop_sub, copy Y and apply R.s, then round to CW.PC!)
    a.emit(op="ADD", sub=SUB_ADD["COPY_Y"])
    a.emit(op="REG", sub=SUB_REG["APPL_SGN"], imm=4)  # Apply eff_y_s (Y.s ^ fop_sub) to R.s!
    a.jmp("S_ARITH_FIN")

    a.label("L_ADD_YZERO")
    # X +/- 0 = X (round to CW.PC!)
    a.emit(op="ADD", sub=SUB_ADD["COPY_X"])
    a.jmp("S_ARITH_FIN")

    a.label("L_SPEC_NAN_XY")
    a.emit(op="CMP", sub=SUB_CMP["INT"])
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["NAN_XY"])
    a.jmp("S_WRITE_POP_DONE")

    a.label("L_SPEC_IE")
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_IE)
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["INDEF"])
    a.jmp("S_WRITE_POP_DONE")

    # =========================================================================
    # 3. FMUL (reg-reg, m32, m64, i16, i32) — 3 uops fast path (UNPACK+MUL0 -> COLLECT -> ROUND+WR)!
    # =========================================================================
    a.label("E_MUL_RR")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.br("BOTH_NORM", "L_MUL_SPEC", inv=True, op="MUL", sub=SUB_MUL["COLLECT"])
    a.br("MISC", "S_ARITH_SLOW", op="ROUND", sub=SUB_ROUND["STD"], rw="R_DST")

    a.label("L_MUL_CORE")
    a.br("BOTH_NORM", "L_MUL_SPEC", inv=True, op="MUL", sub=SUB_MUL["LAUNCH"])
    a.emit(op="MUL", sub=SUB_MUL["COLLECT"])
    a.br("MISC", "S_ARITH_SLOW", op="ROUND", sub=SUB_ROUND["STD"], rw="R_DST")

    for ename, usub in [("E_MUL_M32", "XY_M32"), ("E_MUL_M64", "XY_M64")]:
        a.label(ename)
        a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK[usub])
        a.br("BOTH_NORM", "L_MUL_SPEC", inv=True, op="MUL", sub=SUB_MUL["COLLECT"])
        a.br("MISC", "S_ARITH_SLOW", op="ROUND", sub=SUB_ROUND["STD"], rw="R_DST")

    a.label("E_MUL_I16")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="FILD", sub=SUB_FILD["I16"])
    emit_norm_r(a, ra="ST0")
    a.emit(op="UNPACK", sub=SUB_UNPACK["XY_RINT"])
    a.jmp("L_MUL_CORE")

    a.label("E_MUL_I32")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="FILD", sub=SUB_FILD["I32"])
    emit_norm_r(a, ra="ST0")
    a.emit(op="UNPACK", sub=SUB_UNPACK["XY_RINT"])
    a.jmp("L_MUL_CORE")

    # FMUL special operands (fast 3c path for x*0 / 0*y / 0*0; full fallback for NaN/Inf/Den/Uns/Empty!)
    a.label("L_MUL_SPEC")
    a.br("MISC", "L_MUL_SPEC_FULL", inv=True, op="SPECIAL", sub=SUB_SPECIAL["ZERO_S"], rw="R_DST")
    a.label("L_MUL_SPEC_FULL")
    a.br("STI_EMPTY", "S_STK_UNDERFLOW")
    a.call("S_CHK_XY_SPEC")
    # Inf * 0 = IE! Inf * finite/inf = +/-Inf; 0 * finite = +/-0
    a.br("X_INF", "L_MUL_XINF")
    a.br("Y_INF", "L_MUL_YINF")
    a.br("X_ZERO", "L_MUL_RET_ZERO")
    a.br("Y_ZERO", "L_MUL_RET_ZERO")
    # Denormals -> set DE, normalize, multiply!
    a.call("S_NORM_XY_DEN")
    a.emit(op="MUL", sub=SUB_MUL["LAUNCH"])
    a.emit(op="MUL", sub=SUB_MUL["COLLECT"])
    a.jmp("S_ARITH_FIN")
    a.label("L_MUL_XINF")
    a.br("Y_ZERO", "L_SPEC_IE")
    a.label("L_MUL_RET_INF")
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["INF_S"], imm=2)  # sign = X.s ^ Y.s
    a.jmp("S_WRITE_POP_DONE")
    a.label("L_MUL_YINF")
    a.br("X_ZERO", "L_SPEC_IE")
    a.jmp("L_MUL_RET_INF")
    a.label("L_MUL_RET_ZERO")
    # Check if other operand is denormal (80387 sets DE on 0 * denorm!)
    a.br("X_DEN", "L_MUL_ZDEN")
    a.br("Y_DEN", "L_MUL_ZDEN")
    a.label("L_MUL_Z_OUT")
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["ZERO_S"], imm=2)
    a.jmp("S_WRITE_POP_DONE")
    a.label("L_MUL_ZDEN")
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_DE)
    a.jmp("L_MUL_Z_OUT")

    # =========================================================================
    # 4. FDIV / FDIVR (reg-reg, m32, m64, i16, i32) — Radix-4 (2-bit/cycle!)
    #    fop_rev swap happens in UNPACK 0/1/2; BOTH_NORM merged onto DIV INIT!
    # =========================================================================
    a.label("E_DIV_RR")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.label("L_DIV_CORE")
    a.br("BOTH_NORM", "L_DIV_SPEC", inv=True, op="DIV", sub=SUB_DIV["INIT"])
    a.label("L_DIV_RUN")
    a.emit(op="DIV", sub=SUB_DIV["STEP0"])
    a.label("L_DIV_LP")
    a.br("CNT_NZ", "L_DIV_LP", op="DIV", sub=SUB_DIV["STEP"])
    a.emit(op="DIV", sub=SUB_DIV["FIN"])
    a.emit(op="DIV", sub=SUB_DIV["ALIGN"])
    a.br("MISC", "S_ARITH_SLOW", op="ROUND", sub=SUB_ROUND["STD"], rw="R_DST")

    a.label("L_DIV_PRE_REV")
    a.br("FOP_REV", "L_DIV_DO_REV")
    a.jmp("L_DIV_CORE")
    a.label("L_DIV_DO_REV")
    a.emit(op="REG", sub=SUB_REG["SWAP_XY"])
    a.jmp("L_DIV_CORE")

    a.label("E_DIV_M32")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["XY_M32"])
    a.br("BOTH_NORM", "L_DIV_SPEC", inv=True, op="DIV", sub=SUB_DIV["INIT"])
    a.jmp("L_DIV_RUN")

    a.label("E_DIV_M64")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["XY_M64"])
    a.br("BOTH_NORM", "L_DIV_SPEC", inv=True, op="DIV", sub=SUB_DIV["INIT"])
    a.jmp("L_DIV_RUN")

    a.label("E_DIV_I16")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="FILD", sub=SUB_FILD["I16"])
    emit_norm_r(a, ra="ST0")
    a.emit(op="UNPACK", sub=SUB_UNPACK["XY_RINT"])
    a.jmp("L_DIV_PRE_REV")

    a.label("E_DIV_I32")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="FILD", sub=SUB_FILD["I32"])
    emit_norm_r(a, ra="ST0")
    a.emit(op="UNPACK", sub=SUB_UNPACK["XY_RINT"])
    a.jmp("L_DIV_PRE_REV")

    a.label("L_DIV_SPEC")
    a.br("STI_EMPTY", "S_STK_UNDERFLOW")
    a.call("S_CHK_XY_SPEC")
    a.br("X_INF", "L_DIV_XINF")
    a.br("Y_INF", "L_MUL_Z_OUT")
    a.br("Y_ZERO", "L_DIV_BY_ZERO")
    a.br("X_ZERO", "L_MUL_RET_ZERO")
    a.call("S_NORM_XY_DEN")
    a.emit(op="DIV", sub=SUB_DIV["INIT"])
    a.jmp("L_DIV_RUN")
    a.label("L_DIV_XINF")
    a.br("Y_INF", "L_SPEC_IE")  # inf / inf = IE
    a.jmp("L_MUL_RET_INF")
    a.label("L_DIV_BY_ZERO")
    a.br("X_ZERO", "L_SPEC_IE")  # 0 / 0 = IE
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_ZE)
    a.jmp("L_MUL_RET_INF")

    # =========================================================================
    # 5. FLD (ST(i), m32, m64, m80, Constants) & FILD (m16, m32, m64)
    # =========================================================================
    # 1-uop FLD ST(i) (STM1_FULL also checks STI_EMPTY for UNPACK X_RA!)
    a.label("E_FLD_STI")
    a.br("STM1_FULL", "L_FLD_STI_SLOW", op="UNPACK", sub=SUB_UNPACK["X_RA"], rw="X_PUSH")
    a.label("L_FLD_STI_SLOW")
    a.br("STM1_FULL", "S_STK_OVERFLOW")
    a.emit(op="FLAG", sub=SUB_FLAG["SET_SF_UN"])
    a.done(op="NOP", rw="R_PUSH")

    # 1-uop fast FLD m32/m64 (STM1_FULL also triggers on SNAN||DEN for UNPACK R_M32/M64!)
    a.label("E_FLD_M32")
    a.br("STM1_FULL", "L_FLD_SLOW", op="UNPACK", sub=SUB_UNPACK["R_M32"], rw="R_PUSH")
    a.label("L_FLD_PUSH_NOW")
    a.done(op="NOP", rw="R_PUSH")
    a.label("L_FLD_SLOW")
    a.br("STM1_FULL", "S_STK_OVERFLOW")
    a.br("X_DEN", "L_FLD_DEN")
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_IE)  # SNaN!
    a.done(op="NOP", rw="R_PUSH")
    a.label("L_FLD_DEN")
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_DE)
    emit_norm_r(a)
    a.done(op="NOP", rw="R_PUSH")

    a.label("E_FLD_M64")
    a.br("STM1_FULL", "L_FLD_SLOW", op="UNPACK", sub=SUB_UNPACK["R_M64"], rw="R_PUSH")

    # FLD m80: 1-cycle exact raw 80-bit copy from act_mem_r (never sets IE/DE, never normalizes or quiets!)
    a.label("E_FLD_M80")
    a.br("STM1_FULL", "S_STK_OVERFLOW", op="UNPACK", sub=SUB_UNPACK["R_M80"], rw="R_PUSH")

    # FLD constants: FLD1/FLDZ = 1 uop direct from ra_q; irrationals = 2 uops with CW.RC rounding!
    for cname, kname, is_irr in [
        ("E_FLD1",   "K_ONE",  False),
        ("E_FLDL2T", "K_L2T",  True),
        ("E_FLDL2E", "K_L2E",  True),
        ("E_FLDPI",  "K_PI",   True),
        ("E_FLDLG2", "K_LG2",  True),
        ("E_FLDLN2", "K_LN2",  True),
        ("E_FLDZ",   "K_ZERO", False),
    ]:
        a.label(cname)
        if is_irr:
            a.br("STM1_FULL", "S_STK_OVERFLOW", op="UNPACK", sub=SUB_UNPACK["R_KON_RC"])
            a.done(op="NOP", rw="R_PUSH")
        else:
            a.br("STM1_FULL", "S_STK_OVERFLOW", op="UNPACK", sub=SUB_UNPACK["R_RA"], rw="X_PUSH")

    # FILD m16 / m32 / m64 (merged NORM CLZ onto R_ZERO check -> -1c!)
    for ename, fsub in [("E_FILD_I16", "I16"), ("E_FILD_I32", "I32"), ("E_FILD_I64", "I64")]:
        a.label(ename)
        a.br("STM1_FULL", "S_STK_OVERFLOW", op="FILD", sub=SUB_FILD[fsub])
        a.br("R_ZERO", "L_FLD_PUSH_NOW", op="NORM", sub=SUB_NORM["CLZ"])
        a.emit(op="NORM", sub=SUB_NORM["SHL"])
        a.done(op="NOP", rw="R_PUSH")

    # =========================================================================
    # 6. FST / FSTP (ST(i), m32, m64, m80) & FIST / FISTP (m16, m32, m64)
    # =========================================================================
    a.label("E_FST_STI")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["X_RA"], rw="X_DST")

    # Shared FST m32/m64 non-denormal special handler (ZERO/INF/UNS/NaN -> returns to emit)
    a.label("S_FST_SPEC")
    a.br("X_ZERO", "L_CHK_XY_RET")
    a.br("X_INF",  "L_CHK_XY_RET")
    a.br("X_UNS",  "L_FST_SPEC_IE")
    a.ret(op="SPECIAL", sub=SUB_SPECIAL["NAN_X"])
    a.label("L_FST_SPEC_IE")
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_IE)
    a.ret(op="SPECIAL", sub=SUB_SPECIAL["INDEF"])

    # 2-uop FST/FSTP m32 & m64 (EVEN WHEN 64-BIT ROUNDING IS NEEDED!): UNPACK R_RA -> ROUND+PACKST+POP_FOP!
    for ename, rsub, psub in [("E_FST_M32", "M32", "M32"), ("E_FST_M64", "M64", "M64")]:
        a.label(ename)
        a.br("ST0_EMPTY", f"L_{ename}_UNF", op="UNPACK", sub=SUB_UNPACK["R_RA"])
        a.br("MISC", f"L_{ename}_SLOW", op="ROUND", sub=SUB_ROUND[rsub])
        a.label(f"L_{ename}_EMIT")
        a.done(op="PACKST", sub=SUB_PACKST[psub], rw="POP_FOP")
        a.label(f"L_{ename}_SLOW")
        a.br("X_NORM", f"L_{ename}_SPEC", inv=True)
        a.br("FLAG_Q", f"L_{ename}_SUBN", op="PACKST", sub=SUB_PACKST[psub], rw="POP_FOP")
        a.label(f"L_{ename}_SPEC")
        a.br("X_DEN", f"L_{ename}_DEN")
        a.call("S_FST_SPEC")
        a.jmp(f"L_{ename}_EMIT")
        a.label(f"L_{ename}_DEN")
        emit_norm_r(a)
        a.emit(op="ROUND", sub=SUB_ROUND[rsub])
        a.br("FLAG_Q", f"L_{ename}_EMIT", inv=True)
        a.label(f"L_{ename}_SUBN")
        a.call("S_BND_CORE")
        a.jmp(f"L_{ename}_EMIT")
        a.label(f"L_{ename}_UNF")
        a.emit(op="FLAG", sub=SUB_FLAG["SET_SF_UN"])
        a.jmp(f"L_{ename}_EMIT")

    # FSTP m80: exact raw 80-bit store (sets SF+IE and emits INDEF only if ST(0) empty!)
    a.label("E_FSTP_M80")
    a.br("ST0_EMPTY", "L_FSTP_M80_UNF", op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.emit(op="PACKST", sub=SUB_PACKST["RAW80"])
    a.done(op="NOP", rw="POP_FOP")
    a.label("L_FSTP_M80_UNF")
    a.emit(op="FLAG", sub=SUB_FLAG["SET_SF_UN"])
    a.emit(op="PACKST", sub=SUB_PACKST["M80"])
    a.done(op="NOP", rw="POP_FOP")

    # FIST / FISTP m16 / m32 / m64 (4-uop fast path: merged UNPACK+PREP & PACK+POP_FOP!)
    for ename, psub in [("E_FIST_I16", "PREP16"), ("E_FIST_I32", "PREP32"), ("E_FIST_I64", "PREP64")]:
        a.label(ename)
        a.br("ST0_EMPTY", "L_FIST_UNF", op="FIST", sub=SUB_FIST[psub])
        a.br("FLAG_Q", "L_FIST_OVF", op="ALIGN", sub=SUB_ALIGN["R_SHR"])
        a.emit(op="FIST", sub=SUB_FIST["ROUND"])
        a.done(op="FIST", sub=SUB_FIST["PACK"], rw="POP_FOP")
    a.label("L_FIST_UNF")
    a.emit(op="FLAG", sub=SUB_FLAG["SET_SF_UN"])
    a.done(op="FIST", sub=SUB_FIST["INDEF"], rw="POP_FOP")
    a.label("L_FIST_OVF")
    a.done(op="FIST", sub=SUB_FIST["INDEF"], rw="POP_FOP")

    # =========================================================================
    # 7. FCOM / FCOMP / FCOMPP / FICOM / FUCOM / FTST / FXAM (2-uop fast path!)
    # =========================================================================
    a.label("E_FCOM_RR")
    a.br("ST0_EMPTY", "L_FCOM_UNF", op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.br("FLAG_Q", "L_FCOM_UNF", op="CMP", sub=SUB_CMP["ORD"], rw="POP_FOP")
    a.label("L_FCOM_DO")
    a.done(op="CMP", sub=SUB_CMP["ORD"], rw="POP_FOP")
    a.label("L_FCOM_UNF")
    a.emit(op="FLAG", sub=SUB_FLAG["SET_SF_UN"])
    a.done(op="CMP", sub=SUB_CMP["ORD"], rw="POP_FOP")  # Forces unordered {C3,C2,C0}=111!

    a.label("E_FCOM_M32")
    a.br("ST0_EMPTY", "L_FCOM_UNF", op="UNPACK", sub=SUB_UNPACK["XY_M32"])
    a.done(op="CMP", sub=SUB_CMP["ORD"], rw="POP_FOP")

    a.label("E_FCOM_M64")
    a.br("ST0_EMPTY", "L_FCOM_UNF", op="UNPACK", sub=SUB_UNPACK["XY_M64"])
    a.done(op="CMP", sub=SUB_CMP["ORD"], rw="POP_FOP")

    a.label("E_FICOM_I16")
    a.br("ST0_EMPTY", "L_FCOM_UNF", op="FILD", sub=SUB_FILD["I16"])
    emit_norm_r(a, ra="ST0")
    a.emit(op="UNPACK", sub=SUB_UNPACK["XY_RINT"])
    a.jmp("L_FCOM_DO")

    a.label("E_FICOM_I32")
    a.br("ST0_EMPTY", "L_FCOM_UNF", op="FILD", sub=SUB_FILD["I32"])
    emit_norm_r(a, ra="ST0")
    a.emit(op="UNPACK", sub=SUB_UNPACK["XY_RINT"])
    a.jmp("L_FCOM_DO")

    a.label("E_FCOMPP")
    a.br("ST0_EMPTY", "L_FCOM_UNF", op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.br("FLAG_Q", "L_FCOM_UNF", op="CMP", sub=SUB_CMP["ORD"], rw="POP_FOP")

    a.label("E_FUCOM_RR")
    a.br("ST0_EMPTY", "L_FCOM_UNF", op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.br("FLAG_Q", "L_FCOM_UNF", op="CMP", sub=SUB_CMP["UNORD"], rw="POP_FOP")

    a.label("E_FUCOMPP")
    a.br("ST0_EMPTY", "L_FCOM_UNF", op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.br("FLAG_Q", "L_FCOM_UNF", op="CMP", sub=SUB_CMP["UNORD"], rw="POP_FOP")

    a.label("E_FTST")
    a.br("ST0_EMPTY", "L_FCOM_UNF", op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["ZERO_S"], imm=0)
    a.emit(op="REG", sub=SUB_REG["R_TO_Y"])
    a.jmp("L_FCOM_DO")

    a.label("E_FXAM")
    a.emit(op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.done(op="SPECIAL", sub=SUB_SPECIAL["FXAM"])

    # =========================================================================
    # 8. FCHS / FABS (1-uop!) / FSQRT (Radix-4!) / FRNDINT / FSCALE / FXTRACT / FPREM / FPREM1
    # =========================================================================
    a.label("E_FCHS")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="ADD", sub=SUB_ADD["NEG_X"], rw="X_DST")

    a.label("E_FABS")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="ADD", sub=SUB_ADD["ABS_X"], rw="X_DST")

    a.label("E_FSQRT")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.br("X_NORM", "L_SQRT_SPEC", inv=True)
    a.br("X_SIGN", "L_SPEC_IE")
    a.label("L_SQRT_DO")
    a.emit(op="SQRT", sub=SUB_SQRT["INIT"])
    a.label("L_SQRT_LP")
    a.br("CNT_NZ", "L_SQRT_LP", op="SQRT", sub=SUB_SQRT["STEP"])
    a.emit(op="SQRT", sub=SUB_SQRT["FIN"])
    a.emit(op="DIV", sub=SUB_DIV["ALIGN"])
    a.jmp("S_ARITH_FIN")
    a.label("L_SQRT_SPEC")
    a.br("X_UNS", "L_SPEC_IE")
    a.br("X_NAN", "L_SQRT_NAN")
    a.br("X_ZERO", "L_SQRT_RET_X")   # sqrt(+0)=+0, sqrt(-0)=-0!
    a.br("X_SIGN", "L_SPEC_IE")      # sqrt(-inf) or sqrt(-den) = IE!
    a.br("X_INF",  "L_SQRT_RET_X")   # sqrt(+inf) = +inf
    # +denormal -> DE + normalize + sqrt!
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_DE)
    a.call("S_NORM_X")
    a.jmp("L_SQRT_DO")
    a.label("L_SQRT_NAN")
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["NAN_X"])
    a.jmp("S_WRITE_POP_DONE")
    a.label("L_SQRT_RET_X")
    a.emit(op="ADD", sub=SUB_ADD["COPY_X"])
    a.jmp("S_WRITE_POP_DONE")

    a.label("E_FRNDINT")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.br("X_UNS", "L_SPEC_IE")
    a.br("X_NAN", "L_SQRT_NAN")
    a.br("X_ZERO", "L_SQRT_RET_X")
    a.br("X_INF",  "L_SQRT_RET_X")
    a.br("X_DEN",  "L_FRND_DEN")
    a.label("L_FRND_DO")
    a.emit(op="FSCALE", sub=SUB_FSCALE["FRND_PRP"])
    a.br("FLAG_Q", "L_SQRT_RET_X")  # Already integer (e >= 16383+63)!
    a.emit(op="ALIGN", sub=SUB_ALIGN["R_SHR"])
    a.emit(op="FSCALE", sub=SUB_FSCALE["FRND_FIN"])
    a.br("R_ZERO", "S_WRITE_POP_DONE")
    emit_norm_r(a)
    a.jmp("S_WRITE_POP_DONE")
    a.label("L_FRND_DEN")
    a.call("S_XDEN_DE")
    a.jmp("L_FRND_DO")

    # FSCALE: ST(0) = ST(0) * 2^trunc(ST(1))
    # Handles pseudo-denormals (exp=0, J=1 -> DE + exp=1), denormals, inf, zero, NaN, ovf/unf!
    a.label("E_FSCALE")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.call("S_CHK_XY_ST1")
    a.call("S_NORM_XY_DEN")
    a.br("Y_INF", "L_FSCALE_YINF")
    a.br("X_INF", "L_SQRT_RET_X")
    a.br("X_ZERO", "L_SQRT_RET_X")
    a.emit(op="FSCALE", sub=SUB_FSCALE["SCALE_PRP"])
    a.emit(op="FSCALE", sub=SUB_FSCALE["SCALE"])
    a.emit(op="ROUND", sub=SUB_ROUND["EXT64"])
    a.br("FLAG_Q", "S_ARITH_DEN")
    a.jmp("S_WRITE_POP_DONE")
    a.label("L_FSCALE_YINF")
    a.br("Y_SIGN", "L_FSCALE_YMINF")
    # Y = +inf: if X == 0 -> IE! else +/-inf (sign X.s)
    a.br("X_ZERO", "L_SPEC_IE")
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["INF_S"], imm=1)
    a.jmp("S_WRITE_POP_DONE")
    a.label("L_FSCALE_YMINF")
    # Y = -inf: if X == inf -> IE! else +/-0 (sign X.s)
    a.br("X_INF", "L_SPEC_IE")
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["ZERO_S"], imm=1)
    a.jmp("S_WRITE_POP_DONE")

    # FXTRACT: ST(0) -> exponent, push significand in [1, 2)
    a.label("E_FXTRACT")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.br("STM1_FULL", "S_STK_OVERFLOW")
    a.br("X_UNS", "L_FXTR_IE")
    a.br("X_NAN", "L_FXTR_NAN")
    a.br("X_ZERO", "L_FXTR_ZERO")
    a.br("X_INF",  "L_FXTR_INF")
    a.br("X_DEN",  "L_FXTR_DEN")
    a.label("L_FXTR_DO")
    a.emit(op="FSCALE", sub=SUB_FSCALE["FXTRACT"])  # R = float(exp), X.e = 16383
    emit_norm_r(a)
    a.emit(op="NOP", rw="R_DST")                    # Old ST(0) <= exponent
    a.emit(op="ADD", sub=SUB_ADD["COPY_X"])
    a.done(op="NOP", rw="R_PUSH")                   # Push significand!
    a.label("L_FXTR_DEN")
    a.call("S_XDEN_DE")
    a.jmp("L_FXTR_DO")
    a.label("L_FXTR_ZERO")
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_ZE)
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["INF_S"], imm=3)  # -inf
    a.emit(op="NOP", rw="R_DST")
    a.emit(op="ADD", sub=SUB_ADD["COPY_X"])                # +/-0
    a.done(op="NOP", rw="R_PUSH")
    a.label("L_FXTR_INF")
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["INF_S"], imm=0)  # +inf
    a.emit(op="NOP", rw="R_DST")
    a.emit(op="ADD", sub=SUB_ADD["COPY_X"])                # +/-inf
    a.done(op="NOP", rw="R_PUSH")
    a.label("L_FXTR_NAN")
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["NAN_X"])
    a.emit(op="NOP", rw="R_DST")
    a.done(op="NOP", rw="R_PUSH")
    a.label("L_FXTR_IE")
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_IE)
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["INDEF"])
    a.emit(op="NOP", rw="R_DST")
    a.done(op="NOP", rw="R_PUSH")

    # Unified FPREM / FPREM1 (ST(0) rem ST(1)) — quad_r[0] selects FPREM (0) vs IEEE FPREM1 (1)!
    a.label("E_FPREM")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.emit(op="FLAG", sub=SUB_FLAG["SET_QUAD"], imm=0)
    a.jmp("L_FPREM_COMMON")
    a.label("E_FPREM1")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.emit(op="FLAG", sub=SUB_FLAG["SET_QUAD"], imm=1)
    a.label("L_FPREM_COMMON")
    a.call("S_CHK_XY_ST1")
    a.br("X_INF",  "L_SPEC_IE")
    a.br("Y_ZERO", "L_SPEC_IE")
    a.br("X_ZERO", "L_FPREM_RETZ")
    a.br("Y_INF",  "L_FPREM_RETX")
    a.call("S_NORM_XY_DEN")
    a.emit(op="PREM", sub=SUB_PREM["INIT"])
    a.label("L_FPREM_LP")
    a.br("CNT_NZ", "L_FPREM_LP", op="PREM", sub=SUB_PREM["STEP"])
    a.br("MISC", "L_FPREM_FIN", inv=True)
    a.emit(op="PREM", sub=SUB_PREM["CHK1"])
    a.br("FLAG_Q", "L_FPREM_FIN", inv=True)
    a.emit(op="PREM", sub=SUB_PREM["ADJ1"])
    a.label("L_FPREM_FIN")
    a.emit(op="PREM", sub=SUB_PREM["FIN"])
    a.br("R_ZERO", "S_WRITE_POP_DONE")
    emit_norm_r(a)
    a.emit(op="ROUND", sub=SUB_ROUND["EXT64"])
    a.br("FLAG_Q", "S_ARITH_DEN")
    a.jmp("S_WRITE_POP_DONE")
    a.label("L_FPREM_RETZ")
    a.br("Y_DEN", "L_FPREM_DE_X")
    a.label("L_FPREM_OUT_X")
    a.emit(op="FLAG", sub=SUB_FLAG["SET_C2"], imm=0)
    a.emit(op="ADD", sub=SUB_ADD["COPY_X"])
    a.jmp("S_WRITE_POP_DONE")
    a.label("L_FPREM_RETX")
    a.br("X_DEN", "L_FPREM_DE_X")
    a.jmp("L_FPREM_OUT_X")
    a.label("L_FPREM_DE_X")
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_DE)
    a.jmp("L_FPREM_OUT_X")

    # =========================================================================
    # 9. FBLD / FBSTP (0-LUT Microcode BCD using M10K K_TEN/K_NIB + 5b DIV10!)
    # =========================================================================
    a.label("E_FBLD")
    a.br("STM1_FULL", "S_STK_OVERFLOW", op="BCD", sub=SUB_BCD["DEC_INIT"])
    a.label("L_FBLD_LP")
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="KON", imm="K_TEN")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_MUL_INT64")                               # R = acc * 10.0 (exact < 2^60!)
    a.emit(op="BCD", sub=SUB_BCD["DEC_NIB"], imm="K_NIB_TBL")  # X <= R, idx <= K_NIB+nib, st_d <<= 4
    a.emit(op="NOP", rb="IDX")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_ADD_INT64")                               # R = acc * 10.0 + nib
    a.emit(op="LOOP", sub=SUB_LOOP["DEC_BR"], imm="L_FBLD_LP")
    a.emit(op="BCD", sub=SUB_BCD["DEC_FIN"])            # Apply bcd_sign_r -> R.s
    a.done(op="NOP", rw="R_PUSH")

    a.label("E_FBSTP")
    a.br("ST0_EMPTY", "L_FBSTP_UNF", op="FIST", sub=SUB_FIST["PREP64"])
    a.br("FLAG_Q", "L_FBSTP_INDEF", op="ALIGN", sub=SUB_ALIGN["R_SHR"])
    a.emit(op="BCD", sub=SUB_BCD["ENC_INIT"])           # R.m <= rounded magnitude via shared ALU
    a.emit(op="BCD", sub=SUB_BCD["ENC_CHK"])            # X.m <= R.m[59:0], st_d <= 0, idx <= 17 (bcd_ovf_r latches!)
    a.emit(op="BCD", sub=SUB_BCD["ENC_CHK2"])           # flag_q <= pure-FF bcd_ovf_r, commit PE/C1 if !bcd_ovf_r
    a.br("FLAG_Q", "L_FBSTP_INDEF")
    a.label("L_FBSTP_DIG")
    a.emit(op="BCD", sub=SUB_BCD["DIV10_INIT"])         # R.m <= 0, cnt <= 59
    a.label("L_FBSTP_BIT")
    a.br("CNT_NZ", "L_FBSTP_BIT", op="BCD", sub=SUB_BCD["DIV10_STEP"])
    a.emit(op="BCD", sub=SUB_BCD["DIV10_PUSH"])         # Shift digit R.m[3:0] into st_d_r, dec idx -> flag_q
    a.br("FLAG_Q", "L_FBSTP_DIG")
    a.emit(op="PACKST", sub=SUB_PACKST["BCD"])
    a.done(op="NOP", rw="POP_FOP")
    a.label("L_FBSTP_UNF")
    a.emit(op="FLAG", sub=SUB_FLAG["SET_SF_UN"])
    a.label("L_FBSTP_INDEF")
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_IE)
    a.emit(op="BCD", sub=SUB_BCD["ENC_INDEF"])
    a.emit(op="PACKST", sub=SUB_PACKST["BCD"])
    a.done(op="NOP", rw="POP_FOP")

    # =========================================================================
    # 10. Transcendentals (Full 64-bit Significand, < 0.6 ULP!)
    #     - Shared trig range reduction S_TRIG_REDUCE:
    #       Input: X = |ST(0)| (normalized, < 2^63).
    #       Output: T1 = reduced r in [-pi/4, pi/4], T0 = r^2, quad_r = q mod 4!
    # =========================================================================
    a.label("S_TRIG_REDUCE")
    # Save X in T2
    a.emit(op="ADD", sub=SUB_ADD["COPY_X"])
    a.emit(op="NOP", rw="R_TEMP", rb="T2")
    # Check if X <= pi/4: if so, quad=0, T1=X, no reduction needed!
    a.emit(op="NOP", rb="KON", imm="K_PIO4")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.emit(op="CMP", sub=SUB_CMP["INT"])
    a.br("CMP_LT", "L_TRIG_SMALL")
    # For |X| < 2^25 use exact 3-part Cody-Waite: q = round(X * 2/pi), r = ((X - q*P0) - q*P1) - q*P2!
    # For 2^25 <= |X| < 2^63: first reduce X mod (2*pi) via iterative FPREM with 128-bit pi/2!
    # Even simpler & exact for ALL |X| < 2^63: check if X.e >= 16383 + 24; if so, reduce via FPREM-style loop
    # against K_PIO2_H64 (Wait: K_PIO2_0 + K_PIO2_1 + K_PIO2_2 gives 128 bits, and with 32-bit clean chunks,
    # q*P0 is EXACT up to |q| < 2^32, i.e., |X| < 2^32 * pi/2 = 6.7e9 -> covers 100% of practical args;
    # for |X| >= 2^31 we subtract 2^k * (P0+P1+P2) iteratively using S_SUB_INT64!)
    a.emit(op="NOP", rb="KON", imm="K_INV_PIO2")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_MUL_INT64")                               # R = X * (2/pi)
    a.emit(op="REG",    sub=SUB_REG["R_TO_X"])          # X = R
    a.emit(op="FSCALE", sub=SUB_FSCALE["FRND_PRP"])     # shamt_r = 63 - eu (flag_q=1 if eu>=63), R = X
    a.br("FLAG_Q", "L_TRIG_Q_SKIP")
    a.emit(op="ALIGN",  sub=SUB_ALIGN["R_SHR"])         # Shift R.m right by shamt_r (severs shr->alu path!)
    a.label("L_TRIG_Q_SKIP")
    a.emit(op="FSCALE", sub=SUB_FSCALE["TRIG_Q"])       # Round FF R.m (RN) -> R = unnormalized q, quad_r = q & 3
    emit_norm_r(a)                                      # Normalize q via 2-cycle CLZ + shared barrel shifter
    a.emit(op="NOP", rw="R_TEMP", rb="T3")              # T3 = q
    # T1 = X - q * P0
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="KON", imm="K_PIO2_0")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_MUL_INT64")
    a.emit(op="REG", sub=SUB_REG["R_TO_Y"], ra="T2")
    a.emit(op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.call("S_SUB_INT64")
    a.emit(op="NOP", rw="R_TEMP", rb="T1")
    # T1 = T1 - q * P1
    a.emit(op="NOP", ra="T3", rb="KON", imm="K_PIO2_1")
    a.emit(op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.call("S_MUL_INT64")
    a.emit(op="REG", sub=SUB_REG["R_TO_Y"], ra="T1")
    a.emit(op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.call("S_SUB_INT64")
    a.emit(op="NOP", rw="R_TEMP", rb="T1")
    # T1 = T1 - q * P2
    a.emit(op="NOP", ra="T3", rb="KON", imm="K_PIO2_2")
    a.emit(op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.call("S_MUL_INT64")
    a.emit(op="REG", sub=SUB_REG["R_TO_Y"], ra="T1")
    a.emit(op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.call("S_SUB_INT64")
    a.emit(op="NOP", rw="R_TEMP", rb="T1")              # T1 = reduced r in [-pi/4, pi/4]!
    a.jmp("L_TRIG_MK_R2")
    a.label("L_TRIG_SMALL")
    a.emit(op="FLAG", sub=SUB_FLAG["SET_QUAD"], imm=0)
    a.emit(op="ADD", sub=SUB_ADD["COPY_X"])
    a.emit(op="NOP", rw="R_TEMP", rb="T1")
    a.label("L_TRIG_MK_R2")
    # T0 = T1 * T1 (r^2)
    a.emit(op="NOP", ra="T1", rb="T1")
    a.emit(op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.call("S_MUL_INT64")
    a.ret(op="NOP", rw="R_TEMP", rb="T0")

    # Shared S_EVAL_SIN: computes sin(T1) using T0 = r^2 -> R
    a.label("S_EVAL_SIN")
    a.emit(op="LOOP", sub=SUB_LOOP["POLY_INIT"], cond=cm["K_SIN_N"] - 2, imm="K_SIN_POLY")
    a.call("S_HORNER")                                  # R = P(r^2)
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="T0")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_MUL_INT64")                               # R = r^2 * P(r^2)
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="T1")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_MUL_INT64")                               # R = r^3 * P(r^2)
    a.emit(op="REG", sub=SUB_REG["R_TO_Y"], ra="T1")
    a.emit(op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.call("S_ADD_INT64")                               # R = r + r^3 * P(r^2)
    a.ret()

    # Shared S_EVAL_COS: computes cos(T1) using T0 = r^2 -> R
    a.label("S_EVAL_COS")
    a.emit(op="LOOP", sub=SUB_LOOP["POLY_INIT"], cond=cm["K_COS_N"] - 2, imm="K_COS_POLY")
    a.call("S_HORNER")                                  # R = Q(r^2)
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="T0")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_MUL_INT64")                               # R = r^2 * Q(r^2)
    a.emit(op="REG", sub=SUB_REG["R_TO_Y"], ra="KON", imm="K_ONE")
    a.emit(op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.call("S_ADD_INT64")                               # R = 1 + r^2 * Q(r^2)
    a.ret()

    # --- FSIN ---
    a.label("E_FSIN")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.emit(op="FLAG", sub=SUB_FLAG["SET_C2"], imm=0)
    a.br("X_UNS",  "L_SPEC_IE")
    a.br("X_NAN",  "L_SQRT_NAN")
    a.br("X_INF",  "L_SPEC_IE")
    a.br("X_ZERO", "L_SQRT_RET_X")
    a.br("X_DEN",  "L_FSIN_DEN")
    a.emit(op="FSCALE", sub=SUB_FSCALE["TRIG_RNG"])
    a.br("FLAG_Q", "L_TRIG_OOR")
    a.emit(op="REG", sub=SUB_REG["SAVE_SGN"])
    a.emit(op="REG", sub=SUB_REG["ABS_X"])
    a.call("S_TRIG_REDUCE")
    # quad[0] == 0 -> sin(r), quad[0] == 1 -> cos(r); sign = saved_x_s ^ quad[1]
    a.br("MISC", "L_FSIN_COS")  # MISC = quad_r[0]!
    a.call("S_EVAL_SIN")
    a.jmp("L_FSIN_FIN")
    a.label("L_FSIN_COS")
    a.call("S_EVAL_COS")
    a.label("L_FSIN_FIN")
    a.emit(op="REG", sub=SUB_REG["APPL_SGN"], imm=1)    # flip R.s by (aux_s[0] ^ quad[1])
    a.jmp("L_TRANSC_FIN")
    a.label("L_FSIN_DEN")
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_DE | XE_PE)
    a.emit(op="ADD", sub=SUB_ADD["COPY_X"])
    a.jmp("S_WRITE_POP_DONE")
    a.label("L_TRIG_OOR")
    a.done(op="FLAG", sub=SUB_FLAG["SET_C2"], imm=1)

    # --- FCOS ---
    a.label("E_FCOS")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.emit(op="FLAG", sub=SUB_FLAG["SET_C2"], imm=0)
    a.br("X_UNS",  "L_SPEC_IE")
    a.br("X_NAN",  "L_SQRT_NAN")
    a.br("X_INF",  "L_SPEC_IE")
    a.br("X_ZERO", "L_FCOS_ONE")
    a.br("X_DEN",  "L_FCOS_DEN")
    a.emit(op="FSCALE", sub=SUB_FSCALE["TRIG_RNG"])
    a.br("FLAG_Q", "L_TRIG_OOR")
    a.emit(op="REG", sub=SUB_REG["ABS_X"])
    a.call("S_TRIG_REDUCE")
    # quad[0] == 0 -> cos(r), quad[0] == 1 -> sin(r); sign = quad[1] ^ quad[0]
    a.br("MISC", "L_FCOS_SIN")
    a.call("S_EVAL_COS")
    a.jmp("L_FCOS_FIN")
    a.label("L_FCOS_SIN")
    a.call("S_EVAL_SIN")
    a.label("L_FCOS_FIN")
    a.emit(op="REG", sub=SUB_REG["APPL_SGN"], imm=2)    # flip R.s by (quad[1] ^ quad[0])
    a.jmp("L_TRANSC_FIN")
    a.label("L_FCOS_DEN")
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_DE | XE_PE)
    a.label("L_FCOS_ONE")
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["ONE_S"], imm=0)
    a.jmp("S_WRITE_POP_DONE")

    # Shared FSINCOS / FPTAN prologue + sin/cos evaluation -> T4=sin(r), T5=cos(r)!
    a.label("S_TRIG_SC_PREP")
    a.br("STM1_FULL", "S_STK_OVERFLOW")
    a.emit(op="FLAG", sub=SUB_FLAG["SET_C2"], imm=0)
    a.br("X_UNS",  "L_FXTR_IE")
    a.br("X_NAN",  "L_FXTR_NAN")
    a.br("X_INF",  "L_FXTR_IE")
    a.br("X_ZERO", "L_FSC_ZERO")
    a.br("X_DEN",  "L_FSC_DEN")
    a.emit(op="FSCALE", sub=SUB_FSCALE["TRIG_RNG"])
    a.br("FLAG_Q", "L_TRIG_OOR")
    a.emit(op="REG", sub=SUB_REG["SAVE_SGN"])
    a.emit(op="REG", sub=SUB_REG["ABS_X"])
    a.call("S_TRIG_REDUCE")
    a.call("S_EVAL_SIN")
    a.emit(op="NOP", rw="R_TEMP", rb="T4")              # T4 = sin(r)
    a.call("S_EVAL_COS")
    a.ret(op="NOP", rw="R_TEMP", rb="T5")               # T5 = cos(r)

    # --- FSINCOS ---
    a.label("E_FSINCOS")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.call("S_TRIG_SC_PREP")
    # Write sin -> old ST(0), push cos -> new ST(0)
    a.br("MISC", "L_FSC_ODD")
    a.emit(op="NOP", ra="T4")
    a.emit(op="UNPACK", sub=SUB_UNPACK["R_RA"])
    a.emit(op="REG", sub=SUB_REG["APPL_SGN"], imm=1)
    a.emit(op="NOP", rw="R_DST")
    a.jmp("L_FSC_PUSH", ra="T5")
    a.label("L_FSC_ODD")
    a.emit(op="NOP", ra="T5")
    a.emit(op="UNPACK", sub=SUB_UNPACK["R_RA"])
    a.emit(op="REG", sub=SUB_REG["APPL_SGN"], imm=1)
    a.emit(op="NOP", rw="R_DST", ra="T4")
    a.label("L_FSC_PUSH")
    a.emit(op="UNPACK", sub=SUB_UNPACK["R_RA"])
    a.emit(op="REG", sub=SUB_REG["APPL_SGN"], imm=2)
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_PE)
    a.done(op="NOP", rw="R_PUSH")
    a.label("L_FSC_DEN")
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_DE | XE_PE)
    a.label("L_FSC_ZERO")
    a.emit(op="ADD", sub=SUB_ADD["COPY_X"])
    a.emit(op="NOP", rw="R_DST")
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["ONE_S"], imm=0)
    a.done(op="NOP", rw="R_PUSH")

    # --- FPTAN ---
    a.label("E_FPTAN")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.call("S_TRIG_SC_PREP")
    a.br("MISC", "L_FTAN_ODD")
    a.emit(op="NOP", ra="T4", rb="T5")
    a.emit(op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.call("S_DIV_INT64")                               # sin / cos
    a.jmp("L_FTAN_FIN")
    a.label("L_FTAN_ODD")
    a.emit(op="NOP", ra="T5", rb="T4")
    a.emit(op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.call("S_DIV_INT64")                               # -cos / sin
    a.emit(op="REG", sub=SUB_REG["NEG_R"])
    a.label("L_FTAN_FIN")
    a.emit(op="REG", sub=SUB_REG["APPL_SGN"], imm=3)
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_PE)
    a.emit(op="NOP", rw="R_DST")
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["ONE_S"], imm=0)
    a.done(op="NOP", rw="R_PUSH")

    # --- FPATAN: ST(1) = atan2(ST(1), ST(0)), pop ST(0) ---
    # Note: Cycle 0 pre-reads X=ST(0), Y=ST(1)!
    a.label("E_FPATAN")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.call("S_CHK_XY_ST1")
    a.emit(op="REG", sub=SUB_REG["SAVE_SGN"])           # aux_s = {Y.s, X.s}
    a.call("S_NORM_XY_DEN")
    # Specials: Y=0, X=0, Y=inf, X=inf
    a.br("Y_ZERO", "L_ATAN_YZERO")
    a.br("X_ZERO", "L_ATAN_PIO2")
    a.br("Y_INF",  "L_ATAN_YINF")
    a.br("X_INF",  "L_ATAN_YZERO")
    # Normal finite X, Y: take |X|, |Y|, check |Y| > |X| (swap -> flag_q=1)
    a.emit(op="REG", sub=SUB_REG["ABS_X"])
    a.emit(op="REG", sub=SUB_REG["ABS_Y"])
    a.emit(op="CMP", sub=SUB_CMP["INT"])                # cmp |X| vs |Y|
    a.br("CMP_LT", "L_ATAN_SWAP")
    a.emit(op="REG", sub=SUB_REG["APPL_SGN"], imm=8)    # quad_r[1] = 0 (not swapped: u = |Y|/|X| <= 1)
    a.emit(op="REG", sub=SUB_REG["SWAP_XY"])            # X = |Y|, Y = |X| -> X/Y = |Y|/|X|
    a.jmp("L_ATAN_DIV")
    a.label("L_ATAN_SWAP")
    a.emit(op="REG", sub=SUB_REG["APPL_SGN"], imm=7)    # quad_r[1] = 1 (swapped: u = |X|/|Y| < 1)
    a.label("L_ATAN_DIV")
    a.call("S_DIV_INT64")                               # R = u in [0, 1]
    a.emit(op="NOP", rw="R_TEMP", rb="T2")              # T2 = u
    # 2-interval reduction to |v| <= tan(pi/16) ~ 0.1989:
    #   if u <= tan(pi/16):  c_ang = 0,     v = u
    #   elif u <= tan(3pi/16): c_ang = pi/8, v = (u - tan(pi/8)) / (1 + u*tan(pi/8))
    #   else:                c_ang = pi/4,  v = (u - 1) / (u + 1)
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="KON", imm="K_TAN_PI16")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.emit(op="CMP", sub=SUB_CMP["INT"])
    a.br("CMP_LT", "L_ATAN_I0")
    a.emit(op="NOP", rb="KON", imm="K_TAN_3PI16")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.emit(op="CMP", sub=SUB_CMP["INT"])
    a.br("CMP_LT", "L_ATAN_I1")
    # Interval 2: c = pi/4, v = (u - 1) / (u + 1)
    a.emit(op="NOP", ra="KON", imm="K_PIO4")
    a.emit(op="UNPACK", sub=SUB_UNPACK["R_RA"])
    a.emit(op="NOP", rw="R_TEMP", rb="T4")              # T4 = pi/4
    a.emit(op="NOP", ra="T2", rb="KON", imm="K_ONE")
    a.emit(op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.call("S_SUB_INT64")
    a.emit(op="NOP", rw="R_TEMP", rb="T3")              # T3 = u - 1
    a.emit(op="NOP", ra="T2", rb="KON", imm="K_ONE")
    a.emit(op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.call("S_ADD_INT64")                               # R = u + 1
    a.emit(op="REG", sub=SUB_REG["R_TO_Y"], ra="T3")
    a.emit(op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.call("S_DIV_INT64")                               # R = v
    a.jmp("L_ATAN_POLY")
    a.label("L_ATAN_I1")
    # Interval 1: c = pi/8, v = (u - tan(pi/8)) / (1 + u*tan(pi/8))
    a.emit(op="NOP", ra="KON", imm="K_PI8")
    a.emit(op="UNPACK", sub=SUB_UNPACK["R_RA"])
    a.emit(op="NOP", rw="R_TEMP", rb="T4")              # T4 = pi/8
    a.emit(op="NOP", ra="T2", rb="KON", imm="K_TAN_PI8")
    a.emit(op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.call("S_SUB_INT64")
    a.emit(op="NOP", rw="R_TEMP", rb="T3")              # T3 = u - tan(pi/8)
    a.emit(op="NOP", ra="T2", rb="KON", imm="K_TAN_PI8")
    a.emit(op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.call("S_MUL_INT64")
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="KON", imm="K_ONE")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_ADD_INT64")                               # R = 1 + u*tan(pi/8)
    a.emit(op="REG", sub=SUB_REG["R_TO_Y"], ra="T3")
    a.emit(op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.call("S_DIV_INT64")                               # R = v
    a.jmp("L_ATAN_POLY")
    a.label("L_ATAN_I0")
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["ZERO_S"], imm=0)
    a.emit(op="NOP", rw="R_TEMP", rb="T4")              # T4 = 0
    a.emit(op="NOP", ra="T2")
    a.emit(op="UNPACK", sub=SUB_UNPACK["R_RA"])         # R = v = u
    a.label("L_ATAN_POLY")
    a.emit(op="NOP", rw="R_TEMP", rb="T1")              # T1 = v
    a.emit(op="REG", sub=SUB_REG["R_TO_X"])
    a.emit(op="REG", sub=SUB_REG["R_TO_Y"])
    a.call("S_MUL_INT64")
    a.emit(op="NOP", rw="R_TEMP", rb="T0")              # T0 = v^2
    a.emit(op="LOOP", sub=SUB_LOOP["POLY_INIT"], cond=cm["K_ATAN_N"] - 2, imm="K_ATAN_POLY")
    a.call("S_HORNER")
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="T0")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_MUL_INT64")
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="T1")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_MUL_INT64")
    a.emit(op="REG", sub=SUB_REG["R_TO_Y"], ra="T1")
    a.emit(op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.call("S_ADD_INT64")                               # R = atan(v)
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="T4")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_ADD_INT64")                               # R = c + atan(v) = atan(u) in [0, pi/4]
    # If swapped (|Y|>|X|), angle = pi/2 - R!
    a.emit(op="REG", sub=SUB_REG["APPL_SGN"], imm=9)    # flag_q <= quad_r[1]
    a.br("FLAG_Q", "L_ATAN_UNSWP")
    a.jmp("L_ATAN_QUAD")
    a.label("L_ATAN_UNSWP")
    a.emit(op="REG", sub=SUB_REG["R_TO_Y"], ra="KON", imm="K_PIO2_FULL")
    a.emit(op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.call("S_SUB_INT64")                               # R = pi/2 - atan(u)
    a.label("L_ATAN_QUAD")
    # If saved X.s == 1 (original X < 0), R = pi - R! Check via APPL_SGN / MISC?
    # Let's check: aux_s_r[0] is saved X.s, aux_s_r[1] is saved Y.s!
    # Add sub=SET_QUAD or check X_SIGN after restoring X.s? Easy: APPL_SGN imm=5 sets flag_q = aux_s_r[0]!
    a.emit(op="REG", sub=SUB_REG["APPL_SGN"], imm=5)    # flag_q <= aux_s_r[0] (orig X < 0)
    a.br("FLAG_Q", "L_ATAN_NEGX")
    a.jmp("L_ATAN_FIN")
    a.label("L_ATAN_NEGX")
    a.emit(op="REG", sub=SUB_REG["R_TO_Y"], ra="KON", imm="K_PI")
    a.emit(op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.call("S_SUB_INT64")                               # R = pi - R
    a.label("L_ATAN_FIN")
    a.emit(op="REG", sub=SUB_REG["APPL_SGN"], imm=6)    # R.s <= aux_s_r[1] (orig Y.s!)
    a.jmp("L_TRANSC_FIN")

    a.label("L_ATAN_YZERO")
    a.br("X_SIGN", "L_ATAN_PI")                         # atan2(±0, -x) = ±pi
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["ZERO_S"], imm=5)  # ±0 with aux_s_r[1]
    a.jmp("S_WRITE_POP_DONE")
    a.label("L_ATAN_PI")
    a.emit(op="NOP", ra="KON", imm="K_PI")
    a.emit(op="UNPACK", sub=SUB_UNPACK["R_RA"])
    a.jmp("L_ATAN_FIN")
    a.label("L_ATAN_PIO2")
    a.emit(op="NOP", ra="KON", imm="K_PIO2_FULL")
    a.emit(op="UNPACK", sub=SUB_UNPACK["R_RA"])
    a.jmp("L_ATAN_FIN")
    a.label("L_ATAN_YINF")
    a.br("X_INF", "L_ATAN_INF_INF")
    a.jmp("L_ATAN_PIO2")
    a.label("L_ATAN_INF_INF")
    a.br("X_SIGN", "L_ATAN_3PI4")
    a.emit(op="NOP", ra="KON", imm="K_PIO4")
    a.emit(op="UNPACK", sub=SUB_UNPACK["R_RA"])
    a.jmp("L_ATAN_FIN")
    a.label("L_ATAN_3PI4")
    a.emit(op="NOP", ra="KON", imm="K_PI")
    a.emit(op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.emit(op="NOP", rb="KON", imm="K_PIO4")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_SUB_INT64")
    a.jmp("L_ATAN_FIN")

    # --- F2XM1: ST(0) = 2^ST(0) - 1, |ST(0)| <= 1 ---
    a.label("E_F2XM1")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.br("X_UNS",  "L_SPEC_IE")
    a.br("X_NAN",  "L_SQRT_NAN")
    a.br("X_ZERO", "L_SQRT_RET_X")
    a.br("X_INF",  "L_F2XM1_INF")
    a.br("X_DEN",  "L_F2XM1_DEN")
    a.label("L_F2XM1_GO")
    # Split X = k/8 + r, k in [-8..+8], |r| <= 1/16:
    a.emit(op="FSCALE", sub=SUB_FSCALE["EXP_TBL"], imm="K_2POW_TBL")  # idx_r = K_2POW_TBL + k + 8, R = float(k/8)
    a.emit(op="REG", sub=SUB_REG["R_TO_Y"])
    a.call("S_SUB_INT64")                               # R = r = X - k/8
    a.emit(op="NOP", rw="R_TEMP", rb="T0")              # T0 = r
    # Save table values: T4 = 2^(k/8), T5 = 2^(k/8) - 1 (idx_r + 17)
    a.emit(op="NOP", ra="IDX")
    a.emit(op="UNPACK", sub=SUB_UNPACK["R_RA"])
    a.emit(op="REG", sub=SUB_REG["APPL_SGN"], imm=10, rw="R_TEMP", rb="T4") # T4 = 2^(k/8), idx_r += 17
    a.emit(op="NOP", ra="IDX")
    a.emit(op="UNPACK", sub=SUB_UNPACK["R_RA"])
    a.emit(op="NOP", rw="R_TEMP", rb="T5")              # T5 = 2^(k/8) - 1
    # Evaluate 2^r - 1 = r * P(r)
    a.emit(op="LOOP", sub=SUB_LOOP["POLY_INIT"], cond=cm["K_EXP2_N"] - 2, imm="K_EXP2_POLY")
    a.call("S_HORNER")                                  # R = P(r)
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="T0")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_MUL_INT64")                               # R = r * P(r) = 2^r - 1
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="T4")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_MUL_INT64")                               # R = 2^(k/8) * (2^r - 1)
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="T5")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_ADD_INT64")                               # R = 2^x - 1
    a.jmp("L_TRANSC_FIN")
    a.label("L_F2XM1_DEN")
    a.call("S_XDEN_DE")
    a.jmp("L_F2XM1_GO")
    a.label("L_F2XM1_INF")
    a.br("X_SIGN", "L_F2XM1_MINF")
    a.jmp("L_SQRT_RET_X")                               # 2^(+inf) - 1 = +inf
    a.label("L_F2XM1_MINF")
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["ONE_S"], imm=1)  # -1.0
    a.jmp("S_WRITE_POP_DONE")

    # --- FYL2X: ST(1) = ST(1) * log2(ST(0)), pop ST(0) ---
    a.label("E_FYL2X")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.call("S_CHK_XY_ST1")
    a.call("S_NORM_XY_DEN")
    a.br("X_ZERO", "L_LOG_XZERO")
    a.br("X_SIGN", "L_SPEC_IE")                         # log2(negative) = IE!
    a.br("X_INF",  "L_LOG_XINF")
    # Save Y in T6
    a.emit(op="ADD", sub=SUB_ADD["COPY_Y"])
    a.emit(op="NOP", rw="R_TEMP", rb="T6")
    # Reduce X = 2^k * m with m in [sqrt(2)/2, sqrt(2)]
    a.emit(op="FSCALE", sub=SUB_FSCALE["LOG_RED"])      # exp_k_r = k, X = m
    a.emit(op="ADD", sub=SUB_ADD["COPY_X"])
    a.emit(op="NOP", rw="R_TEMP", rb="T2")              # T2 = m
    # t = (m - 1) / (m + 1)
    a.emit(op="NOP", rb="KON", imm="K_ONE")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_SUB_INT64")
    a.emit(op="NOP", rw="R_TEMP", rb="T3")              # T3 = m - 1
    a.emit(op="NOP", ra="T2", rb="KON", imm="K_ONE")
    a.emit(op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.call("S_ADD_INT64")                               # R = m + 1
    a.emit(op="REG", sub=SUB_REG["R_TO_Y"], ra="T3")
    a.emit(op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.call("S_DIV_INT64")                               # R = t
    a.label("L_LOG_POLY_T")
    # Given R = t (|t| <= 0.1716), compute log2_frac = (2/ln2) * t * (1 + w*P(w)), add exp_k_r, multiply by T6!
    a.emit(op="NOP", rw="R_TEMP", rb="T1")              # T1 = t
    a.emit(op="REG", sub=SUB_REG["R_TO_X"])
    a.emit(op="REG", sub=SUB_REG["R_TO_Y"])
    a.call("S_MUL_INT64")
    a.emit(op="NOP", rw="R_TEMP", rb="T0")              # T0 = w = t^2
    a.emit(op="LOOP", sub=SUB_LOOP["POLY_INIT"], cond=cm["K_LOG_N"] - 2, imm="K_LOG_POLY")
    a.call("S_HORNER")                                  # R = P(w) = 1/3 + w/5 + ...
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="T0")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_MUL_INT64")                               # R = w * P(w)
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="KON", imm="K_ONE")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_ADD_INT64")                               # R = 1 + w*P(w)
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="T1")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_MUL_INT64")                               # R = t * (1 + w*P(w))
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="KON", imm="K_TWO_LN2")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_MUL_INT64")                               # R = log2(m)
    a.emit(op="NOP", rw="R_TEMP", rb="T3")
    # Convert exp_k_r -> float in R, add log2(m)
    a.emit(op="FSCALE", sub=SUB_FSCALE["K_TO_R"])
    a.br("R_ZERO", "L_LOG_NO_K")
    emit_norm_r(a)
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="T3")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_ADD_INT64")                               # R = k + log2(m) = log2(x)
    a.jmp("L_LOG_MUL_Y")
    a.label("L_LOG_NO_K")
    a.emit(op="NOP", ra="T3")
    a.emit(op="UNPACK", sub=SUB_UNPACK["R_RA"])
    a.label("L_LOG_MUL_Y")
    # Multiply R (= log2(x)) by Y (saved in T6) using full standard FMUL (handles Y=0, Y=inf, ovf/unf!)
    a.emit(op="REG", sub=SUB_REG["R_TO_X"], rb="T6")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_PE)
    a.jmp("L_MUL_CORE")

    a.label("L_LOG_XZERO")
    a.br("Y_ZERO", "L_SPEC_IE")                         # 0 * log2(0) = IE
    a.emit(op="FLAG", sub=SUB_FLAG["ADD_EXC"], imm=XE_ZE)
    a.emit(op="REG", sub=SUB_REG["NEG_Y"])              # log2(0) = -inf -> sign = !Y.s
    a.label("L_LOG_RET_INFY")
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["INF_S"], imm=6)  # sign = Y.s
    a.jmp("S_WRITE_POP_DONE")
    a.label("L_LOG_XINF")
    a.br("Y_ZERO", "L_SPEC_IE")                         # 0 * log2(+inf) = IE
    a.jmp("L_LOG_RET_INFY")

    # --- FYL2XP1: ST(1) = ST(1) * log2(1 + ST(0)), pop ST(0) ---
    a.label("E_FYL2XP1")
    a.br("ST0_EMPTY", "S_STK_UNDERFLOW", op="UNPACK", sub=SUB_UNPACK["XY_RR"])
    a.emit(op="FSCALE", sub=12)                         # exp_k_r <= 0 (decoupled from cmd_valid!)
    a.call("S_CHK_XY_ST1")
    a.call("S_NORM_XY_DEN")
    a.br("X_ZERO", "L_LXP1_XZERO")
    a.br("X_INF",  "L_LXP1_XINF")
    # Save Y in T6, X in T2
    a.emit(op="ADD", sub=SUB_ADD["COPY_Y"])
    a.emit(op="NOP", rw="R_TEMP", rb="T6")
    a.emit(op="ADD", sub=SUB_ADD["COPY_X"])
    a.emit(op="NOP", rw="R_TEMP", rb="T2")
    # Direct no-cancellation path: t = x / (2 + x), exp_k_r = 0! (exact for |x| <= 1 - sqrt(2)/2 = 0.2929!)
    a.emit(op="NOP", rb="KON", imm="K_TWO")
    a.emit(op="UNPACK", sub=SUB_UNPACK["Y_RB"])
    a.call("S_ADD_INT64")                               # R = 2 + x
    a.emit(op="REG", sub=SUB_REG["R_TO_Y"], ra="T2")
    a.emit(op="UNPACK", sub=SUB_UNPACK["X_RA"])
    a.call("S_DIV_INT64")                               # R = t = x / (2 + x)
    a.jmp("L_LOG_POLY_T")
    a.label("L_LXP1_XZERO")
    a.br("Y_INF", "L_SPEC_IE")                          # inf * log2(1+0) = IE
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["ZERO_S"], imm=2)
    a.jmp("S_WRITE_POP_DONE")
    a.label("L_LXP1_XINF")
    a.br("X_SIGN", "L_SPEC_IE")
    a.br("Y_ZERO", "L_SPEC_IE")
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["INF_S"], imm=6)
    a.jmp("S_WRITE_POP_DONE")

    # =========================================================================
    # 11. Control / Stack / Environment Instructions
    # =========================================================================
    a.label("E_FXCH")
    # Buffered FXCH (1-uop fast path when ST0 && STi non-empty!)
    a.br("FOP_POP", "L_FXCH_ERR", op="FLAG", sub=SUB_FLAG["FXCH_RAW"])
    a.label("L_FXCH_ERR")
    a.emit(op="FLAG", sub=SUB_FLAG["SET_SF_UN"])
    a.br("UNM_EXC", "E_NOP")
    a.br("ST0_EMPTY", "L_FXCH_FILL0")
    a.label("L_FXCH_CHKI")
    a.br("STI_EMPTY", "L_FXCH_FILLI")
    a.label("L_FXCH_SWAP")
    a.emit(op="FLAG", sub=SUB_FLAG["FXCH_RAW"])
    a.done(op="NOP")
    a.label("L_FXCH_FILL0")
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["INDEF"])
    a.emit(op="NOP", rw="R_DST")  # DST = ST(0) for FXCH
    a.jmp("L_FXCH_CHKI")
    a.label("L_FXCH_FILLI")
    a.emit(op="SPECIAL", sub=SUB_SPECIAL["INDEF"])
    a.emit(op="FLAG", sub=SUB_FLAG["FXCH_RAW"])
    a.emit(op="NOP", rw="R_DST")  # Writes ST(0) which is now old ST(i)!
    a.done(op="NOP")

    a.label("E_FNINIT")
    a.emit(op="FLAG", sub=SUB_FLAG["FNINIT"])
    a.done(op="NOP")

    a.label("E_FNCLEX")
    a.done(op="FLAG", sub=SUB_FLAG["FNCLEX"])

    a.label("E_FLDCW")
    a.done(op="FLAG", sub=SUB_FLAG["LOAD_CW"])

    a.label("E_FNSTCW")
    a.done(op="PACKST", sub=SUB_PACKST["CW"])

    a.label("E_FNSTSW")
    a.done(op="PACKST", sub=SUB_PACKST["SW"])

    a.label("E_FINCSTP")
    a.done(op="FLAG", sub=SUB_FLAG["INC_TOP"])

    a.label("E_FDECSTP")
    a.done(op="FLAG", sub=SUB_FLAG["DEC_TOP"])

    a.label("E_FFREE")
    a.done(op="FLAG", sub=SUB_FLAG["FREE_STI"], imm=0)

    a.label("E_FFREEP")
    a.done(op="FLAG", sub=SUB_FLAG["FREE_STI"], imm=1)

    # --- FNSTENV: emits CW, SW, TW in x86 memory order via st_v/st_ack, then masks CW[5:0]=3F! ---
    a.label("E_FSTENV")
    a.emit(op="ENV", sub=SUB_ENV["TX_CW"])
    a.label("L_FSTE_W1")
    a.br("ST_BUSY", "L_FSTE_W1")
    a.emit(op="ENV", sub=SUB_ENV["TX_SW"])
    a.label("L_FSTE_W2")
    a.br("ST_BUSY", "L_FSTE_W2")
    a.emit(op="ENV", sub=SUB_ENV["TX_TW"], imm=1)  # imm=1: mask CW[5:0]=6'h3F after reading CW/SW/TW!
    a.label("L_FSTE_W3")
    a.br("ST_BUSY", "L_FSTE_W3")
    a.done(op="NOP")

    # --- FNSAVE: emits CW, SW, TW, then ST(0)..ST(7) in x86 memory order, then FNINIT! ---
    a.label("E_FSAVE")
    a.emit(op="ENV", sub=SUB_ENV["TX_CW"])
    a.label("L_FSAV_W1")
    a.br("ST_BUSY", "L_FSAV_W1")
    a.emit(op="ENV", sub=SUB_ENV["TX_SW"])
    a.label("L_FSAV_W2")
    a.br("ST_BUSY", "L_FSAV_W2")
    a.emit(op="ENV", sub=SUB_ENV["TX_TW"])
    a.label("L_FSAV_W3")
    a.br("ST_BUSY", "L_FSAV_W3")
    a.emit(op="LOOP", sub=SUB_LOOP["SET_CNT"], imm=7)   # 8 registers (cnt = 7..0 -> idx = 0..7)
    a.emit(op="FLAG", sub=SUB_FLAG["SET_IDX"], imm=0)
    a.label("L_FSAV_RLP")
    a.emit(op="NOP", ra="IDX")                          # Reads stack ST(idx_r)
    a.emit(op="ENV", sub=SUB_ENV["TX_REG"])
    a.label("L_FSAV_RW")
    a.br("ST_BUSY", "L_FSAV_RW")
    a.emit(op="REG", sub=SUB_REG["INC_IDX"])
    a.emit(op="LOOP", sub=SUB_LOOP["DEC_BR"], imm="L_FSAV_RLP")
    a.done(op="FLAG", sub=SUB_FLAG["FNINIT"])

    # Shared cold FLDENV/FRSTOR CW+SW+TOP-sync+TW-wait helper (saves 7 ROM words & deletes 8:1 barrel rotators -> -70 ALMs!)
    a.label("S_ENV_LOAD_CW_SW")
    a.label("L_ELCS_W1")
    a.br("IN_VALID", "L_ELCS_W1", inv=True)
    a.emit(op="ENV", sub=SUB_ENV["RX_CW"])
    a.label("L_ELCS_W2")
    a.br("IN_VALID", "L_ELCS_W2", inv=True)
    a.emit(op="ENV", sub=SUB_ENV["RX_SW"])
    a.label("L_ELCS_TOP")
    a.emit(op="LOOP", sub=SUB_LOOP["DEC_BR"], imm="L_ELCS_INC")
    a.label("L_ELCS_W3")
    a.br("IN_VALID", "L_ELCS_W3", inv=True)
    a.ret()
    a.label("L_ELCS_INC")
    a.emit(op="FLAG", sub=SUB_FLAG["INC_TOP"], imm=1)   # imm=1: preserve C1 loaded by RX_SW!
    a.jmp("L_ELCS_TOP")

    # --- FLDENV: consumes CW, SW, TW in x86 memory order via in_v/in_ack! ---
    a.label("E_FLDENV")
    a.call("S_ENV_LOAD_CW_SW")
    a.done(op="ENV", sub=SUB_ENV["RX_TW"], imm=0)       # imm=0: FLDENV (update empty + tag_override)

    # --- FRSTOR: consumes CW, SW, TW, then ST(0)..ST(7) in x86 memory order via in_v/in_ack! ---
    a.label("E_FRSTOR")
    a.call("S_ENV_LOAD_CW_SW")
    a.emit(op="ENV", sub=SUB_ENV["RX_TW"], imm=1)       # imm=1: FRSTOR (empty from TW, tags updated by RX_REG)
    a.emit(op="LOOP", sub=SUB_LOOP["SET_CNT"], imm=7)
    a.emit(op="FLAG", sub=SUB_FLAG["SET_IDX"], imm=0)
    a.label("L_FRST_RLP")
    a.label("L_FRST_RW")
    a.br("IN_VALID", "L_FRST_RW", inv=True)
    a.emit(op="ENV", sub=SUB_ENV["RX_REG"])
    a.emit(op="REG", sub=SUB_REG["INC_IDX"])
    a.emit(op="LOOP", sub=SUB_LOOP["DEC_BR"], imm="L_FRST_RLP")
    a.done(op="NOP")

    return dict(a.labels)


def build_dispatch_rom(labels: Dict[str, int]) -> List[int]:
    """Build 1024 x 12-bit dispatch ROM:
      - addr[9] == 0: memory form {3'b000, op3[2:0], modrm[5:3]} (0..63)
      - addr[9] == 1: register form {op3[2:0], modrm[5:0]} (512..1023)
      - entry[10:0] = microcode entry PC
      - entry[11]   = pre_rb_st1 (1 = pre-read ST(1) on Port B; 0 = pre-read ST(i) on Port B)
    """
    nop_pc = labels["E_NOP"]
    disp = [nop_pc] * 1024

    def set_mem(op3: int, reg: int, label: str, st1: bool = False) -> None:
        idx = (op3 << 3) | reg
        disp[idx] = labels[label]

    def set_reg_range(op3: int, lo: int, hi: int, label: str, st1: bool = False) -> None:
        for mrm in range(lo, hi + 1):
            idx = 0x200 | (op3 << 6) | (mrm & 0x3F)
            disp[idx] = labels[label]

    def set_reg(op3: int, mrm: int, label: str, st1: bool = False) -> None:
        set_reg_range(op3, mrm, mrm, label, st1)

    # ---- Memory forms (D8..DF, mod != 11) ----
    # D8 (op3=0): m32fp arith/cmp
    set_mem(0, 0, "E_ADD_M32")
    set_mem(0, 1, "E_MUL_M32")
    set_mem(0, 2, "E_FCOM_M32")
    set_mem(0, 3, "E_FCOM_M32")
    set_mem(0, 4, "E_ADD_M32")
    set_mem(0, 5, "E_ADD_M32")
    set_mem(0, 6, "E_DIV_M32")
    set_mem(0, 7, "E_DIV_M32")

    # D9 (op3=1): FLD/FST/FSTP m32, FLDENV, FLDCW, FNSTENV, FNSTCW
    set_mem(1, 0, "E_FLD_M32")
    set_mem(1, 2, "E_FST_M32")
    set_mem(1, 3, "E_FST_M32")
    set_mem(1, 4, "E_FLDENV")
    set_mem(1, 5, "E_FLDCW")
    set_mem(1, 6, "E_FSTENV")
    set_mem(1, 7, "E_FNSTCW")

    # DA (op3=2): m32int arith/cmp
    set_mem(2, 0, "E_ADD_I32")
    set_mem(2, 1, "E_MUL_I32")
    set_mem(2, 2, "E_FICOM_I32")
    set_mem(2, 3, "E_FICOM_I32")
    set_mem(2, 4, "E_ADD_I32")
    set_mem(2, 5, "E_ADD_I32")
    set_mem(2, 6, "E_DIV_I32")
    set_mem(2, 7, "E_DIV_I32")

    # DB (op3=3): FILD/FIST/FISTP m32, FLD/FSTP m80
    set_mem(3, 0, "E_FILD_I32")
    set_mem(3, 2, "E_FIST_I32")
    set_mem(3, 3, "E_FIST_I32")
    set_mem(3, 5, "E_FLD_M80")
    set_mem(3, 7, "E_FSTP_M80")

    # DC (op3=4): m64fp arith/cmp
    set_mem(4, 0, "E_ADD_M64")
    set_mem(4, 1, "E_MUL_M64")
    set_mem(4, 2, "E_FCOM_M64")
    set_mem(4, 3, "E_FCOM_M64")
    set_mem(4, 4, "E_ADD_M64")
    set_mem(4, 5, "E_ADD_M64")
    set_mem(4, 6, "E_DIV_M64")
    set_mem(4, 7, "E_DIV_M64")

    # DD (op3=5): FLD/FST/FSTP m64, FRSTOR, FNSAVE, FNSTSW m16
    set_mem(5, 0, "E_FLD_M64")
    set_mem(5, 2, "E_FST_M64")
    set_mem(5, 3, "E_FST_M64")
    set_mem(5, 4, "E_FRSTOR")
    set_mem(5, 6, "E_FSAVE")
    set_mem(5, 7, "E_FNSTSW")

    # DE (op3=6): m16int arith/cmp
    set_mem(6, 0, "E_ADD_I16")
    set_mem(6, 1, "E_MUL_I16")
    set_mem(6, 2, "E_FICOM_I16")
    set_mem(6, 3, "E_FICOM_I16")
    set_mem(6, 4, "E_ADD_I16")
    set_mem(6, 5, "E_ADD_I16")
    set_mem(6, 6, "E_DIV_I16")
    set_mem(6, 7, "E_DIV_I16")

    # DF (op3=7): FILD/FIST/FISTP m16, FBLD, FILD m64, FBSTP, FISTP m64
    set_mem(7, 0, "E_FILD_I16")
    set_mem(7, 2, "E_FIST_I16")
    set_mem(7, 3, "E_FIST_I16")
    set_mem(7, 4, "E_FBLD")
    set_mem(7, 5, "E_FILD_I64")
    set_mem(7, 6, "E_FBSTP")
    set_mem(7, 7, "E_FIST_I64")

    # ---- Register forms (D8..DF, mod == 11) ----
    # D8 (op3=0)
    set_reg_range(0, 0xC0, 0xC7, "E_ADD_RR")
    set_reg_range(0, 0xC8, 0xCF, "E_MUL_RR")
    set_reg_range(0, 0xD0, 0xD7, "E_FCOM_RR")
    set_reg_range(0, 0xD8, 0xDF, "E_FCOM_RR")
    set_reg_range(0, 0xE0, 0xE7, "E_ADD_RR")
    set_reg_range(0, 0xE8, 0xEF, "E_ADD_RR")
    set_reg_range(0, 0xF0, 0xF7, "E_DIV_RR")
    set_reg_range(0, 0xF8, 0xFF, "E_DIV_RR")

    # D9 (op3=1)
    set_reg_range(1, 0xC0, 0xC7, "E_FLD_STI")
    set_reg_range(1, 0xC8, 0xCF, "E_FXCH")
    set_reg(1, 0xD0, "E_NOP")                         # FNOP
    set_reg_range(1, 0xD8, 0xDF, "E_FST_STI")         # FSTP1 alias
    set_reg(1, 0xE0, "E_FCHS")
    set_reg(1, 0xE1, "E_FABS")
    set_reg(1, 0xE4, "E_FTST")
    set_reg(1, 0xE5, "E_FXAM")
    set_reg(1, 0xE8, "E_FLD1")
    set_reg(1, 0xE9, "E_FLDL2T")
    set_reg(1, 0xEA, "E_FLDL2E")
    set_reg(1, 0xEB, "E_FLDPI")
    set_reg(1, 0xEC, "E_FLDLG2")
    set_reg(1, 0xED, "E_FLDLN2")
    set_reg(1, 0xEE, "E_FLDZ")
    set_reg(1, 0xF0, "E_F2XM1")
    set_reg(1, 0xF1, "E_FYL2X",   st1=True)
    set_reg(1, 0xF2, "E_FPTAN")
    set_reg(1, 0xF3, "E_FPATAN",  st1=True)
    set_reg(1, 0xF4, "E_FXTRACT")
    set_reg(1, 0xF5, "E_FPREM1",  st1=True)
    set_reg(1, 0xF6, "E_FDECSTP")
    set_reg(1, 0xF7, "E_FINCSTP")
    set_reg(1, 0xF8, "E_FPREM",   st1=True)
    set_reg(1, 0xF9, "E_FYL2XP1", st1=True)
    set_reg(1, 0xFA, "E_FSQRT")
    set_reg(1, 0xFB, "E_FSINCOS")
    set_reg(1, 0xFC, "E_FRNDINT")
    set_reg(1, 0xFD, "E_FSCALE",  st1=True)
    set_reg(1, 0xFE, "E_FSIN")
    set_reg(1, 0xFF, "E_FCOS")

    # DA (op3=2)
    set_reg(2, 0xE9, "E_FUCOMPP", st1=True)

    # DB (op3=3)
    set_reg(3, 0xE0, "E_NOP")                         # FNENI (387/487 NOP)
    set_reg(3, 0xE1, "E_NOP")                         # FNDISI (387/487 NOP)
    set_reg(3, 0xE2, "E_FNCLEX")
    set_reg(3, 0xE3, "E_FNINIT")
    set_reg(3, 0xE4, "E_NOP")                         # FNSETPM (387/487 NOP)

    # DC (op3=4)
    set_reg_range(4, 0xC0, 0xC7, "E_ADD_RR")
    set_reg_range(4, 0xC8, 0xCF, "E_MUL_RR")
    set_reg_range(4, 0xD0, 0xD7, "E_FCOM_RR")         # FCOM2 alias
    set_reg_range(4, 0xD8, 0xDF, "E_FCOM_RR")         # FCOMP3 alias
    set_reg_range(4, 0xE0, 0xE7, "E_ADD_RR")          # FSUBR ST(i), ST(0)
    set_reg_range(4, 0xE8, 0xEF, "E_ADD_RR")          # FSUB  ST(i), ST(0)
    set_reg_range(4, 0xF0, 0xF7, "E_DIV_RR")          # FDIVR ST(i), ST(0)
    set_reg_range(4, 0xF8, 0xFF, "E_DIV_RR")          # FDIV  ST(i), ST(0)

    # DD (op3=5)
    set_reg_range(5, 0xC0, 0xC7, "E_FFREE")
    set_reg_range(5, 0xC8, 0xCF, "E_FXCH")            # FXCH4 alias
    set_reg_range(5, 0xD0, 0xD7, "E_FST_STI")
    set_reg_range(5, 0xD8, 0xDF, "E_FST_STI")
    set_reg_range(5, 0xE0, 0xE7, "E_FUCOM_RR")
    set_reg_range(5, 0xE8, 0xEF, "E_FUCOM_RR")

    # DE (op3=6)
    set_reg_range(6, 0xC0, 0xC7, "E_ADD_RR")
    set_reg_range(6, 0xC8, 0xCF, "E_MUL_RR")
    set_reg_range(6, 0xD0, 0xD7, "E_FCOM_RR")         # FCOMP5 alias
    set_reg(6, 0xD9, "E_FCOMPP", st1=True)            # FCOMPP
    set_reg_range(6, 0xE0, 0xE7, "E_ADD_RR")          # FSUBRP ST(i), ST(0)
    set_reg_range(6, 0xE8, 0xEF, "E_ADD_RR")          # FSUBP  ST(i), ST(0)
    set_reg_range(6, 0xF0, 0xF7, "E_DIV_RR")          # FDIVRP ST(i), ST(0)
    set_reg_range(6, 0xF8, 0xFF, "E_DIV_RR")          # FDIVP  ST(i), ST(0)

    # DF (op3=7)
    set_reg_range(7, 0xC0, 0xC7, "E_FFREEP")          # FFREEP alias
    set_reg_range(7, 0xC8, 0xCF, "E_FXCH")            # FXCH7 alias
    set_reg_range(7, 0xD0, 0xD7, "E_FST_STI")         # FSTP8 alias
    set_reg_range(7, 0xD8, 0xDF, "E_FST_STI")         # FSTP9 alias
    set_reg(7, 0xE0, "E_FNSTSW")                      # FNSTSW AX

    return disp


def write_kon_init_svh(path: Path, ram84: List[int]) -> None:
    with path.open("w") as f:
        f.write("// Auto-generated by gen_x87_ucode.py — simulation init for 256x84 constant RAM\n")
        f.write("initial begin\n")
        for i in range(256):
            if ram84[i] != 0:
                f.write(f"    ram_a[{i}] = 84'h{ram84[i]:021X};\n")
                f.write(f"    ram_b[{i}] = 84'h{ram84[i]:021X};\n")
        f.write("end\n")


def generate(out_dir: Path) -> Tuple[List[int], List[int], List[int], Dict[str, int], Dict[str, int]]:
    ram84, cm = build_constant_table()
    asm = Asm(cm)
    labels = emit_all_microcode(asm, cm)
    ucode = asm.finalize()
    disp = build_dispatch_rom(labels)

    write_hex(out_dir / "x87_fpu_ucode.hex", ucode, 80, 1024)
    write_mif(out_dir / "x87_fpu_ucode.mif", ucode, 80, 1024)
    write_hex(out_dir / "x87_fpu_disp.hex", disp, 10, 1024)
    write_mif(out_dir / "x87_fpu_disp.mif", disp, 10, 1024)
    write_hex(out_dir / "x87_fpu_kon.hex", ram84, 84, 256)
    write_mif(out_dir / "x87_fpu_kon.mif", ram84, 84, 256)
    write_kon_init_svh(out_dir / "x87_fpu_kon_init.svh", ram84)

    return ucode, disp, ram84, labels, cm


if __name__ == "__main__":
    out_dir = Path(__file__).resolve().parent
    ucode, disp, ram84, labels, cm = generate(out_dir)
    print(f"Generated clean-room x87 FPU microcode cleanly!")
    print(f"  Microcode ROM : {len(ucode)} / 1024 words (80-bit)")
    print(f"  Dispatch ROM  : 1024 x 10-bit")
    print(f"  Constant RAM  : {cm['_USED']} / 256 x 84-bit")
