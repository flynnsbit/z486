# x87

This directory contains the compact single-ALU microcoded x87 FPU (`x87_fpu.sv`
and `x87_fpu_pkg.sv`) used by z486, with an 8-entry async command queue and
single-ALU Radix-4 SRT `FDIV`.

`gen_x87_ucode.py` (with `x87_ucode_defs.py`) is the control-store source of
truth. Running `python3 gen_x87_ucode.py` regenerates `x87_fpu_ucode.{hex,mif}`,
`x87_fpu_disp.{hex,mif}`, `x87_fpu_kon.{hex,mif}`, and `x87_fpu_kon_init.svh`.
Do not hand-edit those generated files.
