# z486: A 486-Class Pipelined FPGA CPU with Integrated Floating-Point

z486 is an 80486-class pipelined CPU core written in SystemVerilog, targeting
high 486-class and Pentium-class performance on mid-sized FPGAs while
supporting full protected mode, paging, virtual-8086 mode, segmentation, and
integrated x87 floating-point execution sufficient to run DOS, Windows 3.11,
Windows 95, Windows NT 4.0, DOOM, Quake, and Diablo.

This repository contains the CPU RTL, its clean-room microcode sources and ROM
generators, and its verification and timing suite. To run z486 as a complete PC
on MiSTer, use [z486_MiSTer](https://github.com/nand2mario/z486_MiSTer).

## Branches

This repository maintains two branches:

* **`main` (unified micro-op architecture, current):** Replaces the original
  80386 microcode ROM and dual-path hardwired/microcode split with a single
  open-source 80-bit horizontal micro-op ISA (`microcode/`) running on an
  8-stage `F → D1 → D2 → A1 → A2 → M → E → W` in-order scalar pipeline
  (similar in spirit to the Cyrix 5x86 and AMD Geode GX/LX).
* **`1.x` (legacy 386-ROM architecture, frozen):** Preserves the earlier
  z486 design (through release `20261025`) built around the extracted Intel
  80386 microcode ROM (`ucode_base.hex`) paired with hardwired common-instruction
  fast paths.

## Design

Every x86 instruction flows through a single 8-stage in-order scalar pipeline
(`F → D1 → D2 → A1 → A2 → M → E → W`), structurally similar to the Cyrix 5x86 /
AMD Geode GX/LX class of deeply pipelined single-issue x86 cores:

![z486 8-stage unified pipeline](docs/pipeline.svg)

* **Fetch & branch prediction (`F`, `z486_btb_pf.sv`):** 1 KB MLAB loop buffer
  and 32-byte prefetch window fed by the 16 KB 2-way 64-byte-line L1
  instruction cache (with critical-word-first early restart and in-place 4-byte
  SMC patching), backed by a 512-entry direct-mapped BTB, 4K×2-bit GShare
  conditional predictor, and 4-entry RSB.
* **Decode & dispatch (`D1` / `D2`, `z486_decoder.sv`, `z486_roms.sv`):**
  Decodes opcodes, one free prefix or `0F` escape, ModR/M, SIB, displacement,
  and immediates, with D1 macro-fusion of `CMP`/`TEST`/`ALU` + `Jcc` pairs
  and dispatch into the unified 80-bit micro-op ROMs (`dispatch_op`,
  `dispatch_grp`, generated from `microcode/src/*.asm`).
* **Address preparation & generation (`A1` / `A2`, `z486.sv`):** Split
  effective-address preparation (`A1`) and 3-input AGU + segment-base addition
  with deferred GPR forwarding (`A2`), multi-uop MSROM sequencer (`ucode.hex`),
  and Stage-1 VIPT L1D preread launch.
* **Memory & register read (`M`, `z486.sv`, `l1_cache.sv`, `paging_tlb.sv`):**
  Stage-2 VIPT L1D tag/data resolution (16 KB 4-way, 64-byte lines with
  critical-word-first 64-bit DDR3 fills), 256-entry L0/L2 DTLB and segment
  checks, GPR read with exact store-to-load forwarding, and a stall buffer
  decoupling `A2` from `E`.
* **Execution (`E`, `z486.sv`, `z486_eu2_sidecar.sv`, `z486_eu3_x87.sv`,
  `x87/x87_fpu.sv`):** Single-cycle 32-bit ALU, barrel shifter, and
  RMW/bit-test operations, lazy flags, pipelined `REP MOVS`/`REP STOS`,
  2-cycle DSP-backed multiply and Radix-4 divide sidecar (`EU2`), `CPUID`
  (`0F A2`), and a compact single-ALU asynchronous x87 FPU (`EU3`, 8-entry
  command FIFO, Radix-4 SRT `FDIV`, 0-cycle `FXCH` tag renaming, and
  integer/x87 overlap).
* **Commit, memory & protection (`W`, `z486_mmu_arb.sv`, `z486_prot_pm.sv`,
  `cache_unit.sv`, `paging_walker.sv`):** Direct GPR commit with exact
  forwarding back to `A2`/`M`/`E`, fused-`Jcc` verification, posted
  write-through store buffer over a 64-bit burst bus, hardware page walker,
  compact M10K microcoded IA-32 protection/V86/task-switch engine with
  2–16-cycle fast paths for common PM transitions (`z486_prot_pm_rom.svh`),
  precise fault/IRQ boundaries, and self-modifying code (SMC) snooping.
* **Hardware debug tap:** Optional read-only state/event tap (`ENABLE_HW_DEBUG`)
  for live on-board inspection, trace capture, and single-stepping.

## Performance

### DE10-Nano at 90 MHz (`z486_MiSTer`)

Board-measured DOS benchmarks on DE10-Nano compared against `1.x`, `ao486`,
and real 1990s VLB/PCI PCs (medians from [Phil's Ultimate VGA Benchmark Database](https://www.philscomputerlab.com/phils-ultimate-vga-benchmark-database-project.html)):

| System | 3DBench (FPS) | PC Player (FPS) | DOOM (FPS) | Quake 1.06 (FPS) | SysInfo |
| --- | ---: | ---: | ---: | ---: | ---: |
| Intel 486DX-33 | 26.6 | 6.6 | 15.7 | 3.8 | — |
| ao486 (90 MHz) | 43.8 | — | 21.0 | — | — |
| Intel 486DX2-66 | 46.1 | 10.2 | 24.2 | 6.7 | — |
| z486 1.x (85 MHz) | 60.8 | 16.5 | 35.0 | 8.4 | 161.6 |
| Intel Pentium 60 | 63.0 | 17.1 | 36.1 | 13.4 | — |
| Intel 486DX4-100 | 65.1 | 17.9 | 36.4 | 9.9 | — |
| AMD Am5x86-133 | 79.9 | 20.4 | 45.8 | 12.6 | — |
| Intel Pentium 100 | 91.3 | 27.5 | 54.2 | 23.0 | — |
| **z486 (90 MHz, 20261228)** | **132.8** | **26.3** | **54.5** | **18.2** | **388.6** |

At 90 MHz (45 MHz SoC bus) over the DE10-Nano 64-bit HPS DDR3 interface,
`z486` (`main`) reaches **2.17x** the Quake speed and **+56% to +140%** across
benchmarks over `1.x` (`20261025`), landing in Pentium 90–100 territory
(ahead of an Intel Pentium 100 on 3DBench and DOOM).

*Notes: Real-PC rows are medians of VLB/PCI entries in Phil's database
(`3DBENCH2`, `PCPBENCH /VGAMODE`, `DOOM -timedemo demo3` high detail via
`74690 / realticks`, `Quake 1.06 timedemo demo1` 320×200). `z486` and `ao486`
were measured on DE10-Nano (`z486` uses `3DBench 1.0c`; `ao486` has no x87 FPU).*

### Simulation (Dhrystone 2.1 & microbenchmarks)

* **Dhrystone 2.1 (`gcc -O2`, 200 iterations):** `1.701 CPI` (down from
  `2.800 CPI` in the initial August 2026 release and `2.0 CPI` in October 2026).
* **65-kernel microbenchmark suite (`make -C tests timing`):** `0.57x` cycles
  vs. Intel486 DX geometric mean across integer, memory, branch, hazard, x87,
  DOOM, and Quake kernels (`0.33x` on x87 kernels).

## Technical report

The [z486 technical report](https://nand2mario.github.io/posts/2026/z486/)
covers the original 1.x z486 pipeline design and early evaluation.

## Microcode & ROM generation

The symbolic microcode sources live in `microcode/src/` (documented in
`microcode/MANUAL.md`). After editing any microcode source, ISA definition,
protection microcode, or x87 microcode, regenerate the SystemVerilog headers
and `.hex`/`.mif` ROM images with:

```bash
python3 scripts/sync_roms.py
python3 scripts/build_prot_pm_rom.py
python3 x87/gen_x87_ucode.py
```

## Build and test

The regression and timing suites use Verilator, NASM, and Python:

```bash
cd tests
make test-simple
make test-protected
make test-l1-cache
make test-l1-icache
make test-shared-mailbox
make test-memory-order
make test-x87-integration
make timing
make dhrystone
```

Additional targets cover `test386.py` and external real- and protected-mode
single-step reference datasets. Run `make help` in `tests` for the full target
list.

## Related projects

* [z486_MiSTer](https://github.com/nand2mario/z486_MiSTer) — complete MiSTer PC core built around z486.
* [z386](https://github.com/nand2mario/z386) — 80386-faithful predecessor.

## Credits

z486 was written by nand2mario and evolved from z386. Earlier `1.x` work built
on 80386 microcode disassembly and silicon reverse-engineering by
[reenigne](https://www.reenigne.org/blog/),
[gloriouscow](https://github.com/dbalsom),
[smartest blob](https://github.com/a-mcego), and
[Ken Shirriff](https://www.righto.com/).

## License

Copyright 2026 nand2mario. All original source files on `main` (SystemVerilog,
microcode sources and generated ROM tables, Python tools, and Markdown
documentation) are licensed under the [Apache License 2.0](LICENSE). See
[License Scope](LICENSE-SCOPE.md) for details.
