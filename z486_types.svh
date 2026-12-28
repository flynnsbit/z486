`ifndef Z486_TYPES_SVH
`define Z486_TYPES_SVH

`include "uop_defs.svh"
`include "rom_entries.svh"
`include "struct_op.svh"

// Architectural EFLAGS bit positions
localparam int EFL_BIT_CF = 0;
localparam int EFL_BIT_PF = 2;
localparam int EFL_BIT_AF = 4;
localparam int EFL_BIT_ZF = 6;
localparam int EFL_BIT_SF = 7;
localparam int EFL_BIT_TF = 8;
localparam int EFL_BIT_IF = 9;
localparam int EFL_BIT_DF = 10;
localparam int EFL_BIT_OF = 11;
localparam int EFL_BIT_NT = 14;
localparam int EFL_BIT_RF = 16;
localparam int EFL_BIT_VM = 17;
localparam int EFL_BIT_AC = 18;
localparam int EFL_BIT_ID = 21;
localparam logic [31:0] EFL_486_MASK = 32'h0027_7FD5;
localparam logic [31:0] EFL_FIXED    = 32'h0000_0002;

// Segment cache indices (matches z486x.h & cosim86)
localparam logic [2:0] ZSEG_ES   = 3'd0;
localparam logic [2:0] ZSEG_CS   = 3'd1;
localparam logic [2:0] ZSEG_SS   = 3'd2;
localparam logic [2:0] ZSEG_DS   = 3'd3;
localparam logic [2:0] ZSEG_FS   = 3'd4;
localparam logic [2:0] ZSEG_GS   = 3'd5;
localparam logic [2:0] ZSEG_TR   = 3'd6;
localparam logic [2:0] ZSEG_LDTR = 3'd7;

// 84-bit architectural segment descriptor cache register
// flags[15:0] = {type[3:0], S, DPL[1:0], P, D_B, G, A, 5'b0}
typedef struct packed {
    logic [15:0] sel;
    logic [31:0] base;
    logic [19:0] limit_raw;
    logic [15:0] flags;
} z486_seg_t;

function automatic logic [15:0] z486_make_seg_flags(
    input logic [3:0] tp,
    input logic       s,
    input logic [1:0] dpl,
    input logic       p,
    input logic       db,
    input logic       g,
    input logic       a
);
    begin
        z486_make_seg_flags = {tp, s, dpl, p, db, g, a, 5'b00000};
    end
endfunction

function automatic logic [31:0] z486_seg_byte_limit(input z486_seg_t s);
    begin
        z486_seg_byte_limit = s.flags[6] ? {s.limit_raw, 12'hFFF} : {12'h000, s.limit_raw};
    end
endfunction

// Structural Macro-Instruction Register (`MAR`) latched by D1 and consumed by D2/EX
typedef struct packed {
    logic        pfx_0f;
    logic [7:0]  opcode;
    logic        has_modrm;
    logic [1:0]  mod;
    logic [2:0]  reg_f;
    logic [2:0]  rm;
    logic        osz32;
    logic        asz32;
    logic [2:0]  eff_data_seg;
    logic [1:0]  rep_pfx;    // 0=none, 2=F2, 3=F3
    logic        lock_pfx;
    logic [3:0]  insn_len;   // 1..15
    logic        moffs;
    logic [2:0]  sreg_idx;
    logic [31:0] disp;
    logic [31:0] imm;
    logic [15:0] imm2;
    logic        grp_valid;
} z486_mar_t;

typedef struct packed {
    logic       ix_en;
    logic [2:0] ix_idx;
    logic [1:0] sc;
    logic       bs_en;
    logic [2:0] bs_idx;
} z486_ea_ctl_t;

function automatic z486_ea_ctl_t z486_predecode_ea_ctl(
    input logic       asz32,
    input logic       has_sib,
    input logic [7:0] sib,
    input logic [1:0] mod,
    input logic [2:0] rm
);
    z486_ea_ctl_t c;
    logic [2:0] ix, bs;
    logic       has_bs;
    begin
        if (asz32) begin
            ix     = sib[5:3];
            bs     = sib[2:0];
            has_bs = !(mod == 2'd0 && bs == 3'd5);
            if (has_sib) begin
                c.sc     = sib[7:6];
                // 386/z486 SIB scale-to-base (`s2b`) when index==4 routes base onto the single `<< sc` shifter!
                c.ix_idx = (ix == 3'd4) ? bs : ix;
                c.ix_en  = (ix != 3'd4) || has_bs;
                c.bs_idx = bs;
                c.bs_en  = (ix != 3'd4) && has_bs;
            end else begin
                c.sc     = 2'd0;
                c.ix_idx = 3'd0;
                c.ix_en  = 1'b0;
                c.bs_idx = rm;
                c.bs_en  = !(mod == 2'd0 && rm == 3'd5);
            end
        end else begin
            // Unified 16-bit EA predecode into the exact same bs/ix fields (zero duplicate 16b EA path in AG!)
            c.sc = 2'd0;
            if (mod == 2'd0 && rm == 3'd6) begin
                c.bs_en  = 1'b0; c.bs_idx = 3'd0;
                c.ix_en  = 1'b0; c.ix_idx = 3'd0;
            end else begin
                c.bs_en  = (rm != 3'd4) && (rm != 3'd5);
                c.bs_idx = (rm == 3'd0 || rm == 3'd1 || rm == 3'd7) ? 3'd3 : 3'd5; // BX or BP
                c.ix_en  = (rm <= 3'd5);
                c.ix_idx = (rm == 3'd0 || rm == 3'd2 || rm == 3'd4) ? 3'd6 : 3'd7; // SI or DI
            end
        end
        z486_predecode_ea_ctl = c;
    end
endfunction

typedef enum logic [2:0] {
    AUTH_RD      = 3'd0,
    AUTH_WR      = 3'd1,
    AUTH_PROBE_W = 3'd2,
    AUTH_IO_RD   = 3'd3,
    AUTH_IO_WR   = 3'd4,
    AUTH_INTA    = 3'd5
} z486_auth_kind_t;

// Shared Segment Limit, Access Rights & #AC Helper (1-LUT 3:2 CSA + 4-bit expand-down bound check: 0 33b end_off adder!)
function automatic void check_segment_access(
    input  logic        seg_lin,
    input  logic [2:0]  seg_idx,
    input  logic [13:0] s_sel_hi,
    input  logic [15:0] s_flags,
    input  logic [31:0] lim,
    input  logic [1:0]  lin_lo2,
    input  logic [31:0] off,
    input  logic [3:0]  bytes,
    input  logic        is_wr,
    input  logic        sup,
    input  logic        is_pe,
    input  logic        is_vm,
    input  logic [1:0]  cur_cpl,
    input  logic        am_en,
    input  logic        efl_ac_dummy,
    output logic        fault_o,
    output logic [7:0]  vec_o,
    output logic        has_err_o,
    output logic [15:0] err_o
);
    logic [7:0]  fvec;
    logic [3:0]  stype, seg_bm1, seg_d_lo4;
    logic        is_code, exp_dn, pm_chk, seg_ovf4, seg_gt_max;
    logic        f_null, f_np, f_rw, f_lim, f_ac;
    logic [33:0] csa_seg_a, csa_seg_b, csa_seg_d, csa_seg_s, csa_seg_cy, lim_sub34;
    begin
        fault_o   = 1'b0;
        vec_o     = 8'd13;
        has_err_o = 1'b1;
        err_o     = 16'd0;

        if (!seg_lin) begin
            fvec       = (seg_idx == ZSEG_SS) ? 8'd12 : 8'd13;
            stype      = s_flags[15:12];
            is_code    = stype[3];
            pm_chk     = is_pe && !is_vm;
            exp_dn     = pm_chk && s_flags[11] && (stype[3:2] == 2'b01);
            seg_bm1    = (bytes == 4'd0) ? 4'd0 : (bytes - 4'd1);
            seg_ovf4   = ({1'b0, off[3:0]} + {1'b0, seg_bm1}) > 5'h0F;
            seg_gt_max = s_flags[7] ? ((off[31:4] == 28'hFFF_FFFF) && seg_ovf4)
                                    : ((off[31:16] != 16'd0) || ((off[15:4] == 12'hFFF) && seg_ovf4));
            seg_d_lo4  = 4'(4'd2 - bytes);
            csa_seg_a  = {2'b00, lim};
            csa_seg_b  = {2'b11, ~off};
            csa_seg_d  = {{30{bytes > 4'd2}}, seg_d_lo4};
            csa_seg_s  = csa_seg_a ^ csa_seg_b ^ csa_seg_d;
            csa_seg_cy = ((csa_seg_a & csa_seg_b) | ((csa_seg_a | csa_seg_b) & csa_seg_d)) << 1;
            lim_sub34  = csa_seg_s + csa_seg_cy;

            f_null = pm_chk && (s_sel_hi == 14'd0);
            f_np   = pm_chk && !s_flags[8];
            f_rw   = pm_chk && ((is_wr && (is_code || !stype[1])) ||
                                (!is_wr && is_code && !stype[1]));
            f_lim  = exp_dn ? ((off <= lim) || seg_gt_max)
                            : lim_sub34[33];
            f_ac   = !sup && am_en && efl_ac_dummy && (cur_cpl == 2'd3) &&
                     ((bytes == 4'd2 && lin_lo2[0]) ||
                      (bytes == 4'd4 && (lin_lo2 != 2'd0)) ||
                      (bytes >= 4'd8 && (lin_lo2 != 2'd0)));

            fault_o = f_null || f_np || f_rw || f_lim || f_ac;
            if (f_null) begin
                vec_o = fvec; err_o = 16'd0;
            end else if (f_np) begin
                vec_o = (seg_idx == ZSEG_SS) ? 8'd12 : 8'd11;
                err_o = {s_sel_hi, 2'b00};
            end else if (f_rw || f_lim) begin
                vec_o = fvec; err_o = 16'd0;
            end else if (f_ac) begin
                vec_o = 8'd17; err_o = 16'd0;
            end
        end
    end
endfunction

`endif // Z486_TYPES_SVH
