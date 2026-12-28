//
// Clean-Room Unified 68-Bit Microcoded x87 FPU (z486)
//
// Single-datapath 80-bit extended-precision IEEE-754 / Intel 80387/487 FPU:
//   - Unified dual-copy 256 x 84-bit M10K Register/Temp/Constant RAM
//   - 1536 x 40-bit horizontal microcode ROM + 1024 x 12-bit lookahead dispatch ROM
//   - Unpacked 68-bit working registers X, Y, R ({ovf, int, frac[62:0], G, R, S})
//   - Single 68-bit adder/rounder, 2-cycle 64x64 DSP multiplier (9 x 27x27 DSPs),
//     68-bit barrel shifter + CLZ, Radix-4 (2-bit/cycle) FDIV, 1-bit/cycle FSQRT
//   - 1-cycle quick path (FXCH, FNOP, FINCSTP, FDECSTP, FFREE, FFREEP, FNCLEX)
//   - 1-entry non-blocking command buffer + safe/wblk lookahead
//
`include "z486_platform.svh"

module x87_fpu
    import x87_fpu_pkg::*;
#(
    parameter string UCODE_FILE    = "x87_fpu_ucode.hex",
    parameter string DISP_FILE     = "x87_fpu_disp.hex",
    parameter string KON_FILE      = "x87_fpu_kon.hex",
    parameter bit    USE_EXT_QKIND = 1'b0
) (
    input  logic        clk,
    input  logic        reset,
    input  logic        abort_op,         // Abort in-flight env save/load on CPU memory fault

    // Lookahead dispatch (optional: drive with next opcode before cmd_valid for 0-cycle entry!)
    input  logic        nx_valid,
    input  logic [10:0] nx_fop,

    // Command issue port
    input  logic        cmd_valid,
    input  logic [10:0] cmd_fop,          // {opcode[2:0], modrm[7:0]}
    input  logic  [2:0] cmd_qkind_op,     // Pre-decoded static quick kind (when USE_EXT_QKIND=1)
    input  logic [79:0] cmd_mem,          // m16/m32/m64/m80 operand (or FLDCW in [15:0])
    input  logic        cmd_suppress_pop, // Suppress pop on retried unmasked store

    // Status & flow-control outputs
    output logic        busy,
    output logic        last,             // Executing final micro-op of current instruction
    output logic        q_empty,          // Command FIFO empty (pure FF -> 0-bubble FNSTSW lookahead!)
    output logic        full,             // 4-entry command FIFO full
    output logic        two_free,         // At least 2 entries free in 4-entry command FIFO
    output logic        three_free,       // At least 3 entries free in 4-entry command FIFO
    output logic        quick_now,        // Offered cmd_fop can complete in 1 cycle with no ucode
    output logic        safe,             // Running op cannot raise an unmasked exception
    output logic        wblk,             // full || (busy && !safe) (registered)
    output logic        idle,             // Fully idle (not busy, !full, !st_valid)
    output logic        cmd_accept,       // Command accepted on this edge (direct, quick, or buffered)

    // Store / environment output stream
    output logic        st_valid,
    output logic [79:0] st_data,
    output logic        st_suppress,      // 1 = unmasked exception suppressed memory write
    input  logic        st_ack,

    // Environment / state load input stream (FLDENV / FRSTOR — shares cmd_mem[79:0]!)
    input  logic        in_valid,
    output logic        in_ack,

    // Architectural status / control / error outputs
    output logic [15:0] cw_out,
    output logic [15:0] sw_out,
    output logic [15:0] tw_out,
    output logic        cw_all_masked,
    output logic        error_n,
    output logic [31:0] debug_state
);

    // -------------------------------------------------------------------------
    // ROM & Dual-Copy Unified Register/Constant RAM (M10K)
    // -------------------------------------------------------------------------
    (* ramstyle = "M10K", ram_init_file = "x87_fpu_ucode.mif" *) logic [79:0] ucode_rom [0:1023];
    (* ramstyle = "M10K", ram_init_file = "x87_fpu_disp.mif"  *) logic  [9:0] disp_rom  [0:1023];
    (* ramstyle = "M10K, no_rw_check", ram_init_file = "x87_fpu_kon.mif" *) logic [83:0] ram_a [0:255];
    (* ramstyle = "M10K, no_rw_check", ram_init_file = "x87_fpu_kon.mif" *) logic [83:0] ram_b [0:255];

    // synthesis translate_off
    `ifdef Z486_ROM_DIR
        localparam string ROM_PREFIX = {`Z486_ROM_DIR, "/x87/"};
    `else
        localparam string ROM_PREFIX = "";
    `endif
    initial begin
        $readmemh({ROM_PREFIX, UCODE_FILE}, ucode_rom);
        $readmemh({ROM_PREFIX, DISP_FILE},  disp_rom);
        $readmemh({ROM_PREFIX, KON_FILE},   ram_a);
        $readmemh({ROM_PREFIX, KON_FILE},   ram_b);
    end
    // synthesis translate_on

    // -------------------------------------------------------------------------
    // Architectural State
    // -------------------------------------------------------------------------
    logic [15:0] cw_r;
    logic [15:0] sw_flags_r;      // Bits [15:0] excluding TOP [13:11] and B/ES (computed cleanly)
    (* maxfan = 16 *) logic [2:0] top_r;
    logic  [7:0] empty_rel_r;     // 1 = stack slot ST(i) (arch top_r+i) is empty (rotated with top_r -> 0 Add2!)
    logic  [2:0] rmap_rel_r [0:7];// Stack slot ST(i) -> RAM slot 0..7 (rotated with top_r -> 0 Add6/Add7!)
    logic  [3:0] stag_r [0:7];    // Precomputed 4-bit class tag per physical RAM slot 0..7
    logic  [1:0] tw_ovr_r [0:7];  // Optional FLDENV explicit tag-word override (arch slot k)
    logic  [7:0] tw_ovr_v_r;      // 1 = use tw_ovr_r[k] instead of stag_r[k]

    wire [5:0] unmasked_exc_w = sw_flags_r[5:0] & ~cw_r[5:0];
    wire       es_bit_w       = |unmasked_exc_w;
    assign cw_out        = cw_r;
    assign cw_all_masked = &cw_r[5:0];
    assign sw_out        = {es_bit_w, sw_flags_r[14], top_r, sw_flags_r[10:8], es_bit_w, sw_flags_r[6:0]};
    assign error_n       = !es_bit_w;

    always_comb begin
        for (int k = 0; k < 8; k++) begin
            logic [2:0] rel_k;
            rel_k = 3'(k) - top_r;
            tw_out[2*k +: 2] = tw_ovr_v_r[k] ? tw_ovr_r[k] : tw2_from_tag4(empty_rel_r[rel_k], stag_r[rmap_rel_r[rel_k]]);
        end
    end

    // -------------------------------------------------------------------------
    // Sequencer, Active Command, and 1-Entry Command Buffer
    // -------------------------------------------------------------------------
    logic        busy_r;
    logic        disp_wait_r;     // 1-cycle dispatch ROM fetch if nx wasn't primed
    logic  [9:0] pc_r;
    logic  [9:0] ret_stk_r [0:3];
    logic  [1:0] ret_sp_r;
    logic [79:0] uop_q;           // Synchronous M10K output of 80b horizontal ucode_rom (8 M10Ks!)
    logic  [9:0] disp_q;          // Synchronous M10K output of 10b disp_rom (1 M10K!)
    logic [83:0] ra_ram_q, rb_ram_q, ram_wdata_q;
    logic        ra_byp_r, rb_byp_r;
    logic        pend_rw_v_r;     // 1-cycle-deferred RNDW M10K RAM write (severs R_r.m->ram_a/b!)
    logic        pend_rw_hold_r;  // 1-cycle hold only when RNDW collides with cycle-1 RAM-writing launch
    logic  [7:0] pend_rw_addr_r;
    logic  [3:0] pend_rw_tag4_r;
    logic        ra_pend_byp_r, rb_pend_byp_r;
    wire  [83:0] ra_q, rb_q;

    logic [10:0] act_fop_r;
    logic [79:0] act_mem_r;
    logic        act_sup_pop_r;
    logic  [7:0] act_mcls_r;      // Pre-registered {m80_fz, fild_z, is_cv, slow(den|snan), tag4(norm,zero,inf,mid)}!
    logic  [8:0] act_attr_r;      // Pre-registered {is_fld_c, fld_sti, use_st1, is_store, pops[1:0], dst_off[2:0]}!

    // Accept-time pure static opcode attribute helpers (decoded ONCE on cmd_valid -> cmdq FF!)
    function automatic logic [2:0] fop_dst_off_fn(input logic [10:0] fop);
        logic [2:0] o3, r3;
        logic [7:0] mrm;
        o3 = fop[10:8]; mrm = fop[7:0]; r3 = mrm[5:3];
        if (mrm[7:6] != 2'b11) return 3'd0;
        if ((o3 == 3'd1) && ((mrm == 8'hF1) || (mrm == 8'hF3) || (mrm == 8'hF9))) return 3'd1;
        if (((o3 == 3'd4) && (r3 != 3'd2) && (r3 != 3'd3)) ||
            ((o3 == 3'd6) && (r3 != 3'd2) && (r3 != 3'd3)) ||
            ((o3 == 3'd5) && ((r3 == 3'd2) || (r3 == 3'd3))) ||
            ((o3 == 3'd1) && (r3 == 3'd3)) ||
            ((o3 == 3'd7) && ((r3 == 3'd2) || (r3 == 3'd3))))
            return mrm[2:0];
        return 3'd0;
    endfunction

    function automatic logic [1:0] fop_pops_fn(input logic [10:0] fop);
        logic [2:0] o3, r3;
        logic [7:0] mrm;
        o3 = fop[10:8]; mrm = fop[7:0]; r3 = mrm[5:3];
        if (mrm[7:6] != 2'b11) begin
            case (o3)
                3'd0, 3'd2, 3'd4, 3'd6: return (r3 == 3'd3) ? 2'd1 : 2'd0;
                3'd1: return (r3 == 3'd3) ? 2'd1 : 2'd0;
                3'd3: return ((r3 == 3'd3) || (r3 == 3'd7)) ? 2'd1 : 2'd0;
                3'd5: return (r3 == 3'd3) ? 2'd1 : 2'd0;
                3'd7: return ((r3 == 3'd3) || (r3 == 3'd6) || (r3 == 3'd7)) ? 2'd1 : 2'd0;
                default: return 2'd0;
            endcase
        end else begin
            case (o3)
                3'd0: return (r3 == 3'd3) ? 2'd1 : 2'd0;
                3'd1: return ((r3 == 3'd3) || (mrm == 8'hF1) || (mrm == 8'hF3) || (mrm == 8'hF9)) ? 2'd1 : 2'd0;
                3'd2: return (mrm == 8'hE9) ? 2'd2 : 2'd0;
                3'd4: return (r3 == 3'd3) ? 2'd1 : 2'd0;
                3'd5: return ((r3 == 3'd3) || (r3 == 3'd5)) ? 2'd1 : 2'd0;
                3'd6: return (mrm == 8'hD9) ? 2'd2 : ((r3 != 3'd3) ? 2'd1 : 2'd0);
                3'd7: return ((r3 == 3'd2) || (r3 == 3'd3)) ? 2'd1 : 2'd0;
                default: return 2'd0;
            endcase
        end
    endfunction

    function automatic logic fop_is_store_fn(input logic [10:0] fop);
        logic [2:0] o3, r3;
        o3 = fop[10:8]; r3 = fop[5:3];
        if (fop[7:6] == 2'b11) return 1'b0;
        return ((o3 == 3'd1) && ((r3 == 3'd2) || (r3 == 3'd3))) ||
               ((o3 == 3'd3) && ((r3 == 3'd2) || (r3 == 3'd3) || (r3 == 3'd7))) ||
               ((o3 == 3'd5) && ((r3 == 3'd2) || (r3 == 3'd3))) ||
               ((o3 == 3'd7) && ((r3 == 3'd2) || (r3 == 3'd3) || (r3 == 3'd6) || (r3 == 3'd7)));
    endfunction

    function automatic logic fop_use_st1_fn(input logic [10:0] fop);
        return (fop == 11'h1F1) || (fop == 11'h1F3) || (fop == 11'h1F5) || (fop == 11'h1F8) ||
               (fop == 11'h1F9) || (fop == 11'h1FD) || (fop == 11'h2E9) || (fop == 11'h6D9);
    endfunction

    function automatic logic fop_w1_ram_fn(input logic [10:0] fop);
        if (fop[7:6] != 2'b11)
            return (((fop[10:8] == 3'd1) || (fop[10:8] == 3'd5)) && (fop[5:3] == 3'd0)) ||
                   ((fop[10:8] == 3'd3) && (fop[5:3] == 3'd5));
        else
            return ((fop[10:8] == 3'd1) &&
                    ((fop[7:3] == 5'b11000) || (fop[7:3] == 5'b11101) || (fop[7:3] == 5'b11011))) ||
                   (fop == 11'h1E0) || (fop == 11'h1E1) ||
                   (((fop[10:8] == 3'd5) || (fop[10:8] == 3'd7)) && (fop[7:4] == 4'b1101));
    endfunction

    // 8-Entry MLAB Command FIFO (packs mem[79:0] + mcls/attr/qkind/sup/w1_ram into ONE 102b MLAB — 0 extra MLABs vs 4-entry!)
    (* ramstyle = "MLAB, no_rw_check" *) logic [101:0] cmdq_mem [0:7];
    logic [10:0] cmdq_fop [0:7];
    logic  [2:0] q_head_r, q_tail_r;
    logic  [3:0] q_cnt_r;
    wire         q_empty_w        = (q_cnt_r == 4'd0);
    wire         q_full_w         = q_cnt_r[3];
    wire         q_two_free_w     = (q_cnt_r <= 4'd6);
    wire         q_three_free_w   = (q_cnt_r <= 4'd5);
    wire  [10:0] q_head_fop_w     = cmdq_fop[q_head_r];
    wire [101:0] q_head_pay_w     = cmdq_mem[q_head_r];
    wire  [79:0] q_head_mem_w     = q_head_pay_w[79:0];
    wire   [7:0] q_head_mcls_w    = q_head_pay_w[87:80];
    wire   [8:0] q_head_attr_w    = q_head_pay_w[96:88];
    wire   [2:0] q_head_qkind_raw = q_head_pay_w[99:97];
    wire         q_head_sup_w     = q_head_pay_w[100];
    wire         q_head_w1_ram_w  = q_head_pay_w[101];
    wire  [10:0] q_next_fop_w     = cmdq_fop[q_head_r + 3'd1];

    wire         cmd_is_fld_c_w   = (cmd_fop[10:8] == 3'd1) && (cmd_fop[7:3] == 5'b11101) && (cmd_fop[2:0] != 3'd7);
    wire         cmd_fld_sti_w    = (cmd_fop[10:8] == 3'd1) && (cmd_fop[7:3] == 5'b11000);
    wire   [8:0] cmd_attr_w       = {cmd_is_fld_c_w, cmd_fld_sti_w, fop_use_st1_fn(cmd_fop),
                                     fop_is_store_fn(cmd_fop), fop_pops_fn(cmd_fop), fop_dst_off_fn(cmd_fop)};
    wire         cmd_w1_ram_w     = fop_w1_ram_fn(cmd_fop);

    // Accept-time unified 80-bit float + 64-bit signed FILD conversion + precomputed m80_fz / fild_z
    logic [79:0] cmd_mem_conv_w;
    logic  [7:0] cmd_mcls_w;
    always_comb begin
        logic        is_mem_op, is_m32_f, is_m64_f;
        logic        ez, eall, fz, is_z, is_inf, is_nrm, is_mid, is_slow;
        logic        c_m80_fz, c_z16, c_z32, c_z64, c_fild_i16, c_fild_i32, c_fild_i64, c_fild_z;
        logic [14:0] e15_nrm, e15_o;
        ez = 1'b0; eall = 1'b0; fz = 1'b0; is_z = 1'b0; is_inf = 1'b0;
        is_nrm = 1'b0; is_mid = 1'b0; is_slow = 1'b0; e15_nrm = 15'd0; e15_o = 15'd0;
        is_mem_op  = !in_valid && (cmd_fop[7:6] != 2'b11);
        c_z16      = (cmd_mem[15:0]  == 16'd0);
        c_z32      = c_z16 && (cmd_mem[31:16] == 16'd0);
        c_z64      = c_z32 && (cmd_mem[63:32] == 32'd0);
        c_fild_i16 = is_mem_op && ((cmd_fop[10:8] == 3'd6) || ((cmd_fop[10:8] == 3'd7) && (cmd_fop[5:3] == 3'd0)));
        c_fild_i32 = is_mem_op && ((cmd_fop[10:8] == 3'd2) || ((cmd_fop[10:8] == 3'd3) && (cmd_fop[5:3] == 3'd0)));
        c_fild_i64 = is_mem_op && (cmd_fop[10:8] == 3'd7) && (cmd_fop[5:3] == 3'd5);
        c_fild_z   = c_fild_i16 ? c_z16 : (c_fild_i64 ? c_z64 : c_z32);
        c_m80_fz   = c_z32 && (cmd_mem[62:32] == 31'd0);
        cmd_mem_conv_w = cmd_mem;
        cmd_mcls_w     = {c_m80_fz, c_fild_z, 2'b00, tag4_from_80(cmd_mem)};
        is_m32_f  = is_mem_op && ((cmd_fop[10:8] == 3'd0) || ((cmd_fop[10:8] == 3'd1) && (cmd_fop[5:3] == 3'd0)));
        is_m64_f  = is_mem_op && ((cmd_fop[10:8] == 3'd4) || ((cmd_fop[10:8] == 3'd5) && (cmd_fop[5:3] == 3'd0)));
        if (is_m32_f) begin
            ez      = (cmd_mem[30:23] == 8'h00);
            eall    = (cmd_mem[30:23] == 8'hFF);
            fz      = (cmd_mem[22:0]  == 23'd0);
            e15_nrm = {cmd_mem[30], {7{!cmd_mem[30]}}, cmd_mem[29:23]};
            e15_o   = ez ? (fz ? 15'd0 : 15'd16257) : eall ? 15'h7FFF : e15_nrm;
            is_z    = ez && fz;
            is_inf  = eall && fz;
            is_nrm  = !ez && !eall;
            is_mid  = is_nrm && ((e15_nrm[14:12] == 3'b011) || (e15_nrm[14:12] == 3'b100));
            is_slow = (ez && !fz) || (eall && !cmd_mem[22] && !fz);
            cmd_mem_conv_w = {cmd_mem[31], e15_o, !ez, cmd_mem[22:0], 40'd0};
            cmd_mcls_w     = {fz, c_fild_z, 1'b1, is_slow, is_nrm, is_z, is_inf, is_mid};
        end else if (is_m64_f) begin
            ez      = (cmd_mem[62:52] == 11'h000);
            eall    = (cmd_mem[62:52] == 11'h7FF);
            fz      = (cmd_mem[51:0]  == 52'd0);
            e15_nrm = {cmd_mem[62], {4{!cmd_mem[62]}}, cmd_mem[61:52]};
            e15_o   = ez ? (fz ? 15'd0 : 15'd15361) : eall ? 15'h7FFF : e15_nrm;
            is_z    = ez && fz;
            is_inf  = eall && fz;
            is_nrm  = !ez && !eall;
            is_mid  = is_nrm && ((e15_nrm[14:12] == 3'b011) || (e15_nrm[14:12] == 3'b100));
            is_slow = (ez && !fz) || (eall && !cmd_mem[51] && !fz);
            cmd_mem_conv_w = {cmd_mem[63], e15_o, !ez, cmd_mem[51:0], 11'd0};
            cmd_mcls_w     = {fz, c_fild_z, 1'b1, is_slow, is_nrm, is_z, is_inf, is_mid};
        end else if (c_fild_i16) begin
            cmd_mem_conv_w = {16'd0, {48{cmd_mem[15]}}, cmd_mem[15:0]};
        end else if (c_fild_i32) begin
            cmd_mem_conv_w = {16'd0, {32{cmd_mem[31]}}, cmd_mem[31:0]};
        end
    end
    wire       act_m80_fz_r   = act_mcls_r[7];
    wire       act_fild_z_r   = act_mcls_r[6];
    wire       act_mem_cv_r   = act_mcls_r[5];
    wire       act_mem_slow_r = act_mcls_r[4];
    wire [3:0] act_mem_tag4_r = act_mcls_r[3:0];

    logic        st_v_r;
    logic [79:0] st_d_r;
    logic        st_sup_r;
    assign st_valid    = st_v_r;
    assign st_data     = st_d_r;
    assign st_suppress = st_sup_r;

    // Input stream latch (shares act_mem_r + act_mcls_r -> deletes 80-FF in_d_r & in_tag4_r & st_tag4_r!)
    logic        in_q_r;
    logic        in_consume_w;
    assign in_ack = in_consume_w;

    // -------------------------------------------------------------------------
    // Active Opcode Attribute Decode (Pure FF act_fop_r -> 2 LUTs!)
    // -------------------------------------------------------------------------
    wire [2:0] fop_op3    = act_fop_r[10:8];
    wire [7:0] fop_mrm    = act_fop_r[7:0];
    wire [1:0] fop_mod    = fop_mrm[7:6];
    wire [2:0] fop_reg    = fop_mrm[5:3];
    wire [2:0] fop_sti    = fop_mrm[2:0];
    wire       fop_is_mem = (fop_mod != 2'b11);

    // Subtraction flag (FSUB / FSUBR / FISUB / FISUBR)
    wire fop_is_sub = (fop_reg == 3'd4) || (fop_reg == 3'd5);

    // Reversed operand order (X = ST(0), Y = op2; rev=1 swaps X and Y before SUB/DIV):
    //   - Memory (D8/DA/DC/DE): /5 = FSUBR (mem - ST0), /7 = FDIVR (mem / ST0) -> rev=1
    //   - Reg D8 (op3=0): /5 (E8..EF) = FSUBR ST0,STi (STi - ST0), /7 (F8..FF) = FDIVR -> rev=1
    //   - Reg DC/DE (op3=4,6): Intel swapped encoding!
    //       /4 (E0..E7) = FSUBR(P) STi,ST0 (ST0 - STi) -> X=ST0, Y=STi -> rev=0!
    //       /5 (E8..EF) = FSUB(P)  STi,ST0 (STi - ST0) -> X=STi, Y=ST0 -> rev=1!
    //       /6 (F0..F7) = FDIVR(P) STi,ST0 (ST0 / STi) -> X=ST0, Y=STi -> rev=0!
    //       /7 (F8..FF) = FDIV(P)  STi,ST0 (STi / ST0) -> X=STi, Y=ST0 -> rev=1!
    //   Notice ALL of them unify to ONE rule: rev = (fop_reg == 3'd5) || (fop_reg == 3'd7)!!
    //   WAIT A SECOND! Verify that!
    //   - D8 /4 (FSUB ST0, STi):  ST0 - STi -> rev=0
    //   - D8 /5 (FSUBR ST0, STi): STi - ST0 -> rev=1
    //   - DC /4 (FSUBR STi, ST0): ST0 - STi -> rev=0!
    //   - DC /5 (FSUB STi, ST0):  STi - ST0 -> rev=1!
    //   - DE /4 (FSUBRP STi,ST0): ST0 - STi -> rev=0!
    //   - DE /5 (FSUBP STi, ST0): STi - ST0 -> rev=1!
    //   - Mem /4 (FSUB m):        ST0 - mem -> rev=0!
    //   - Mem /5 (FSUBR m):       mem - ST0 -> rev=1!
    //   - Same for /6 vs /7 (FDIV/FDIVR)! EVERY SINGLE ONE is simply fop_reg[0] == 1!!
    wire fop_rev = fop_reg[0] && ((fop_reg == 3'd5) || (fop_reg == 3'd7));

    // Pure-FF pre-decoded active attributes from act_attr_r (0 LUTs off act_fop_r!)
    wire [2:0] act_dst_off_r  = act_attr_r[2:0];
    wire [1:0] fop_pops       = act_attr_r[4:3];
    wire       fop_is_store   = act_attr_r[5];
    wire       act_use_st1_r  = act_attr_r[6];
    wire       act_fld_sti_r  = act_attr_r[7];
    wire       act_is_fld_c_r = act_attr_r[8];

    // -------------------------------------------------------------------------
    // Quick-Path Decoder (1-Cycle Zero-Microcode Execution from Pure-FF q_head!)
    //   FXCH (when ST0 & STi non-empty), FNOP, FINCSTP, FDECSTP, FFREE, FFREEP, FNCLEX
    // -------------------------------------------------------------------------
    function automatic logic [2:0] quick_kind_static_fn(input logic [10:0] fop);
        logic [2:0] op3, reg3;
        logic [7:0] mrm;
        op3  = fop[10:8];
        mrm  = fop[7:0];
        reg3 = mrm[5:3];
        if (mrm[7:6] != 2'b11) return 3'd0;
        if (((op3 == 3'd1) || (op3 == 3'd5) || (op3 == 3'd7)) && (reg3 == 3'd1)) return 3'd1; // FXCH
        if ((op3 == 3'd1 && mrm == 8'hD0) || (op3 == 3'd3 && (mrm == 8'hE0 || mrm == 8'hE1 || mrm == 8'hE4)))
            return 3'd2;
        if (op3 == 3'd1 && mrm == 8'hF7) return 3'd3; // FINCSTP
        if (op3 == 3'd1 && mrm == 8'hF6) return 3'd4; // FDECSTP
        if (op3 == 3'd5 && reg3 == 3'd0) return 3'd5; // FFREE ST(i)
        if (op3 == 3'd7 && reg3 == 3'd0) return 3'd6; // FFREEP ST(i)
        if (op3 == 3'd3 && mrm == 8'hE2) return 3'd7; // FNCLEX
        return 3'd0;
    endfunction

    wire [2:0] cmd_qkind_static_w = USE_EXT_QKIND ? cmd_qkind_op : quick_kind_static_fn(cmd_fop);
    wire       q_head_fxch_emp_w  = empty_rel_r[0] || empty_rel_r[q_head_fop_w[2:0]];
    wire [2:0] q_head_qkind_w     = ((q_head_qkind_raw == 3'd1) && q_head_fxch_emp_w) ? 3'd0 : q_head_qkind_raw;
    assign quick_now = !busy_r && !q_empty_w && !st_v_r && (q_head_qkind_w != 3'd0);

    // -------------------------------------------------------------------------
    // Working Datapath Registers (Single Compact Set Shared Across ALL Ops!)
    // -------------------------------------------------------------------------
    // Prevent physical-synthesis _OTERM retiming chains on R_r (reclaims ~140 ALMs / 468 FFs & kills -1.338/-1.252ns!)
    x87_ureg_t          X_r, Y_r;
    (* altera_attribute = "-name ADV_NETLIST_OPT_ALLOWED \"NEVER ALLOW\"" *) x87_ureg_t R_r;
    wire  [83:0]        pend_rw_data_w = {pend_rw_tag4_r, R_r.s, R_r.e[14:0], R_r.m[66:3]};
    assign ra_q = ra_pend_byp_r ? pend_rw_data_w : (ra_byp_r ? ram_wdata_q : ra_ram_q);
    assign rb_q = rb_pend_byp_r ? pend_rw_data_w : (rb_byp_r ? ram_wdata_q : rb_ram_q);
    logic  [7:0]        pend_exc_r;
    (* maxfan = 32 *) logic [6:0] shamt_r;
    (* maxfan = 32 *) logic [6:0] lzr_r;   // Unconditional 67b CLZ register (0 mux/CE -> kills R_r.m->shamt_r!)
    (* maxfan = 16 *) logic       sh_m1_r, sh_m0_r, sh_l_r, sh_use_lzr_r;
    logic               sh_swap_r;         // 1 = ALIGN swaps Y->X while shifting X->Y (severs ram_b->Y_r.m!)
    logic               eff_sub_r;
    logic               eff_y_s_r;
    logic               flag_q_r;
    logic               bcd_ovf_r;         // Unconditional R_r.m >= 10^18 FF (kills R_r.m->flag_q_r!)
    logic               cmp_lt_r, cmp_eq_r;
    logic  [6:0]        cnt_r;
    logic  [7:0]        idx_r;
    logic  [1:0]        quad_r;
    logic  [1:0]        aux_s_r;
    logic signed [17:0] exp_k_r;
    logic  [2:0]        fist_w_r;          // 0=i16, 1=i32, 2=i64
    logic  [1:0]        rnd_fmt_r;         // 0=STD, 1=EXT64, 2=M32, 3=M64 (latched on boundary trap!)
    logic  [1:0]        rnd_prec_r;        // 0=24b, 1=53b, 2=64b
    logic  [1:0]        rnd_rc_r;
    logic               rnd_was_den_r;     // 1 = BND_PRP entered masked underflow denormalization

    // Auxiliary small control registers (Radix-2 FDIV uses single 69b subtractor -> zero div_d3_r!)
    logic  [1:0]        div_pc_r;          // Saved PC mode for DIV_FIN / SQRT_FIN
    logic               prem_incomp_r;     // FPREM ediff >= 64 -> C2 = 1
    logic  [2:0]        prem_q3_r;         // Low 3 quotient bits of FPREM/FPREM1
    logic               bcd_sign_r;

    // 9 x 27x27 Pipelined DSP Multiplier Partial Products (Cyclone V native 27x27 DSPs!)
    logic [53:0]        mp00_r, mp01_r, mp10_r, mp11_r;
    logic [36:0]        mp02_r, mp20_r, mp12_r, mp21_r;
    logic [19:0]        mp22_r;

    // -------------------------------------------------------------------------
    // Decode Active 80-Bit Horizontal Micro-Instruction Word (16 M10Ks!)
    // -------------------------------------------------------------------------
    wire        uop_active = busy_r && !disp_wait_r && !pend_rw_hold_r;
    wire  [4:0] u_op       = uop_q[39:35];
    wire  [3:0] u_sub      = uop_q[34:31];
    wire  [3:0] u_ra       = uop_q[30:27];
    wire  [3:0] u_rb       = uop_q[26:23];
    wire  [2:0] u_rw       = uop_q[22:20];
    wire  [1:0] u_flow     = uop_q[19:18];
    wire  [5:0] u_cond     = uop_q[17:12];
    wire [11:0] u_imm12    = uop_q[11:0];

    // Pre-decoded 40-bit critical horizontal controls [79:40] (0 LUTs from M10K!)
    wire        h_unp_mem           = uop_q[40];
    wire        h_unp_ad            = uop_q[41];
    wire        h_unp_rrb           = uop_q[42];
    wire  [1:0] h_ram_ff_sel        = uop_q[44:43];
    wire        h_ram_use_ra        = uop_q[45];
    wire        h_ram_use_zero      = uop_q[46];
    wire        h_ram_def_rw        = uop_q[47];
    wire  [2:0] h_br_kind           = uop_q[50:48];
    wire        h_br_need_nrm       = uop_q[51];
    wire        h_is_cond_done_cand = uop_q[52];
    wire        h_r_m_we            = uop_q[53];
    wire  [1:0] h_r_m_top           = uop_q[55:54];
    wire        h_is_done_uncond    = uop_q[56];
    wire        h_is_ret            = uop_q[57];
    wire        h_shamt_we          = uop_q[58];
    wire  [1:0] h_shamt_sel         = uop_q[60:59];
    wire  [1:0] h_r_e_top           = uop_q[62:61];
    wire  [1:0] h_r_e_sub           = uop_q[64:63];
    wire  [1:0] h_alu_a_sel         = uop_q[66:65];
    wire  [1:0] h_alu_b_sel         = uop_q[68:67];
    wire  [1:0] h_alu_sub_m         = uop_q[70:69];
    wire  [2:0] h_r_m_sel           = uop_q[73:71];
    wire  [1:0] h_div_r_sel         = uop_q[75:74];
    wire  [1:0] h_x_m_sel           = uop_q[77:76];
    wire  [1:0] h_y_m_sel           = uop_q[79:78];

    // Lightweight local decodes for non-critical controls (saves 4 M10Ks!)
    wire        h_mul_ma_x          = (u_op == UOP_MUL);
    wire  [1:0] h_mul_mb_sel        = ((u_op == UOP_MUL) && !u_sub[1]) ? 2'd0 :
                                      h_unp_mem                        ? 2'd2 : 2'd1;
    wire        h_div_step0         = (u_op == UOP_DIV) && (u_sub == 4'd4);
    wire        h_div_srt_step      = (u_op == UOP_DIV) && (u_sub == 4'd2);
    wire        h_r_m_zfast         = (h_r_m_sel == 3'd1) && !h_r_m_top[1] && !u_op[0];
    wire        h_r_m_nanxy         = (h_r_m_sel == 3'd1) && !h_r_m_top[1] &&  u_op[0];
    wire        h_x_m_we            = ((u_op == UOP_UNPACK) && (u_sub != 4'd4) && (u_sub != 4'd7) && (u_sub != 4'd14)) ||
                                      ((u_op == UOP_DIV) && ((u_sub == 4'd2) || (u_sub == 4'd4))) ||
                                      ((u_op == UOP_SQRT) && (u_sub <= 4'd2)) ||
                                      ((u_op == UOP_BCD) && ((u_sub == 4'd1) || (u_sub == 4'd4) || (u_sub == 4'd6))) ||
                                      ((u_op == UOP_REG) && ((u_sub == 4'd0) || (u_sub == 4'd1) || (u_sub == 4'd4)));
    wire        h_y_m_we            = ((u_op == UOP_UNPACK) && ((u_sub <= 4'd2) || (u_sub == 4'd4) || ((u_sub >= 4'd8) && (u_sub <= 4'd11)) || (u_sub == 4'd15))) ||
                                      ((u_op == UOP_MUL) && (u_sub == 4'd2)) ||
                                      ((u_op == UOP_REG) && ((u_sub == 4'd0) || (u_sub == 4'd2) || (u_sub == 4'd3)));
    wire        h_st_d_we           = ((u_op == UOP_UNPACK) && ((u_sub == 4'd3) || (u_sub == 4'd12) || (u_sub == 4'd13))) ||
                                      ((u_op == UOP_DIV) && ((u_sub == 4'd2) || (u_sub == 4'd4))) ||
                                      ((u_op == UOP_SQRT) && (u_sub <= 4'd2)) ||
                                      ((u_op == UOP_FIST) && ((u_sub == 4'd4) || (u_sub == 4'd5))) ||
                                      ((u_op == UOP_BCD) && ((u_sub == 4'd0) || (u_sub == 4'd1) || (u_sub == 4'd4) || (u_sub == 4'd7) || (u_sub == 4'd8))) ||
                                      ((u_op == UOP_ENV) && (u_sub <= 4'd3));
    logic [2:0] h_st_d_sel;
    always_comb begin
        if ((u_op == UOP_PACKST) && (u_sub <= 4'd1))                                      h_st_d_sel = 3'd0;
        else if ((u_op == UOP_PACKST) && (u_sub == 4'd2))                                 h_st_d_sel = 3'd1;
        else if (((u_op == UOP_UNPACK) && (u_sub == 4'd13)) ||
                 ((u_op == UOP_BCD) && (u_sub == 4'd0)))                                  h_st_d_sel = 3'd2;
        else if (((u_op == UOP_UNPACK) && ((u_sub == 4'd3) || (u_sub == 4'd12))) ||
                 ((u_op == UOP_ENV) && (u_sub == 4'd3)))                                  h_st_d_sel = 3'd3;
        else if (((u_op == UOP_PACKST) && ((u_sub == 4'd4) || (u_sub == 4'd5))) ||
                 ((u_op == UOP_ENV) && (u_sub <= 4'd2)))                                  h_st_d_sel = 3'd4;
        else if ((u_op == UOP_FIST) && ((u_sub == 4'd4) || (u_sub == 4'd5)))              h_st_d_sel = 3'd5;
        else if ((u_op == UOP_SQRT) || (u_op == UOP_DIV))                                 h_st_d_sel = 3'd6;
        else                                                                               h_st_d_sel = 3'd7;
    end

    // Forward declarations for Quartus SV strict ordering
    x87_ureg_t unp_ra_w, unp_b_w, unp_r_w, unp_x_w, unp_y_w;
    wire add_zfast_ok_w = (fop_is_mem || !empty_rel_r[fop_sti]) &&
                          (((X_r.c == XC_ZERO) && ((Y_r.c == XC_ZERO) || (Y_r.c == XC_NORM))) ||
                           ((X_r.c == XC_NORM) && (Y_r.c == XC_ZERO)));
    wire mul_zfast_ok_w = add_zfast_ok_w;
    // Fast 2-LUT conservative interior-normal range checks for rnd_fast_w (kills R_r.e->ucode_rom/pc_r!)
    wire r_e_std_fast_w = ((R_r.e[17:14] == 4'b0000) && (R_r.e[13:10] != 4'h0)) ||
                          ((R_r.e[17:14] == 4'b0001) && (R_r.e[13:10] != 4'hF));
    wire r_e_m32_fast_w = ((R_r.e[17:7] == 11'h07F) && (R_r.e[6:4] != 3'b000)) ||
                          ((R_r.e[17:7] == 11'h080) && (R_r.e[6:4] != 3'b111));
    wire r_e_m64_fast_w = ((R_r.e[17:10] == 8'h0F) && (R_r.e[9:7] != 3'b000)) ||
                          ((R_r.e[17:10] == 8'h10) && (R_r.e[9:7] != 3'b111));
    // Pure-FF per-format fast predicates -> 5-input 1-LUT rnd_fast_w! (u_sub[2]==0 on every rnd_fast_w branch!)
    wire rnd_fast_0_w = cw_r[5] && (R_r.c == XC_NORM) && r_e_std_fast_w;
    wire rnd_fast_2_w = cw_r[5] && ((R_r.c == XC_ZERO) || ((R_r.c == XC_NORM) && r_e_m32_fast_w));
    wire rnd_fast_3_w = cw_r[5] && ((R_r.c == XC_ZERO) || ((R_r.c == XC_NORM) && r_e_m64_fast_w));
    wire rnd_fast_w   = u_sub[1] ? (u_sub[0] ? rnd_fast_3_w : rnd_fast_2_w) : rnd_fast_0_w;

    // Evaluate 32 branch conditions (100% pure-FF predicates + rotated empty_rel_r -> ZERO Add2!)
    logic cond_raw_w;
    always_comb begin
        case (u_cond[4:0])
            UC_TRUE:       cond_raw_w = 1'b1;
            UC_BOTH_NORM:  cond_raw_w = (X_r.c == XC_NORM) && (Y_r.c == XC_NORM) &&
                                        (fop_is_mem || !empty_rel_r[fop_sti]);
            UC_X_NORM:     cond_raw_w = (X_r.c == XC_NORM);
            UC_X_ZERO:     cond_raw_w = (X_r.c == XC_ZERO);
            UC_X_DEN:      cond_raw_w = (X_r.c == XC_DEN);
            UC_X_INF:      cond_raw_w = (X_r.c == XC_INF);
            UC_X_NAN:      cond_raw_w = (X_r.c == XC_QNAN) || (X_r.c == XC_SNAN);
            UC_X_UNS:      cond_raw_w = (X_r.c == XC_UNS);
            UC_Y_NORM:     cond_raw_w = (Y_r.c == XC_NORM);
            UC_Y_ZERO:     cond_raw_w = (Y_r.c == XC_ZERO);
            UC_Y_DEN:      cond_raw_w = (Y_r.c == XC_DEN);
            UC_Y_INF:      cond_raw_w = (Y_r.c == XC_INF);
            UC_Y_NAN:      cond_raw_w = (Y_r.c == XC_QNAN) || (Y_r.c == XC_SNAN);
            UC_X_SIGN:     cond_raw_w = X_r.s;
            UC_Y_SIGN:     cond_raw_w = Y_r.s;
            UC_R_ZERO:     cond_raw_w = (R_r.c == XC_ZERO) || R_r.z;
            UC_R_NEED_NRM: cond_raw_w = (!R_r.m[67] && !R_r.m[66]) ||
                                        (h_is_cond_done_cand && !rnd_fast_w);
            UC_ST0_EMPTY:  cond_raw_w = empty_rel_r[0];
            UC_STI_EMPTY:  cond_raw_w = !fop_is_mem && empty_rel_r[fop_sti];
            UC_ST1_EMPTY:  cond_raw_w = empty_rel_r[1];
            UC_STM1_FULL:  cond_raw_w = !empty_rel_r[7] ||
                                        ((h_br_kind == 3'd4) && act_mem_slow_r) ||
                                        ((h_br_kind == 3'd5) && empty_rel_r[fop_sti]);
            UC_EFF_SUB:    cond_raw_w = eff_sub_r;
            UC_FOP_REV:    cond_raw_w = fop_rev;
            UC_FOP_POP:    cond_raw_w = empty_rel_r[0] || empty_rel_r[fop_sti];
            UC_CNT_NZ:     cond_raw_w = (cnt_r != 7'd0);
            UC_UNM_EXC:    cond_raw_w = !x87_write_ok(pend_exc_r, cw_r, fop_is_store);
            UC_CMP_LT:     cond_raw_w = cmp_lt_r;
            UC_CMP_EQ:     cond_raw_w = cmp_eq_r;
            UC_FLAG_Q:     cond_raw_w = flag_q_r;
            UC_IN_VALID:   cond_raw_w = in_q_r;
            UC_ST_BUSY:    cond_raw_w = st_v_r && !st_ack;
            UC_MISC:       cond_raw_w = u_op[1] ? !rnd_fast_w :
                                        (u_op[4] || u_op[2]) ? add_zfast_ok_w : quad_r[0];
            default:       cond_raw_w = 1'b0;
        endcase
    end
    wire cond_hit_w = u_cond[5] ? !cond_raw_w : cond_raw_w;

    wire is_loop_br_w   = uop_active && (u_op == UOP_LOOP) && ((u_sub == 4'd1) || (u_sub == 4'd3)) && (cnt_r != 7'd0);
    wire is_br_w        = uop_active && (u_flow == FLOW_BR)  && cond_hit_w;
    wire is_call_w      = uop_active && (u_flow == FLOW_CALL);
    // Pre-decoded pure-FF conditional suppressor using rotated empty_rel_r (ZERO Add2!)
    wire br_c_lo_w = (h_br_kind[1:0] == 2'd0) ? 1'b0 :
                     (h_br_kind[1:0] == 2'd1) ? flag_q_r :
                     (h_br_kind[1:0] == 2'd2) ? empty_rel_r[0] : !empty_rel_r[7];
    wire br_c_hi_w = (h_br_kind[1:0] == 2'd0) ? (!empty_rel_r[7] || act_mem_slow_r) :
                     (h_br_kind[1:0] == 2'd1) ? (!empty_rel_r[7] || empty_rel_r[fop_sti]) :
                     (h_br_kind[1:0] == 2'd2) ? !mul_zfast_ok_w :
                                                ((h_br_need_nrm && !R_r.m[66]) || !rnd_fast_w);
    (* maxfan = 24 *) wire br_flagq_w    = h_br_kind[2] ? br_c_hi_w : br_c_lo_w;
    wire                   br_flagq_pc_w = br_flagq_w;
    wire rnd_skip_w     = h_br_need_nrm && !R_r.m[66];
    wire align_skip_w   = (u_flow == FLOW_BR) && ((u_cond[4:0] == UC_BOTH_NORM)
                          ? !((X_r.c == XC_NORM) && (Y_r.c == XC_NORM) && (fop_is_mem || !empty_rel_r[fop_sti]))
                          : flag_q_r);
    wire fxch_ok_w      = uop_active && (u_op == UOP_FLAG) && (u_sub == 4'd11) && (u_flow == FLOW_BR) &&
                          !(empty_rel_r[0] || empty_rel_r[fop_sti]);
    wire is_cond_done_w = uop_active && h_is_cond_done_cand && !br_flagq_w;
    wire is_done_rom_w  = h_is_done_uncond || h_is_cond_done_cand; // Valid inside !br_flagq_w -> 0 R_r.e path!
    wire is_done_w      = (uop_active && h_is_done_uncond) || is_cond_done_w || fxch_ok_w;
    wire is_ret_w       = uop_active && h_is_ret;

    // -------------------------------------------------------------------------
    // Command Launch, 4-Entry Registered FIFO Ingress, and Lookahead Dispatch
    //   100% Registered z486 -> x87_fpu Boundary: cmd_valid ALWAYS enqueues into
    //   cmdq, and launch/quick/disp/RAM only read pure-FF q_head_* / act_*!
    // -------------------------------------------------------------------------
    // Gate same-cycle back-to-back launch on cw_all_masked (100% masked code = 0c overhead; severs wok_pend_w from ram_a!)
    wire st_free_now_w     = !st_v_r || st_ack;
    wire st_sets_now_w     = (u_op == UOP_PACKST) ||
                             ((u_op == UOP_FIST) && ((u_sub == 4'd4) || (u_sub == 4'd5))) ||
                             ((u_op == UOP_ENV)  && (u_sub <= 4'd3));
    wire done_can_launch_w = uop_active && cw_all_masked && !st_sets_now_w && (
                             (h_is_cond_done_cand && !br_flagq_pc_w) ||
                             (h_is_done_uncond && ((u_op != UOP_FLAG) || (u_sub == 4'd5))));
    wire can_launch_now_w  = !busy_r || done_can_launch_w;
    wire quick_fire_w      = !busy_r && !q_empty_w && !st_v_r && (q_head_qkind_w != 3'd0);
    wire launch_from_buf_w = can_launch_now_w && !q_empty_w && st_free_now_w && (busy_r || (q_head_qkind_w == 3'd0));
    wire pop_q_w           = quick_fire_w || launch_from_buf_w;
    wire buffer_cmd_w      = cmd_valid && !q_full_w;

    assign cmd_accept = buffer_cmd_w;
    assign busy       = busy_r;
    assign last       = is_done_w;
    assign q_empty    = q_empty_w;
    assign full       = q_full_w;
    assign two_free   = q_two_free_w;
    assign three_free = q_three_free_w;
    assign idle       = !busy_r && q_empty_w && !st_v_r;

    assign safe = busy_r && cw_all_masked;

    logic wblk_r;
    assign wblk = wblk_r;

    function automatic logic [9:0] disp_addr_fn(input logic [10:0] fop);
        if (fop[7:6] != 2'b11)
            return {4'd0, fop[10:8], fop[5:3]};
        else
            return {1'b1, fop[10:8], fop[5:0]};
    endfunction

    // 100% Pure-FF disp_rom Prefetch (ZERO cmd_valid / cmd_fop / nx_fop paths from z486!)
    wire  [9:0] disp_a_head_w   = disp_addr_fn(q_head_fop_w);
    wire  [9:0] disp_a_next_w   = disp_addr_fn(q_next_fop_w);
    wire  [9:0] disp_a_act_w    = disp_addr_fn(act_fop_r);

    logic        nx_primed_r;
    logic  [9:0] nx_primed_addr_r;
    wire         disp_hit_now_w  = nx_primed_r && (nx_primed_addr_r == disp_a_head_w);
    wire         disp_use_next_w = (quick_fire_w || (launch_from_buf_w && disp_hit_now_w)) && (q_cnt_r >= 4'd2);
    wire   [9:0] disp_addr_w     = disp_use_next_w ? disp_a_next_w :
                                   !q_empty_w      ? disp_a_head_w : disp_a_act_w;

    // Clean PC next-address mux (allow Quartus local duplication/combining -> no hard (* keep *) walls!)
    wire        has_launch_work_w = st_free_now_w && !q_empty_w && (busy_r || (q_head_qkind_w == 3'd0));
    wire        launch_any_pc_w   = disp_wait_r || (has_launch_work_w && (!busy_r || done_can_launch_w));
    wire        pc_call_or_loop_w = is_call_w || is_loop_br_w;
    wire  [9:0] pc_seq_k          = !uop_active ? pc_r :
                                    is_ret_w    ? ret_stk_r[ret_sp_r - 2'd1] : (pc_r + 10'd1);
    wire        pc_take_br_k      = pc_call_or_loop_w || is_br_w;
    (* maxfan = 16 *) wire [9:0] pc_nxt_w = launch_any_pc_w ? disp_q :
                                            pc_take_br_k    ? u_imm12[9:0] : pc_seq_k;

    // -------------------------------------------------------------------------
    // Dual-Port M10K Register/Constant RAM Address Generation (Rotated rmap_rel_r!)
    // -------------------------------------------------------------------------
    function automatic logic [7:0] rsel_to_addr(
        input logic [3:0] rsel,
        input logic [2:0] sti_v,
        input logic [2:0] dst_off_v,
        input logic [7:0] imm8_v,
        input logic [7:0] idx_v,
        input logic [2:0] rmap_rel_v [0:7]
    );
        case (rsel)
            RSEL_ST0:  return {5'd0, rmap_rel_v[0]};
            RSEL_ST1:  return {5'd0, rmap_rel_v[1]};
            RSEL_STI:  return {5'd0, rmap_rel_v[sti_v]};
            RSEL_STM1: return {5'd0, rmap_rel_v[7]};
            RSEL_T0:   return ADDR_T0;
            RSEL_T1:   return ADDR_T1;
            RSEL_T2:   return ADDR_T2;
            RSEL_T3:   return ADDR_T3;
            RSEL_T4:   return ADDR_T4;
            RSEL_T5:   return ADDR_T5;
            RSEL_T6:   return ADDR_T6;
            RSEL_T7:   return ADDR_T7;
            RSEL_KON:  return imm8_v;
            RSEL_IDX:  return idx_v;
            RSEL_DST:  return {5'd0, rmap_rel_v[dst_off_v]};
            default:   return 8'd0;
        endcase
    endfunction

    // 100% Pure-FF Pre-Launch Address Decode + Parallel 4-Way rmap_rel_r Lookup
    // (ZERO z486->ram_b paths, ZERO Add6/Add7 after ucode_rom -> cuts 5 LUTs off ucode_rom->ram_a!)
    (* maxfan = 16 *) wire pre_launch_w = disp_wait_r || pend_rw_hold_r || (has_launch_work_w && (!busy_r || done_can_launch_w));
    wire        pre_use_act_w  = disp_wait_r || pend_rw_hold_r;
    wire [10:0] pre_fop_w      = pre_use_act_w ? act_fop_r      : q_head_fop_w;
    wire        pre_is_fld_c   = pre_use_act_w ? act_is_fld_c_r : q_head_attr_w[8];
    wire        pre_fld_sti    = pre_use_act_w ? act_fld_sti_r  : q_head_attr_w[7];
    wire        pre_use_st1    = pre_use_act_w ? act_use_st1_r  : q_head_attr_w[6];
    wire  [7:0] pre_kon_addr   = (pre_fop_w[2:0] == 3'd0) ? ADDR_K_ONE  :
                                 (pre_fop_w[2:0] == 3'd1) ? ADDR_K_L2T  :
                                 (pre_fop_w[2:0] == 3'd2) ? ADDR_K_L2E  :
                                 (pre_fop_w[2:0] == 3'd3) ? ADDR_K_PI   :
                                 (pre_fop_w[2:0] == 3'd4) ? ADDR_K_LG2  :
                                 (pre_fop_w[2:0] == 3'd5) ? ADDR_K_LN2  : ADDR_K_ZERO;
    wire  [2:0] pre_ra_off_w   = pre_fld_sti ? pre_fop_w[2:0] : 3'd0;
    wire  [2:0] pre_rb_off_w   = pre_use_st1 ? 3'd1           : pre_fop_w[2:0];

    // Parallel pure-FF 4-way slot lookup (computed alongside ucode_rom Tco!)
    wire  [2:0] ra_slot_d0_w   = rmap_rel_r[pre_ra_off_w];
    wire  [2:0] ra_slot_d1_w   = rmap_rel_r[pre_ra_off_w + 3'd1];
    wire  [2:0] ra_slot_d2_w   = rmap_rel_r[pre_ra_off_w + 3'd2];
    wire  [2:0] ra_slot_d3_w   = rmap_rel_r[pre_ra_off_w - 3'd1];
    wire  [2:0] rb_slot_d0_w   = rmap_rel_r[pre_rb_off_w];
    wire  [2:0] rb_slot_d1_w   = rmap_rel_r[pre_rb_off_w + 3'd1];
    wire  [2:0] rb_slot_d2_w   = rmap_rel_r[pre_rb_off_w + 3'd2];
    wire  [2:0] rb_slot_d3_w   = rmap_rel_r[pre_rb_off_w - 3'd1];

    // Pure-FF/u_rw post-done TOP delta (done_can_launch_w guarantees cw_all_masked==1 -> wok/pop_wok==1; cuts 5 LUTs off ucode_rom->ram_a!)
    logic [1:0] top_delta_w;
    wire        wok_now_w, pop_wok_w;
    always_comb begin
        top_delta_w = 2'd0;
        if (uop_active) begin
            case (u_rw)
                RW_R_DST, RW_X_DST,
                RW_POP_FOP:           if (!act_sup_pop_r) top_delta_w = fop_pops;
                RW_R_PUSH, RW_X_PUSH:                     top_delta_w = 2'd3;
                RW_POP1:                                  top_delta_w = 2'd1;
                default: ;
            endcase
        end
    end
    wire  [2:0] ra_pre_slot_w  = top_delta_w[1] ? (top_delta_w[0] ? ra_slot_d3_w : ra_slot_d2_w)
                                                : (top_delta_w[0] ? ra_slot_d1_w : ra_slot_d0_w);
    wire  [2:0] rb_pre_slot_w  = top_delta_w[1] ? (top_delta_w[0] ? rb_slot_d3_w : rb_slot_d2_w)
                                                : (top_delta_w[0] ? rb_slot_d1_w : rb_slot_d0_w);
    wire  [7:0] ra_pre_addr_w  = pre_is_fld_c ? pre_kon_addr : {5'd0, ra_pre_slot_w};
    wire  [7:0] rb_pre_addr_w  = {5'd0, rb_pre_slot_w};
    wire  [7:0] ra_uop_addr_w  = rsel_to_addr(u_ra, fop_sti, act_dst_off_r, u_imm12[7:0], idx_r, rmap_rel_r);
    wire  [7:0] rb_uop_addr_w  = rsel_to_addr(u_rb, fop_sti, act_dst_off_r, u_imm12[7:0], idx_r, rmap_rel_r);
    wire  [7:0] ra_addr_w      = pre_launch_w ? ra_pre_addr_w : ra_uop_addr_w;
    wire  [7:0] rb_addr_w      = pre_launch_w ? rb_pre_addr_w : rb_uop_addr_w;

    // -------------------------------------------------------------------------
    // Shared Combinational Datapath Helpers (SINGLE 68b ALU, Shifters, Rounder)
    // -------------------------------------------------------------------------

    // 1. Non-Overlapping 128-bit DSP Multiplier Collect Sum (1 x 101-bit final adder -> -140 ALUTs!)
    wire [54:0] m_s1_w = {1'b0, mp01_r} + {1'b0, mp10_r};
    wire [54:0] m_s2_w = {18'd0, mp02_r} + {1'b0, mp11_r} + {18'd0, mp20_r};
    wire [37:0] m_s3_w = {1'b0, mp12_r} + {1'b0, mp21_r};
    wire [19:0] m_e_hi_w = mp22_r + {19'd0, m_s2_w[54]};
    wire [37:0] m_o_hi_w = m_s3_w + {37'd0, m_s1_w[54]};
    wire [100:0] mul_hi101_w = {m_e_hi_w, m_s2_w[53:0], mp00_r[53:27]} + {9'd0, m_o_hi_w, m_s1_w[53:0]};
    wire [127:0] mul_prod128_w = {mul_hi101_w, mp00_r[26:0]};

    // 2. Radix-2 DIV / 1-bit SQRT / PREM operand selects (FLAT 1-LUT alu_a/b_w -> ZERO div_lhs_w mux on hot ADD/DIV/SQRT!)
    wire [67:0] y_div68_w     = {4'b0000, Y_r.m[66:3]};
    wire [68:0] alu_res_w;
    wire        div_rem_ge_w  = !alu_res_w[68];
    wire        div_use_s1_w  = (h_div_r_sel == 2'd2) || !alu_res_w[68];

    // 3. FSQRT / FDIV Exponent & Precision Helpers
    wire signed [17:0] sqrt_eu_w = X_r.e - 18'sd16383;
    wire signed [17:0] sqrt_re_w = $signed({sqrt_eu_w[17], sqrt_eu_w[17:1]}) + 18'sd16383;
    wire [1:0]         div_pc_w  = (u_sub == 4'd1) ? 2'd2 :
                                   (cw_r[9:8] == 2'b00) ? 2'd0 : (cw_r[9:8] == 2'b10) ? 2'd1 : 2'd2;

    // 4. SINGLE Shared Bidirectional 4-LUT Radix-4 68-Bit Barrel Shifter (0=Y>>, 1=R>>, 2=R<<, 3=X>>!)
    //    sh_use_lzr_r selects unconditional lzr_r (NORM SHL) vs shamt_r (ALIGN/DIV) -> 2 ns ahead of sh_in_w!
    function automatic logic [67:0] bitrev68(input logic [67:0] v);
        logic [67:0] o;
        for (int b = 0; b < 68; b++) o[b] = v[67 - b];
        return o;
    endfunction

    (* maxfan = 12 *) wire [6:0] shamt_eff_w = sh_use_lzr_r ? lzr_r : shamt_r;
    wire [67:0] sh_in_w = sh_m1_r ? (sh_m0_r ? X_r.m : bitrev68(R_r.m))
                                  : (sh_m0_r ? R_r.m : Y_r.m);

    // Parallel nibble sticky tree: bit k is shifted out iff k < shamt_eff_w!
    logic [16:0] sh_nib_hit_w;
    always_comb begin
        for (int j = 0; j < 17; j++) begin
            sh_nib_hit_w[j] = (|sh_in_w[4*j +: 4]) && (5'(j) < shamt_eff_w[6:2]);
        end
    end
    wire sh_st_coarse_w = |sh_nib_hit_w;

    // Parallel bit-0 sticky extra + pre-shifted hi-4 bits for shamt 64..67 (arrives 2 LUTs before s3!)
    wire sh_div5_st_w = (u_op == UOP_DIV) && (u_sub == 4'd5) && flag_q_r;
    logic [3:0] sh_hi64_g_w;
    always_comb begin
        logic [3:0] h4;
        case (shamt_eff_w[1:0])
            2'd0:    h4 = sh_in_w[67:64];
            2'd1:    h4 = {1'b0, sh_in_w[67:65]};
            2'd2:    h4 = {2'b0, sh_in_w[67:66]};
            default: h4 = {3'b0, sh_in_w[67]};
        endcase
        sh_hi64_g_w = shamt_eff_w[2] ? 4'd0 : h4;
    end
    logic [67:0] sh_out_w;
    always_comb begin
        logic [67:0] s1, s2, s3;
        logic        st_fine_lo, st_fine_hi, st_fine, st_b0_extra;
        // Stage 1: coarse shift by 0 / 16 / 32 / 48 (6 inputs = 1 LUT!)
        case (shamt_eff_w[5:4])
            2'd0:    s1 = sh_in_w;
            2'd1:    s1 = {16'd0, sh_in_w[67:16]};
            2'd2:    s1 = {32'd0, sh_in_w[67:32]};
            default: s1 = {48'd0, sh_in_w[67:48]};
        endcase
        // Stage 2: medium shift by 0 / 4 / 8 / 12 (6 inputs = 1 LUT!)
        case (shamt_eff_w[3:2])
            2'd0:    s2 = s1;
            2'd1:    s2 = {4'd0,  s1[67:4]};
            2'd2:    s2 = {8'd0,  s1[67:8]};
            default: s2 = {12'd0, s1[67:12]};
        endcase
        // Stage 3: fine shift by 0 / 1 / 2 / 3 (6 inputs = 1 LUT!)
        case (shamt_eff_w[1:0])
            2'd0:    begin s3 = s2;               st_fine_lo = 1'b0; end
            2'd1:    begin s3 = {1'd0, s2[67:1]}; st_fine_lo = s2[0]; end
            2'd2:    begin s3 = {2'd0, s2[67:2]}; st_fine_lo = |s2[1:0]; end
            default: begin s3 = {3'd0, s2[67:3]}; st_fine_lo = |s2[2:0]; end
        endcase
        case (shamt_eff_w[1:0])
            2'd0:    st_fine_hi = 1'b0;
            2'd1:    st_fine_hi = sh_in_w[64];
            2'd2:    st_fine_hi = |sh_in_w[65:64];
            default: st_fine_hi = |sh_in_w[66:64];
        endcase
        st_fine     = shamt_eff_w[6] ? (shamt_eff_w[2] ? 1'b0 : st_fine_hi) : st_fine_lo;
        st_b0_extra = (!sh_l_r && (sh_st_coarse_w || st_fine)) || sh_div5_st_w;
        // Stage 4: single 5-input LUT merging shamt_eff_w[6] + sh_l_r bitrev (cuts 1 full LUT & deletes 114-LE sh_r_only_w!)
        for (int k = 0; k < 68; k++) begin
            logic r_k, l_k;
            r_k = shamt_eff_w[6] ? ((k < 4)   ? sh_hi64_g_w[k]      : 1'b0) : s3[k];
            l_k = shamt_eff_w[6] ? ((k >= 64) ? sh_hi64_g_w[67 - k] : 1'b0) : s3[67 - k];
            sh_out_w[k] = (k == 0) ? ((sh_l_r ? l_k : r_k) | st_b0_extra) : (sh_l_r ? l_k : r_k);
        end
    end

    // 5. CSE-Isolated 5-LUT Bottom-Up Parallel Pairwise 67-Bit CLZ & 3-LUT r_m64_z_w (+5.5 ns on R_r.m->shamt_r!)
    logic [15:0]      clz_z4_w;
    logic [1:0]       clz_c4_w  [0:15];
    (* keep *) logic [3:0] clz_z16_w;
    logic [3:0]       clz_c16_w [0:3];
    logic [1:0]       clz_hi2_w;
    logic [3:0]       clz_lo4_w;
    always_comb begin
        for (int g = 0; g < 16; g++) begin
            logic [3:0] nib;
            nib         = R_r.m[(63 - 4*g) +: 4];
            clz_z4_w[g] = (nib == 4'd0);
            clz_c4_w[g] = nib[3] ? 2'd0 : nib[2] ? 2'd1 : nib[1] ? 2'd2 : 2'd3;
        end
        for (int q = 0; q < 4; q++) begin
            logic [1:0] p_hi, p_lo;
            clz_z16_w[q]    = clz_z4_w[4*q] & clz_z4_w[4*q+1] & clz_z4_w[4*q+2] & clz_z4_w[4*q+3];
            p_hi            = clz_z4_w[4*q]   ? clz_c4_w[4*q+1] : clz_c4_w[4*q];
            p_lo            = clz_z4_w[4*q+2] ? clz_c4_w[4*q+3] : clz_c4_w[4*q+2];
            clz_c16_w[q][3]   = clz_z4_w[4*q] & clz_z4_w[4*q+1];
            clz_c16_w[q][2]   = clz_z4_w[4*q] & (!clz_z4_w[4*q+1] | clz_z4_w[4*q+2]);
            clz_c16_w[q][1:0] = (clz_z4_w[4*q] & clz_z4_w[4*q+1]) ? p_lo : p_hi;
        end
    end
    assign clz_hi2_w[1] = clz_z16_w[0] & clz_z16_w[1];
    assign clz_hi2_w[0] = clz_z16_w[0] & (!clz_z16_w[1] | clz_z16_w[2]);
    assign clz_lo4_w    = (clz_hi2_w == 2'd0) ? clz_c16_w[0] :
                          (clz_hi2_w == 2'd1) ? clz_c16_w[1] :
                          (clz_hi2_w == 2'd2) ? clz_c16_w[2] : clz_c16_w[3];
    (* keep *) wire r_m64_z_w = &clz_z16_w;
    wire       rem_nz_w       = !r_m64_z_w || (R_r.m[67:64] != 4'd0);
    wire       prem_m64_z_w   = (R_r.m[63:51] == 13'd0) && (&clz_z16_w[3:1]) && (R_r.m[2:0] == 3'd0);
    wire [6:0] norm_shamt_w   = {
        r_m64_z_w && (|R_r.m[2:0]),
        r_m64_z_w ? 2'b00 : clz_hi2_w,
        r_m64_z_w ? 2'b00 : clz_lo4_w[3:2],
        r_m64_z_w ? (R_r.m[2] ? 2'd0 : R_r.m[1] ? 2'd1 : R_r.m[0] ? 2'd2 : 2'd0) : clz_lo4_w[1:0]
    };

    // 5b. Shared Round-to-Int Control (1-LUT u_sub[2] select between pure-FF RN & CW predicates -> +2.0 ns before Add28!)
    wire        fint_gb_w     = R_r.m[2];
    wire        fint_sb_w     = R_r.m[1] | R_r.m[0];
    wire        fint_inx_w    = fint_gb_w | fint_sb_w;
    wire        fint_rup_rn_w = fint_gb_w && (fint_sb_w || R_r.m[3]);
    wire        fint_rup_cw_w = (cw_r[11:10] == 2'b00) ? fint_rup_rn_w :
                                (cw_r[11:10] == 2'b01) ? (fint_inx_w && R_r.s) :
                                (cw_r[11:10] == 2'b10) ? (fint_inx_w && !R_r.s) : 1'b0;
    wire        fint_rup_w    = u_sub[2] ? fint_rup_rn_w : fint_rup_cw_w;
    wire        fint_z_w      = r_m64_z_w && !fint_rup_w;
    wire        trig_z_w      = flag_q_r ? r_m64_z_w : fint_z_w;

    // 5c. Unified Unpacker (0-comparator tagged unpack on BOTH ra_q & rb_q -> kills Equal111 & Equal117!)
    always_comb begin
        logic ra_ex_z;
        ra_ex_z    = (ra_q[78:64] == 15'd0);
        unp_ra_w.s = ra_q[79];
        unp_ra_w.m = {1'b0, ra_q[63:0], 3'b000};
        unp_ra_w.z = ra_ex_z;
        unp_ra_w.e = ra_ex_z ? (ra_q[82] ? 18'sd0 : 18'sd1) : {3'b000, ra_q[78:64]};
        if (ra_q[83])      unp_ra_w.c = XC_NORM;
        else if (ra_q[82]) unp_ra_w.c = XC_ZERO;
        else if (ra_q[81]) unp_ra_w.c = XC_INF;
        else if (ra_ex_z)  unp_ra_w.c = XC_DEN;
        else if (!ra_q[63]) unp_ra_w.c = XC_UNS;
        else               unp_ra_w.c = ra_q[62] ? XC_QNAN : XC_SNAN;
    end

    x87_ureg_t unp_rb_w, unp_m80_w;
    always_comb begin
        logic rb_ex_z;
        rb_ex_z    = (rb_q[78:64] == 15'd0);
        unp_rb_w.s = rb_q[79];
        unp_rb_w.m = {1'b0, rb_q[63:0], 3'b000};
        unp_rb_w.z = rb_ex_z;
        unp_rb_w.e = rb_ex_z ? (rb_q[82] ? 18'sd0 : 18'sd1) : {3'b000, rb_q[78:64]};
        if (rb_q[83])       unp_rb_w.c = XC_NORM;
        else if (rb_q[82])  unp_rb_w.c = XC_ZERO;
        else if (rb_q[81])  unp_rb_w.c = XC_INF;
        else if (rb_ex_z)   unp_rb_w.c = XC_DEN;
        else if (!rb_q[63]) unp_rb_w.c = XC_UNS;
        else                unp_rb_w.c = rb_q[62] ? XC_QNAN : XC_SNAN;
    end

    wire [14:0] e15_b_fast_w = h_unp_mem ? act_mem_r[78:64] : rb_q[78:64];

    // Single unified 80-bit memory unpacker (handles accept-time converted m32/m64 AND raw m80!)
    always_comb begin
        logic m80_ez, m80_eall, m80_fz;
        m80_ez      = (act_mem_r[78:64] == 15'h0000);
        m80_eall    = (act_mem_r[78:64] == 15'h7FFF);
        m80_fz      = act_m80_fz_r;
        unp_m80_w.s = act_mem_r[79];
        unp_m80_w.z = !act_mem_cv_r && m80_ez;
        unp_m80_w.m = {1'b0, act_mem_r[63], (act_mem_cv_r && m80_eall && !m80_fz) ? 1'b1 : act_mem_r[62], act_mem_r[61:0], 3'b000};
        unp_m80_w.e = m80_ez ? (act_mem_cv_r ? 18'sd0 : 18'sd1) : (m80_eall && act_mem_r[63]) ? 18'sd32767 : {3'b000, act_mem_r[78:64]};
        unp_m80_w.c = m80_ez         ? ((!act_mem_r[63] && m80_fz) ? XC_ZERO : XC_DEN) :
                      !act_mem_r[63] ? (act_mem_cv_r ? XC_DEN : XC_UNS) :
                      m80_eall       ? (m80_fz ? XC_INF : (act_mem_r[62] ? XC_QNAN : XC_SNAN)) : XC_NORM;
    end
    assign unp_b_w = h_unp_mem ? unp_m80_w : unp_rb_w;

    // 2:1 unp_r_w (NEVER reads unp_rb_w -> severs ram_b -> R_r.c/e/m!)
    always_comb begin
        if (h_unp_mem) begin
            unp_r_w = unp_m80_w;
        end else begin
            unp_r_w = unp_ra_w;
            if ((u_op == UOP_UNPACK) && (u_sub == 4'd14)) begin
                if (fop_sti == 3'd1) begin
                    if (cw_r[11:10] == 2'b10) unp_r_w.m[6:3] = unp_ra_w.m[6:3] + 4'd1;
                end else begin
                    if (cw_r[11:10] == 2'b01 || cw_r[11:10] == 2'b11) unp_r_w.m[6:3] = unp_ra_w.m[6:3] - 4'd1;
                end
            end
        end
    end

    // Separated Exponent Differences (parallel pre-clamped dab_c_w/dba_c_w -> cuts 3 LUTs off ram_b->shamt_r!)
    wire               unp_ad_a_norm_w    = h_unp_rrb ? (R_r.c == XC_NORM) : ra_q[83];
    wire               unp_b_norm_fast_w  = h_unp_mem ? act_mem_tag4_r[3] : rb_q[83];
    wire               unp_ad_both_norm_w = h_unp_ad && unp_ad_a_norm_w && unp_b_norm_fast_w;
    wire signed [17:0] exp_a_w            = h_unp_rrb ? R_r.e : {3'b000, ra_q[78:64]};
    wire signed [17:0] exp_b_w            = {3'b000, e15_b_fast_w};
    wire signed [17:0] exp_dab_w          = exp_a_w - exp_b_w;
    wire signed [17:0] exp_dba_w          = exp_b_w - exp_a_w;
    wire               exp_lt_ab_w        = exp_dab_w[17];
    wire         [6:0] dab_c_w            = ((|exp_dab_w[16:7]) || (exp_dab_w[6] && (|exp_dab_w[5:2]))) ? 7'd68 : exp_dab_w[6:0];
    wire         [6:0] dba_c_w            = ((|exp_dba_w[16:7]) || (exp_dba_w[6] && (|exp_dba_w[5:2]))) ? 7'd68 : exp_dba_w[6:0];
    wire         [6:0] unp_shamt_w        = exp_lt_ab_w ? dba_c_w : dab_c_w;
    wire               unp_divr_swap_w    = (u_op == UOP_UNPACK) && (u_sub <= 4'd2) && (fop_op3 != 3'd1) && fop_rev;

    wire signed [17:0] mul_ea_w           = h_mul_ma_x ? X_r.e : {3'b000, ra_q[78:64]};
    wire signed [17:0] mul_eb_w           = (h_mul_mb_sel == 2'd0) ? Y_r.e : {3'b000, e15_b_fast_w};
    wire signed [17:0] mul_e_sum_w        = mul_ea_w + mul_eb_w - 18'sd16383;

    assign unp_x_w = (u_sub == 4'd5 || u_sub == 4'd6 || u_sub == 4'd13 || unp_divr_swap_w) ? unp_b_w : unp_ra_w;
    assign unp_y_w = unp_divr_swap_w ? unp_ra_w : unp_b_w;

    // 6. Trap-on-Boundary Pure-FF 3-Slice Carry-Select IEEE-754 Rounder (ZERO overflow/wrap on fast cycle!)
    wire        rnd_is_spec_w = (R_r.c != XC_NORM);

    // Isolated flat 2-LUT sticky OR trees (breaks clz_z16_w CSE chain -> -3 LUTs on R_r.m->R_r.e/st_d_r!)
    (* keep *) wire [6:0] rnd_or6_w = {
        |R_r.m[41:36], |R_r.m[35:30], |R_r.m[29:24], |R_r.m[23:18],
        |R_r.m[17:12], |R_r.m[11:6],  |R_r.m[5:0]
    };
    (* keep *) wire rnd_or6_hi_w = |rnd_or6_w[6:2];
    wire rnd_s64_w   = R_r.m[1] | R_r.m[0];
    wire rnd_s53_w   = rnd_or6_w[0] | rnd_or6_w[1] | R_r.m[12];
    wire rnd_s24_w   = rnd_or6_w[0] | rnd_or6_w[1] | rnd_or6_hi_w;
    wire rnd_inx24_w = R_r.m[42] | rnd_or6_w[0] | rnd_or6_w[1] | rnd_or6_hi_w;
    wire rnd_inx53_w = R_r.m[13] | rnd_or6_w[0] | rnd_or6_w[1] | R_r.m[12];
    wire rnd_inx64_w = R_r.m[2]  | rnd_s64_w;

    // Pure-FF 3-slice +1 incrementers & all-ones carry-propagate predicates
    wire        rnd_c14_w, rnd_c43_w, rnd_c67_w;
    wire [10:0] rnd_inc_lo11_w;
    wire [28:0] rnd_inc_mid29_w;
    wire [23:0] rnd_inc_hi24_w;
    assign {rnd_c14_w, rnd_inc_lo11_w}  = {1'b0, R_r.m[13:3]}  + 12'd1;
    assign {rnd_c43_w, rnd_inc_mid29_w} = {1'b0, R_r.m[42:14]} + 30'd1;
    assign {rnd_c67_w, rnd_inc_hi24_w}  = {1'b0, R_r.m[66:43]} + 25'd1;

    function automatic logic rup_rc_fn(input logic [1:0] rc, input logic sgn, input logic lsb, input logic g, input logic s, input logic inx);
        case (rc)
            2'b00:   return g && (s || lsb);
            2'b01:   return inx && sgn;
            2'b10:   return inx && !sgn;
            default: return 1'b0;
        endcase
    endfunction

    // When all bits above guard bit are 1 (c67/c43/c14), lsb is GUARANTEED 1 -> RN carry-out depends ONLY on guard bit!
    function automatic logic cout_rc_fn(input logic [1:0] rc, input logic sgn, input logic g, input logic inx);
        case (rc)
            2'b00:   return g;
            2'b01:   return inx && sgn;
            2'b10:   return inx && !sgn;
            default: return 1'b0;
        endcase
    endfunction

    wire rup64_cw_w  = rup_rc_fn(cw_r[11:10], R_r.s, R_r.m[3],  R_r.m[2],  rnd_s64_w, rnd_inx64_w);
    wire rup64_rn_w  = R_r.m[2] && (rnd_s64_w || R_r.m[3]);
    wire rup53_cw_w  = rup_rc_fn(cw_r[11:10], R_r.s, R_r.m[14], R_r.m[13], rnd_s53_w, rnd_inx53_w);
    wire rup24_cw_w  = rup_rc_fn(cw_r[11:10], R_r.s, R_r.m[43], R_r.m[42], rnd_s24_w, rnd_inx24_w);

    wire inc3_std_w  = cw_r[8] && rup64_cw_w;
    wire inc3_bnd_w  = (rnd_prec_r == 2'd2) && rup64_cw_w;
    wire inc14_std_w = (cw_r[9:8] == 2'b10) && rup53_cw_w;
    wire inc14_bnd_w = (rnd_prec_r == 2'd1) && rup53_cw_w;
    wire inc43_std_w = (cw_r[9:8] == 2'b00) && rup24_cw_w;
    wire inc43_bnd_w = (rnd_prec_r == 2'd0) && rup24_cw_w;

    // sub=0:STD, 1:EXT64, 2:M32, 3:M64, 4:INT64N, 6:BND_RND (uses u_sub[2:0] -> 1 LUT!)
    wire rnd_inc3_w  = u_sub[2] ? (u_sub[1] ? inc3_bnd_w  : rup64_rn_w) :
                       u_sub[1] ? 1'b0 : (u_sub[0] ? rup64_cw_w : inc3_std_w);
    wire rnd_inc14_w = u_sub[2] ? (u_sub[1] ? inc14_bnd_w : 1'b0) :
                       u_sub[1] ? (u_sub[0] ? rup53_cw_w : 1'b0) : (u_sub[0] ? 1'b0 : inc14_std_w);
    wire rnd_inc43_w = u_sub[2] ? (u_sub[1] ? inc43_bnd_w : 1'b0) :
                       u_sub[1] ? (u_sub[0] ? 1'b0 : rup24_cw_w) : (u_sub[0] ? 1'b0 : inc43_std_w);
    wire rnd_rup_w   = rnd_inc43_w | rnd_inc14_w | rnd_inc3_w;

    // Direct 2-LUT rnd_cout67_w (cuts 2 LUTs / -1.8ns off R_r.m -> rnd_or6_hi_w -> rnd_cout67_w -> R_r.e!)
    wire [1:0] rnd_prec_std_w = cw_r[8] ? 2'd2 : (cw_r[9] ? 2'd1 : 2'd0);
    wire [1:0] rnd_prec_eff_w = u_sub[2] ? (u_sub[1] ? rnd_prec_r : 2'd2) :
                                u_sub[1] ? (u_sub[0] ? 2'd1 : 2'd0) :
                                           (u_sub[0] ? 2'd2 : rnd_prec_std_w);
    wire rnd_or6_lo_k    = rnd_or6_w[0] | rnd_or6_w[1];
    wire rnd_inx53_64_k  = (rnd_prec_eff_w == 2'd1) ? (R_r.m[13] | R_r.m[12] | rnd_or6_lo_k) : rnd_inx64_w;
    wire rnd_inx_w       = (rnd_prec_eff_w == 2'd0) ? (R_r.m[42] | rnd_or6_lo_k | rnd_or6_hi_w) : rnd_inx53_64_k;
    wire rnd_all1_eff_k  = rnd_c67_w && ((rnd_prec_eff_w == 2'd0) || (rnd_c43_w && ((rnd_prec_eff_w == 2'd1) || rnd_c14_w)));
    wire rnd_g_eff_k     = (rnd_prec_eff_w == 2'd0) ? R_r.m[42] : ((rnd_prec_eff_w == 2'd1) ? R_r.m[13] : R_r.m[2]);
    wire rnd_rc_rn_k     = (u_sub == 4'd4) || (cw_r[11:10] == 2'b00);
    wire rnd_rc_up_k     = (u_sub != 4'd4) && (((cw_r[11:10] == 2'b01) && R_r.s) || ((cw_r[11:10] == 2'b10) && !R_r.s));
    wire rnd_cout67_w    = rnd_all1_eff_k && ((rnd_rc_rn_k && rnd_g_eff_k) || (rnd_rc_up_k && rnd_inx_w));

    // 1-LUT carry-select merge -> pure rnd_post_m_w (ZERO overflow mux on fast path!)
    wire        rnd_use_lo_w  = rnd_inc3_w;
    wire        rnd_use_mid_w = rnd_inc14_w || (rnd_inc3_w && rnd_c14_w);
    wire        rnd_use_hi_w  = rnd_inc43_w || (rnd_use_mid_w && rnd_c43_w);
    wire [23:0] rnd_hi24_m_w  = rnd_use_hi_w ? rnd_inc_hi24_w : R_r.m[66:43];
    wire [28:0] rnd_mid29_m_w = (rnd_prec_eff_w == 2'd0) ? 29'd0 :
                                (rnd_use_mid_w ? rnd_inc_mid29_w : R_r.m[42:14]);
    wire [10:0] rnd_lo11_m_w  = (rnd_prec_eff_w != 2'd2) ? 11'd0 :
                                (rnd_use_lo_w ? rnd_inc_lo11_w : R_r.m[13:3]);
    wire [67:0] rnd_post_m_w  = {1'b0, rnd_cout67_w | rnd_hi24_m_w[23], rnd_hi24_m_w[22:0],
                                 rnd_mid29_m_w, rnd_lo11_m_w, 3'b000};

    // Pure-FF boundary trap check (R_r.e < emin || R_r.e >= emax -> traps to 3-cycle S_BND_CORE!)
    wire               r_e_lt_1_w         = R_r.e[17] || (R_r.e[16:0] == 17'd0);
    wire               r_e_ge_32766_w     = !R_r.e[17] && ((|R_r.e[16:15]) || (&R_r.e[14:1]));
    wire               r_e_lt_16257_w     = (R_r.e < 18'sd16257);
    wire               r_e_ge_16510_w     = (R_r.e >= 18'sd16510);
    wire               r_e_lt_15361_w     = (R_r.e < 18'sd15361);
    wire               r_e_ge_17406_w     = (R_r.e >= 18'sd17406);
    wire               rnd_e_bnd_w        = (u_sub == 4'd2) ? (r_e_lt_16257_w || r_e_ge_16510_w) :
                                            (u_sub == 4'd3) ? (r_e_lt_15361_w || r_e_ge_17406_w) :
                                                              (r_e_lt_1_w     || r_e_ge_32766_w);

    // Pure-FF exponent +1 for fast ROUND & BND_RND (selected at outermost 1-LUT right at R_r.e|d -> cuts 4 RESYN LUTs!)
    wire signed [17:0] r_e_p1_w           = R_r.e + 18'sd1;
    wire signed [17:0] r_e_c_w            = rnd_cout67_w ? r_e_p1_w : R_r.e;

    // Cold 100% pure-FF boundary helpers (used ONLY in BND_PRP sub=5 & BND_OVF sub=7 -> ZERO sticky path!)
    wire signed [17:0] rnd_emin_ff_w      = (rnd_fmt_r == 2'd2) ? 18'sd16257 : (rnd_fmt_r == 2'd3) ? 18'sd15361 : 18'sd1;
    wire signed [17:0] rnd_emax_ff_w      = (rnd_fmt_r == 2'd2) ? 18'sd16510 : (rnd_fmt_r == 2'd3) ? 18'sd17406 : 18'sd32766;
    wire        [11:0] rnd_wrap_hi12_ff_w = (rnd_fmt_r == 2'd2) ? 12'd3      : (rnd_fmt_r == 2'd3) ? 12'd24     : 12'd384;
    wire               rnd_e_lt_emin_ff_w = (R_r.e < rnd_emin_ff_w);
    wire               rnd_e_gt_emax_ff_w = (R_r.e > rnd_emax_ff_w);
    wire signed [17:0] rnd_den_diff_ff_w  = rnd_emin_ff_w - R_r.e;
    wire         [6:0] rnd_den_sh_ff_w    = ((|rnd_den_diff_ff_w[17:7]) || (rnd_den_diff_ff_w[6] && (|rnd_den_diff_ff_w[5:2])))
                                          ? 7'd68 : rnd_den_diff_ff_w[6:0];
    wire signed [17:0] rnd_e_wrap_up_ff_w = {R_r.e[17:6] + rnd_wrap_hi12_ff_w, R_r.e[5:0]};
    wire signed [17:0] rnd_e_wrap_dn_ff_w = {R_r.e[17:6] - rnd_wrap_hi12_ff_w, R_r.e[5:0]};
    wire               rnd_ovf_inf_ff_w   = (rnd_rc_r == 2'b00) || (rnd_rc_r == 2'b01 && R_r.s) || (rnd_rc_r == 2'b10 && !R_r.s);
    wire        [63:0] rnd_max_sig_ff_w   = (rnd_prec_r == 2'd0) ? 64'hFFFF_FF00_0000_0000 :
                                            (rnd_prec_r == 2'd1) ? 64'hFFFF_FFFF_FFFF_F800 :
                                                                   64'hFFFF_FFFF_FFFF_FFFF;
    wire        [63:0] rnd_ovf_m_ff_w     = rnd_ovf_inf_ff_w ? 64'h8000_0000_0000_0000 : rnd_max_sig_ff_w;

    // 6b. SINGLE UNIFIED 69-BIT ALU ADDER/SUBTRACTOR + 6-ALM RADIX-4 SRT FDIV SELECTOR (q in {-2,-1,0,+1,+2})!
    //     Reuses single 69-bit ALU (0 extra subtractors, 0 div_d3_r) & X_r.m / st_d_r for on-the-fly Q / QM!
    wire signed [5:0] srt_w8_w = $signed(R_r.m[65:60]);
    wire        [2:0] srt_d3_w = Y_r.m[65:63];
    wire signed [5:0] srt_t1_w = srt_d3_w[2] ? 6'sd3 : 6'sd2;
    logic signed [5:0] srt_t2_w;
    always_comb begin
        case (srt_d3_w)
            3'd0:    srt_t2_w = 6'sd6;
            3'd1:    srt_t2_w = 6'sd7;
            3'd2:    srt_t2_w = 6'sd8;
            3'd3:    srt_t2_w = 6'sd8;
            3'd4:    srt_t2_w = 6'sd9;
            3'd5:    srt_t2_w = 6'sd10;
            3'd6:    srt_t2_w = 6'sd11;
            default: srt_t2_w = 6'sd12;
        endcase
    end
    wire       srt_ge_t2_w = (srt_w8_w >=  srt_t2_w);
    wire       srt_ge_t1_w = (srt_w8_w >=  srt_t1_w);
    wire       srt_lt_n1_w = (srt_w8_w <  -srt_t1_w);
    wire       srt_lt_n2_w = (srt_w8_w <  -srt_t2_w);
    wire       srt_neg_w   = srt_lt_n1_w;
    wire [1:0] srt_mag_w   = (srt_ge_t2_w || srt_lt_n2_w) ? 2'd2 :
                             (srt_ge_t1_w || srt_lt_n1_w) ? 2'd1 : 2'd0;
    wire [67:0] srt_d_mul_w = (srt_mag_w == 2'd2) ? {2'b00, Y_r.m[66:3], 2'b00} :
                              (srt_mag_w == 2'd1) ? {3'b000, Y_r.m[66:3], 1'b0} : 68'd0;
    wire [1:0] srt_q_lo2_w  = srt_neg_w ? (srt_mag_w[1] ? 2'b10 : 2'b11) : srt_mag_w;
    wire [1:0] srt_qm_lo2_w = srt_neg_w ? (srt_mag_w[1] ? 2'b01 : 2'b10) :
                              (srt_mag_w == 2'd2) ? 2'b01 : (srt_mag_w == 2'd1) ? 2'b00 : 2'b11;
    wire [67:0] srt_q_nxt_w  = {srt_neg_w ? st_d_r[65:0] : X_r.m[65:0], srt_q_lo2_w};
    wire [67:0] srt_qm_nxt_w = {(!srt_neg_w && (srt_mag_w != 2'd0)) ? X_r.m[65:0] : st_d_r[65:0], srt_qm_lo2_w};

    wire        fild_sg_w     = act_mem_r[63];
    wire [63:0] fild_raw_w    = act_mem_r[63:0];
    wire        fild_is_z_w   = act_fild_z_r;

    wire [67:0] alu_a_cold_w = !h_div_r_sel[1] ? 68'd0 :
        h_div_r_sel[0] ? ((aux_s_r == 2'b00) ? {R_r.m[66:0], 1'b0} : R_r.m) :
                         ((aux_s_r == 2'b01) ? {3'b000, Y_r.m[66:3], 1'b0} : y_div68_w);
    wire [67:0] alu_b_cold_w = (h_div_r_sel == 2'd1) ? {X_r.m[65:0], 2'b01} :
                               (h_div_r_sel == 2'd2) ? R_r.m :
                               h_alu_sub_m[1]        ? {4'd0, fild_raw_w} : {4'd0, R_r.m[63:0]};

    wire [67:0] alu_a_w   = (h_alu_a_sel == 2'd1) ? (h_div_srt_step ? {R_r.m[65:0], 2'b00} : R_r.m) :
                            (h_alu_a_sel == 2'd2) ? {4'd0, R_r.m[66:3]} :
                            (h_alu_a_sel == 2'd3) ? alu_a_cold_w : X_r.m;
    wire [67:0] alu_b_w   = (h_alu_b_sel == 2'd1) ? (h_div_srt_step ? srt_d_mul_w : y_div68_w) :
                            (h_alu_b_sel == 2'd2) ? alu_b_cold_w :
                            (h_alu_b_sel == 2'd3) ? {67'd0, fint_rup_w} : Y_r.m;
    wire        alu_sub_w = h_div_srt_step        ? !srt_neg_w :
                            (h_alu_sub_m == 2'd3) ? fild_sg_w :
                            (h_alu_sub_m == 2'd2) ? eff_sub_r : h_alu_sub_m[0];

    assign      alu_res_w  = alu_sub_w ? ({1'b0, alu_a_w} - {1'b0, alu_b_w}) : ({1'b0, alu_a_w} + {1'b0, alu_b_w});
    wire        alu_ovf_w  = !alu_sub_w && alu_res_w[67];
    wire        alu_bor_w  =  alu_sub_w && alu_res_w[67];
    wire [64:0] fint_imag_w = alu_res_w[64:0];

    // 7. Single Pure-FF m32 / m64 Store Packer (deleted duplicate pack_rnd_st_w -> -180 ALMs!)
    wire        st_is_m32_ff_w = !act_fop_r[10]; // fop_op3==1 (m32) vs fop_op3==5 (m64)!
    wire [63:0] pack_fp_st_w   = st_is_m32_ff_w
        ? {32'd0,
           R_r.s,
           (R_r.c == XC_ZERO) ? 31'd0 :
           (R_r.c == XC_INF)  ? {8'hFF, 23'd0} :
           (R_r.c == XC_QNAN || R_r.c == XC_SNAN) ? {8'hFF, 1'b1, R_r.m[64:43]} :
           {R_r.m[66] ? {~R_r.e[7], R_r.e[6:0]} : 8'd0, R_r.m[65:43]}}
        : {R_r.s,
           (R_r.c == XC_ZERO) ? 63'd0 :
           (R_r.c == XC_INF)  ? {11'h7FF, 52'd0} :
           (R_r.c == XC_QNAN || R_r.c == XC_SNAN) ? {11'h7FF, 1'b1, R_r.m[64:14]} :
           {R_r.m[66] ? {~R_r.e[10], R_r.e[9:0]} : 11'd0, R_r.m[65:14]}};

    // 8. Pure-FF RAM Write & TOP Update (2-LUT M10K write-data mux -> kills -1.37 ns ucode_rom->ram_a/b!)
    logic        ram_we_w;
    logic  [7:0] ram_waddr_w;

    // Pure-FF 3-bit class-tag CMP exception check (used ONLY for UOP_CMP + RW_POP_FOP -> 2-uop FCOM!)
    wire       cmp_unord_w = (X_r.c == XC_QNAN || X_r.c == XC_SNAN || X_r.c == XC_UNS ||
                              Y_r.c == XC_QNAN || Y_r.c == XC_SNAN || Y_r.c == XC_UNS || pend_exc_r[6]);
    wire       cmp_ie_w    = cmp_unord_w && ((u_sub == 4'd0) || X_r.c == XC_SNAN || Y_r.c == XC_SNAN || X_r.c == XC_UNS || Y_r.c == XC_UNS);
    wire       cmp_de_w    = !cmp_unord_w && ((X_r.c == XC_DEN) || (Y_r.c == XC_DEN));
    // UOP_CMP only uses FLOW_BR+FLAG_Q (never R_r.e / rnd_fast_w -> severs R_r.e -> ram_a -0.566ns!)
    wire [7:0] cmp_exc_w   = ((u_op == UOP_CMP) && (u_sub <= 4'd1) && !((u_flow == FLOW_BR) && flag_q_r))
                           ? ((cmp_ie_w ? XE_IE : 8'd0) | (cmp_de_w ? XE_DE : 8'd0)) : 8'd0;
    // Pure-FF FIST overflow flag_q_r (pre-computed in FIST ROUND)
    wire [7:0] fist_exc_w  = ((u_op == UOP_FIST) && (u_sub >= 4'd4))
                           ? (((u_sub == 4'd4) || flag_q_r) ? XE_IE :
                              ((aux_s_r[0] ? XE_PE : 8'd0) | (aux_s_r[1] ? XE_C1 : 8'd0)))
                           : 8'd0;
    // Fast ROUND commit (rnd_fast_w guarantees cw_r[5]=1 & interior normal -> ONLY PE/C1, NEVER affects pop_wok_w!)
    wire [7:0] rnd_exc_fast_w = ((u_op == UOP_ROUND) && is_cond_done_w)
                              ? ((rnd_inx_w ? XE_PE : 8'd0) | (rnd_rup_w ? XE_C1 : 8'd0)) : 8'd0;
    wire [7:0] wok_pend_w  = pend_exc_r | cmp_exc_w | fist_exc_w;
    wire [7:0] eff_pend_w  = wok_pend_w | rnd_exc_fast_w;
    assign wok_now_w = x87_write_ok(pend_exc_r, cw_r, fop_is_store);
    assign pop_wok_w = x87_write_ok(wok_pend_w, cw_r, fop_is_store);
    wire [2:0] dst_arch_w  = top_r + act_dst_off_r;
    wire [2:0] push_arch_w = top_r - 3'd1;

    wire [79:0] pack_r80_w    = pack_m80(R_r);

    // Direct 1-LUT/bit M10K RAM write-data mux (5-input 6-LUT: {pack_r80_w, act_mem_r, ra_q, 0} -> -79 LUTs!)
    wire        ram_ws1_w       = !pend_rw_v_r && (h_ram_use_ra || h_ram_use_zero);
    wire        ram_ws0_w       = !pend_rw_v_r && (h_ram_use_zero || (!h_ram_use_ra && h_ram_ff_sel[0]));
    wire [78:0] ram_w79_eff_w   = ram_ws1_w ? (ram_ws0_w ? 79'd0           : ra_q[78:0])
                                            : (ram_ws0_w ? act_mem_r[78:0] : pack_r80_w[78:0]);
    wire        ram_ff_s_w      = h_ram_ff_sel[0] ? act_mem_r[79] : pack_r80_w[79];
    wire        ram_ra_s_w      = (h_ram_ff_sel == 2'd1) ? !ra_q[79] :
                                  (h_ram_ff_sel == 2'd2) ? 1'b0 : ra_q[79];
    wire        ram_ws_eff_w    = pend_rw_v_r    ? R_r.s :
                                  h_ram_use_zero ? (X_r.s ^ Y_r.s) :
                                  h_ram_use_ra   ? ram_ra_s_w : ram_ff_s_w;
    wire        rnd_mid_w       = (r_e_c_w[14:12] == 3'b011) || (r_e_c_w[14:12] == 3'b100);
    wire        r_is_norm_w     = (R_r.c == XC_NORM) && R_r.m[66] && (R_r.e[14:0] != 15'd0) && (R_r.e[14:0] != 15'h7FFF);
    wire        r_is_mid_w      = r_is_norm_w && ((R_r.e[14:12] == 3'b011) || (R_r.e[14:12] == 3'b100));
    wire  [3:0] r_tag4_w        = {r_is_norm_w, (R_r.c == XC_ZERO), (R_r.c == XC_INF), r_is_mid_w};
    wire  [3:0] ram_ff_tag_w    = h_ram_ff_sel[0] ? act_mem_tag4_r : r_tag4_w;
    wire  [3:0] ram_wtag_w      = h_ram_def_rw   ? {3'b100, rnd_mid_w} :
                                  h_ram_use_zero ? 4'b0100 :
                                  h_ram_use_ra   ? ra_q[83:80] : ram_ff_tag_w;
    wire  [3:0] ram_wtag_eff_w  = pend_rw_v_r ? pend_rw_tag4_r : ram_wtag_w;

    wire        is_def_rw_cand_w = h_ram_def_rw;
    wire  [2:0] dst_phys_slot_w  = rmap_rel_r[act_dst_off_r];
    wire  [2:0] push_phys_slot_w = rmap_rel_r[7];
    wire  [7:0] def_rw_addr_w    = {5'd0, dst_phys_slot_w};
    wire        def_rw_set_w     = !reset && !abort_op && uop_active && !br_flagq_w && is_def_rw_cand_w && wok_now_w;

    always_comb begin
        ram_we_w    = 1'b0;
        ram_waddr_w = 8'd0;

        if (uop_active && !br_flagq_w && !is_def_rw_cand_w) begin
            if ((u_op == UOP_ENV) && (u_sub == 4'd7)) begin
                ram_we_w    = 1'b1;
                ram_waddr_w = {5'd0, rmap_rel_r[idx_r[2:0]]};
            end else begin
                case (u_rw)
                    RW_R_DST, RW_X_DST: begin
                        if (wok_now_w) begin
                            ram_we_w    = 1'b1;
                            ram_waddr_w = {5'd0, dst_phys_slot_w};
                        end
                    end
                    RW_R_PUSH, RW_X_PUSH: begin
                        if (wok_now_w) begin
                            ram_we_w    = 1'b1;
                            ram_waddr_w = {5'd0, push_phys_slot_w};
                        end
                    end
                    RW_R_TEMP: begin
                        ram_we_w    = 1'b1;
                        ram_waddr_w = rsel_to_addr(u_rb, fop_sti, 3'd0, 8'd0, 8'd0, rmap_rel_r);
                    end
                    default: ;
                endcase
            end
        end
    end

    wire        ram_we_eff_w    = pend_rw_v_r || ram_we_w;
    wire  [7:0] ram_waddr_eff_w = pend_rw_v_r ? pend_rw_addr_r : ram_waddr_w;
    wire [83:0] ram_wdata_eff_w = {ram_wtag_eff_w, ram_ws_eff_w, ram_w79_eff_w};

    assign in_consume_w = uop_active && (u_op == UOP_ENV) &&
                          ((u_sub == 4'd4) || (u_sub == 4'd5) || (u_sub == 4'd6) || (u_sub == 4'd7)) && in_q_r;

    // -------------------------------------------------------------------------
    // Synchronous M10K ROM / RAM & MLAB FIFO Reads & Writes
    // -------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        uop_q  <= ucode_rom[pc_nxt_w];
        disp_q <= disp_rom[disp_addr_w];
        if (ram_we_eff_w) begin
            ram_a[ram_waddr_eff_w] <= ram_wdata_eff_w;
            ram_b[ram_waddr_eff_w] <= ram_wdata_eff_w;
        end
        ra_ram_q      <= ram_a[ra_addr_w];
        rb_ram_q      <= ram_b[rb_addr_w];
        ra_byp_r      <= ram_we_eff_w && (ram_waddr_eff_w == ra_addr_w);
        rb_byp_r      <= ram_we_eff_w && (ram_waddr_eff_w == rb_addr_w);
        // def_rw_set_w only fires on instruction-ending RNDW -> consumer is ALWAYS ra_pre_addr_w / rb_pre_addr_w!
        ra_pend_byp_r <= def_rw_set_w && !(|ra_pre_addr_w[7:3]) && (dst_phys_slot_w == ra_pre_addr_w[2:0]);
        rb_pend_byp_r <= def_rw_set_w && !(|rb_pre_addr_w[7:3]) && (dst_phys_slot_w == rb_pre_addr_w[2:0]);
        ram_wdata_q   <= ram_wdata_eff_w;
    end

    always_ff @(posedge clk) begin
        if (reset) begin
            pend_rw_v_r    <= 1'b0;
            pend_rw_hold_r <= 1'b0;
            pend_rw_addr_r <= 8'd0;
            pend_rw_tag4_r <= 4'd0;
        end else begin
            pend_rw_v_r <= def_rw_set_w;
            if (def_rw_set_w) begin
                pend_rw_addr_r <= def_rw_addr_w;
                pend_rw_tag4_r <= {3'b100, rnd_mid_w};
            end
            if (abort_op) begin
                pend_rw_hold_r <= 1'b0;
            end else if (launch_from_buf_w) begin
                pend_rw_hold_r <= def_rw_set_w && disp_hit_now_w && q_head_w1_ram_w;
            end else begin
                pend_rw_hold_r <= 1'b0;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (!reset && !abort_op && buffer_cmd_w) begin
            cmdq_mem[q_tail_r] <= {cmd_w1_ram_w, cmd_suppress_pop, cmd_qkind_static_w, cmd_attr_w, cmd_mcls_w, cmd_mem_conv_w};
        end
    end

    // -------------------------------------------------------------------------
    // Factored Wide-Datapath Control & Pre-Decoded Flat Mux Decoder
    // -------------------------------------------------------------------------
    wire signed [17:0] ediff_xy_w = X_r.e - Y_r.e; // Pure FF (severs ram_b from PREM/DIV/R_r.e!)
    wire exp_lt_w    = ediff_xy_w[17];
    wire exp_eq_w    = (X_r.e == Y_r.e);
    // Shared 69-bit ALU supplies mag_lt_w & mag_eq_w for CMP/ADD (deletes 68b < and == comparators -> -130 cells!)
    wire mag_lt_w    = alu_res_w[68];
    wire [3:0] mag_eq_q_w = {
        (alu_res_w[67:51] == 17'd0),
        (alu_res_w[50:34] == 17'd0),
        (alu_res_w[33:17] == 17'd0),
        (alu_res_w[16:0]  == 17'd0)
    };
    wire mag_eq_w    = &mag_eq_q_w;
    wire xy_y_gt_x_w = (!exp_eq_w && exp_lt_w) || (exp_eq_w && mag_lt_w);
    wire both_norm_xy_w = (X_r.c == XC_NORM) && (Y_r.c == XC_NORM);

    // Power-of-2 FIST overflow check computed during FIST ROUND (u_sub==3) on alu_res_w[64:0] -> latched into flag_q_r!
    wire fist_lo15_nz = |alu_res_w[14:0];
    wire fist_lo31_nz = fist_lo15_nz | (|alu_res_w[30:15]);
    wire fist_lo63_nz = fist_lo31_nz | (|alu_res_w[62:31]);
    wire fist_hi16_nz = |alu_res_w[64:16];
    wire fist_hi32_nz = |alu_res_w[64:32];
    wire fist_ovf_alu_w =
        (fist_w_r == 3'd0) ? (fist_hi16_nz || (alu_res_w[15] && (!R_r.s || fist_lo15_nz))) :
        (fist_w_r == 3'd1) ? (fist_hi32_nz || (alu_res_w[31] && (!R_r.s || fist_lo31_nz))) :
                             (alu_res_w[64] || (alu_res_w[63] && (!R_r.s || fist_lo63_nz)));
    wire [63:0] fist_indef_w =
        (u_sub == 4'd4) ? (((fop_op3 == 3'd7) && (fop_reg != 3'd7)) ? 64'h0000_0000_0000_8000 :
                           (fop_op3 == 3'd3)                         ? 64'h0000_0000_8000_0000 :
                                                                       64'h8000_0000_0000_0000) :
        (fist_w_r == 3'd0) ? 64'h0000_0000_0000_8000 :
        (fist_w_r == 3'd1) ? 64'h0000_0000_8000_0000 :
                             64'h8000_0000_0000_0000;
    wire [63:0] fist_res64_w = ((u_sub == 4'd4) || flag_q_r) ? fist_indef_w :
                               (R_r.s ? alu_res_w[63:0] : R_r.m[63:0]);

    // 5-bit BCD div-by-10 helper (replaces 18-nibble double-dabble hardware -> ~3 LUTs!)
    wire [4:0] bcd_t5_w   = {R_r.m[3:0], X_r.m[59]};
    wire       bcd_ge10_w = (bcd_t5_w >= 5'd10);
    wire [3:0] bcd_r4_w   = bcd_ge10_w ? 4'(bcd_t5_w - 5'd10) : bcd_t5_w[3:0];

    // FXTRACT / K_TO_R 18-bit signed magnitude & fast 0-carry-chain zero check (kills ucode_rom->R_r.c!)
    wire signed [17:0] fx_in18_w  = (u_sub == 4'd1) ? sqrt_eu_w : exp_k_r;
    wire        [17:0] fx_abs18_w = fx_in18_w[17] ? (18'd0 - fx_in18_w) : fx_in18_w;
    wire               fx_is_z_w  = (u_sub == 4'd1) ? (X_r.e == 18'sd16383) : (exp_k_r == 18'sd0);

    // EXP_TBL kmag & LUT (ZERO 63-bit WideOr21 & ZERO 18-bit carry-chain comparators -> cuts X_r.e->R_r.e!)
    wire exp_e_lt_w = X_r.e[17] || ((X_r.e[16:14] == 3'd0) && (!(&X_r.e[13:3]) || (X_r.e[2:0] < 3'd3)));
    wire exp_e_ge_w = !X_r.e[17] && ((|X_r.e[16:14]) || (&X_r.e[13:0]));
    logic [4:0] exp_kmag_w;
    logic signed [5:0] exp_ks_w;
    always_comb begin
        logic [4:0] base_k;
        logic g_b;
        if (X_r.c == XC_ZERO || exp_e_lt_w) begin
            exp_kmag_w = 5'd0;
        end else if (exp_e_ge_w) begin
            exp_kmag_w = 5'd8;
        end else begin
            case (X_r.e[1:0]) // 16382->2, 16381->1, 16380->0, 16379->3
                2'd2: begin base_k = {2'b00, X_r.m[66:64]}; g_b = X_r.m[63]; end
                2'd1: begin base_k = {3'b000, X_r.m[66:65]}; g_b = X_r.m[64]; end
                2'd0: begin base_k = {4'b0000, X_r.m[66]}; g_b = X_r.m[65]; end
                default: begin base_k = 5'd0; g_b = X_r.m[66]; end
            endcase
            exp_kmag_w = base_k + {4'd0, g_b};
            if (exp_kmag_w > 5'd8) exp_kmag_w = 5'd8;
        end
        exp_ks_w = X_r.s ? (6'sd0 - $signed({1'b0, exp_kmag_w})) : $signed({1'b0, exp_kmag_w});
    end

    wire [64:0] trig_qi_w = flag_q_r ? {1'b0, R_r.m[66:3]} : fint_imag_w;

    wire [67:0] mul_m_w = mul_prod128_w[127]
        ? {1'b0, mul_prod128_w[127:64], mul_prod128_w[63], mul_prod128_w[62], |mul_prod128_w[61:0]}
        : {1'b0, mul_prod128_w[126:63], mul_prod128_w[62], mul_prod128_w[61], |mul_prod128_w[60:0]};

    // Parallel pre-shifted Radix-4 SRT FDIV / 1-bit SQRT / PREM next-R (div_use_s1_w drives ONLY 1 final 2:1 LUT!)
    wire        div_sh1_w = (h_div_r_sel == 2'd0) && (cnt_r != 7'd0);
    wire        div_sh2_w = (h_div_r_sel == 2'd1) && (cnt_r != 7'd0);
    wire [67:0] div_s1_sh_w = div_sh2_w ? {alu_res_w[65:0], st_d_r[65:64]} :
                              div_sh1_w ? {alu_res_w[66:0], 1'b0} : alu_res_w[67:0];
    wire [67:0] div_rm_sh_w = div_sh2_w ? {R_r.m[65:0],     st_d_r[65:64]} :
                              div_sh1_w ? {R_r.m[66:0],     1'b0} : R_r.m;
    wire [67:0] div_rem_sh_w = h_div_srt_step ? alu_res_w[67:0] :
                               h_div_step0    ? (div_rem_ge_w ? alu_res_w[67:0] : {alu_res_w[66:0], 1'b0}) :
                                                (div_use_s1_w ? div_s1_sh_w : div_rm_sh_w);
    wire [67:0] div_r_init_w = ((u_op == UOP_DIV) || ((u_op == UOP_PREM) && (u_sub == 4'd0))) ? {4'b0000, X_r.m[66:3]} :
                               (u_op == UOP_SQRT) ? (sqrt_eu_w[0] ? {66'd0, X_r.m[66:65]} : {67'd0, X_r.m[66]}) :
                               ((u_op == UOP_BCD) ? {64'd0, bcd_r4_w} : {1'b0, R_r.m[63:0], 3'b000});

    // Shared 18-bit R_r.e increment/decrement/shift-subtract adder (NORM SHL uses unconditional lzr_r!)
    wire               r_e_is_sub_w = (u_op == UOP_NORM) || (u_op == UOP_DIV);
    wire signed [17:0] r_e_step_w   = (u_op == UOP_NORM) ? {11'd0, lzr_r} : 18'sd1;
    wire signed [17:0] r_e_inc_w    = r_e_is_sub_w ? (R_r.e - r_e_step_w) : (R_r.e + r_e_step_w);

    // Pre-decoded wide-register write-enables & selects (ZERO u_op/u_sub decode on R_r.m top mux!)
    wire        nan_x_w     = (X_r.c == XC_QNAN || X_r.c == XC_SNAN);
    wire        nan_y_w     = (Y_r.c == XC_QNAN || Y_r.c == XC_SNAN);
    wire        nan_pick_x_w = (nan_x_w && nan_y_w) ? !cmp_lt_r : nan_x_w; // Pure FF! Zero 68b mag_lt_w!

    wire        x_m_we_w    = !reset && !abort_op && uop_active && (
                                  h_x_m_we ||
                                  ((u_op == UOP_ALIGN) && (u_sub == 4'd0) && sh_swap_r && !align_skip_w) ||
                                  ((u_op == UOP_LOOP) && (u_sub == 4'd3) && (cnt_r != 7'd0))
                              );
    wire        x_m_clr_w   = (u_op == UOP_SQRT) && (u_sub <= 4'd1);
    wire  [1:0] x_m_sel_w   = h_x_m_sel;

    wire        y_m_we_w    = !reset && !abort_op && uop_active && (
                                  h_y_m_we ||
                                  ((u_op == UOP_ALIGN) && (u_sub == 4'd0) && !align_skip_w)
                              );
    wire  [1:0] y_m_sel_w   = h_y_m_sel;

    wire        rnd_m_we_w  = !u_sub[2]        ? (!rnd_skip_w && !rnd_is_spec_w && !rnd_e_bnd_w) :
                              (u_sub == 4'd4)  ? (!rnd_skip_w && !rnd_is_spec_w && !r_e_lt_1_w)  :
                              (u_sub == 4'd6)  ? 1'b1 :
                              (u_sub == 4'd7)  ? (!rnd_was_den_r && rnd_e_gt_emax_ff_w && cw_r[3]) : 1'b0;
    wire        r_m_we_w    = uop_active && (
                                  (h_r_m_we && !((u_op == UOP_FSCALE) && (u_sub == 4'd5) && flag_q_r)) ||
                                  (h_r_m_zfast && add_zfast_ok_w) ||
                                  ((u_op == UOP_NORM) && (u_sub == 4'd1) &&
                                   ((u_flow != FLOW_BR) || (!R_r.m[66] && !R_r.z && !flag_q_r))) ||
                                  ((u_op == UOP_ROUND) && rnd_m_we_w) ||
                                  ((u_op == UOP_PREM) && (u_sub == 4'd1) && !flag_q_r)
                              );
    // Direct M10K 2-bit binary select + split lo/hi R_r.m mux control (kills fo=205 Decoder24~1 -> R_r.m -5.234ns S02 #1!)
    (* keep *) wire       r_m_top_s1_lo_k = h_r_m_top[1];
    (* keep *) wire       r_m_top_s1_hi_k = h_r_m_top[1];
    (* keep *) wire       r_m_top_s0_lo_k = h_r_m_top[0];
    (* keep *) wire       r_m_top_s0_hi_k = h_r_m_top[0];
    wire [2:0] r_m_sel_w = (h_r_m_sel == 3'd1)
                         ? (u_op[0] ? (nan_pick_x_w ? 3'd4 : 3'd5)
                                    : (((X_r.c == XC_ZERO) && (Y_r.c == XC_ZERO)) ? 3'd7 :
                                       (Y_r.c == XC_ZERO) ? 3'd4 : 3'd5))
                         : h_r_m_sel;
    (* keep *) wire [2:0] r_m_sel_lo_k = r_m_sel_w;
    (* keep *) wire [2:0] r_m_sel_hi_k = r_m_sel_w;
    (* keep *) wire       r_m_div_fin_lo_k = (u_op == UOP_DIV) && (u_sub == 4'd3);
    (* keep *) wire       r_m_div_fin_hi_k = (u_op == UOP_DIV) && (u_sub == 4'd3);

    wire        st_d_we_w   = !reset && !abort_op && uop_active && (
                                  h_st_d_we ||
                                  ((u_op == UOP_PACKST) && (u_sub != 4'd3) && (u_sub != 4'd6) && !br_flagq_w)
                              );
    wire  [2:0] st_d_sel_w  = h_st_d_sel;

    logic        x_meta_we, y_meta_we, r_meta_we, r_e_we;
    logic        x_z_n, y_z_n, r_z_n;
    logic  [2:0] x_c_n, y_c_n, r_c_n;
    logic        x_s_n, y_s_n, r_s_n;
    logic signed [17:0] x_e_n, y_e_n, r_e_n;
    logic  [3:0] r_const_top4_w;
    logic        r_imm_use_int_w;
    wire         r_nan_q_w  = (u_op == UOP_SPECIAL) && (u_sub <= 4'd1);
    logic [15:0] st16_w;

    // Compact 3:1 r_imm_m_w + direct 2-LUT r_imm_use_int_c (severs 300-line case(u_op) from R_r.m[32..34]!)
    wire        r_fx_abs_sel_w = (u_op == UOP_FSCALE) && ((u_sub == 4'd1) || (u_sub == 4'd9));
    wire        r_bnd_ovf_m_w  = (u_op == UOP_ROUND) && (u_sub == 4'd7);
    wire        r_imm_use_int_c = r_bnd_ovf_m_w || (u_op == UOP_FILD) ||
                                  ((u_op == UOP_FSCALE) &&
                                   ((u_sub == 4'd1) || (u_sub == 4'd9) || (u_sub == 4'd5) ||
                                    ((u_sub == 4'd3) && (fint_z_w || !fint_imag_w[64]))));
    (* keep *) wire r_imm_int_lo_k = r_imm_use_int_c;
    (* keep *) wire r_imm_int_hi_k = r_imm_use_int_c;
    wire [63:0] r_int64_w      = r_bnd_ovf_m_w  ? rnd_ovf_m_ff_w :
                                 r_fx_abs_sel_w ? {46'd0, fx_abs18_w} : alu_res_w[63:0];
    wire [67:0] r_imm_m_w      = {
        r_imm_int_hi_k ? {1'b0, r_int64_w[63:31]} : {r_const_top4_w, 30'd0},
        r_imm_int_lo_k ? {r_int64_w[30:0], 3'b000} : 34'd0
    };

    // Fast top-level FSCALE 3/5 exponent select (2 LUTs from fint_z_w -> R_r.e!)
    wire signed [17:0] fsc_35_e_w  = (u_sub == 4'd5)
                                   ? (trig_z_w ? 18'sd0 : (18'sd16383 + 18'sd63))
                                   : (fint_z_w ? 18'sd0 : (fint_imag_w[64] ? (18'sd16383 + 18'sd64) : (18'sd16383 + 18'sd63)));

    // Zero-carry-chain FSCALE SCALE_PRP (sub=11) signed integer truncation of Y -> exp_k_r!
    wire fsc_lt0_w  = (Y_r.c == XC_ZERO) || Y_r.e[17] || (!(|Y_r.e[16:14]) && !(&Y_r.e[13:0]));
    wire fsc_ge16_w = !Y_r.e[17] && ((|Y_r.e[16:15]) || (Y_r.e[14] && ((|Y_r.e[13:4]) || (&Y_r.e[3:0]))));
    logic [17:0] fsc_shift_w;
    always_comb begin
        case (Y_r.e[3:0])
            4'hF: fsc_shift_w = {17'd0, Y_r.m[66]};
            4'h0: fsc_shift_w = {16'd0, Y_r.m[66:65]};
            4'h1: fsc_shift_w = {15'd0, Y_r.m[66:64]};
            4'h2: fsc_shift_w = {14'd0, Y_r.m[66:63]};
            4'h3: fsc_shift_w = {13'd0, Y_r.m[66:62]};
            4'h4: fsc_shift_w = {12'd0, Y_r.m[66:61]};
            4'h5: fsc_shift_w = {11'd0, Y_r.m[66:60]};
            4'h6: fsc_shift_w = {10'd0, Y_r.m[66:59]};
            4'h7: fsc_shift_w = { 9'd0, Y_r.m[66:58]};
            4'h8: fsc_shift_w = { 8'd0, Y_r.m[66:57]};
            4'h9: fsc_shift_w = { 7'd0, Y_r.m[66:56]};
            4'hA: fsc_shift_w = { 6'd0, Y_r.m[66:55]};
            4'hB: fsc_shift_w = { 5'd0, Y_r.m[66:54]};
            4'hC: fsc_shift_w = { 4'd0, Y_r.m[66:53]};
            4'hD: fsc_shift_w = { 3'd0, Y_r.m[66:52]};
            default: fsc_shift_w = {2'd0, Y_r.m[66:51]};
        endcase
    end
    wire signed [17:0] fsc_mag_w    = fsc_lt0_w ? 18'sd0 : (fsc_ge16_w ? 18'sd65536 : $signed(fsc_shift_w));
    wire signed [17:0] fsc_signed_w = Y_r.s ? (18'sd0 - fsc_mag_w) : fsc_mag_w;

    always_comb begin
        x_meta_we = 1'b0; x_z_n = X_r.z; x_c_n = X_r.c; x_s_n = X_r.s; x_e_n = X_r.e;
        y_meta_we = 1'b0; y_z_n = Y_r.z; y_c_n = Y_r.c; y_s_n = Y_r.s; y_e_n = Y_r.e;
        r_meta_we = 1'b0; r_z_n = R_r.z; r_c_n = R_r.c; r_s_n = R_r.s;
        r_e_we    = 1'b0; r_e_n = 18'sd0;
        r_const_top4_w  = 4'b0000;
        r_imm_use_int_w = 1'b0;
        st16_w          = cw_r;

        if (uop_active) begin
            case (u_op)
                UOP_UNPACK: begin
                    if ((u_sub != 4'd4) && (u_sub != 4'd7) && (u_sub != 4'd14)) begin
                        x_meta_we = 1'b1;
                        x_z_n = h_unp_rrb ? R_r.z : unp_x_w.z;
                        x_c_n = h_unp_rrb ? R_r.c : unp_x_w.c;
                        x_s_n = h_unp_rrb ? R_r.s : unp_x_w.s;
                        x_e_n = h_unp_rrb ? R_r.e : unp_x_w.e;
                    end
                    if ((u_sub <= 4'd2) || (u_sub == 4'd4) || ((u_sub >= 4'd8) && (u_sub <= 4'd11)) || (u_sub == 4'd15)) begin
                        y_meta_we = 1'b1;
                        y_z_n = (u_sub == 4'd11) ? R_r.z : unp_y_w.z;
                        y_c_n = (u_sub == 4'd11) ? R_r.c : unp_y_w.c;
                        y_s_n = (u_sub == 4'd11) ? R_r.s : unp_y_w.s;
                        y_e_n = (u_sub == 4'd11) ? R_r.e : unp_y_w.e;
                    end
                    if ((u_sub == 4'd5) || (u_sub == 4'd6) || (u_sub == 4'd7) || (u_sub == 4'd12) || (u_sub == 4'd14)) begin
                        r_meta_we = 1'b1; r_e_we = 1'b1;
                        r_z_n = (unp_r_w.c == XC_ZERO); r_c_n = unp_r_w.c; r_s_n = unp_r_w.s;
                    end else if (h_unp_ad) begin
                        logic eff_x_s, eff_y_s;
                        eff_x_s = h_unp_rrb ? R_r.s     : (ra_q[79] ^ (fop_is_sub && fop_rev));
                        eff_y_s = h_unp_rrb ? unp_b_w.s : (unp_b_w.s ^ (fop_is_sub && !fop_rev));
                        r_meta_we = 1'b1; r_e_we = 1'b1; r_c_n = XC_NORM; r_z_n = 1'b0;
                        r_s_n = exp_lt_ab_w ? eff_y_s : eff_x_s;
                    end else if (u_sub <= 4'd2) begin
                        r_meta_we = 1'b1; r_e_we = 1'b1; r_c_n = XC_NORM; r_z_n = 1'b0;
                        r_s_n = ra_q[79] ^ unp_b_w.s;
                    end
                end

                UOP_PREP_AD: begin
                    logic sub_op, rev_op, eff_x_s, eff_y_s;
                    sub_op  = (u_sub == 4'd0) ? fop_is_sub : (u_sub == 4'd2);
                    rev_op  = (u_sub == 4'd0) ? fop_rev    : 1'b0;
                    eff_x_s = X_r.s ^ (sub_op && rev_op);
                    eff_y_s = Y_r.s ^ (sub_op && !rev_op);
                    r_e_n   = exp_lt_w ? Y_r.e : X_r.e;
                    if (both_norm_xy_w) begin
                        r_meta_we = 1'b1; r_e_we = 1'b1; r_c_n = XC_NORM; r_z_n = 1'b0;
                        r_s_n = exp_lt_w ? eff_y_s : eff_x_s;
                    end
                end

                UOP_ADD: begin
                    case (u_sub)
                        4'd0, 4'd1, 4'd2: begin
                            r_meta_we = 1'b1;
                            r_z_n     = alu_sub_w && mag_eq_w;
                            // Unconditional r_e_we (h_r_e_top==2'b00 -> 1-LUT alu_ovf_w select at R_r.e|d -> cuts 4 LUTs after Add38!)
                            r_e_we    = 1'b1;
                        end
                        4'd3, 4'd4, 4'd5: begin
                            r_meta_we = 1'b1; r_e_we = 1'b1;
                            r_z_n = (X_r.c == XC_ZERO); r_c_n = X_r.c;
                            r_s_n = (u_sub == 4'd4) ? !X_r.s : (u_sub == 4'd5) ? 1'b0 : X_r.s;
                        end
                        4'd6: begin
                            r_meta_we = 1'b1; r_e_we = 1'b1;
                            r_z_n = 1'b1; r_c_n = XC_ZERO; r_e_n = 18'sd0;
                            r_s_n = eff_sub_r ? (cw_r[11:10] == 2'b01) : X_r.s;
                        end
                        4'd7: begin
                            r_meta_we = 1'b1; r_e_we = 1'b1;
                            r_z_n = (Y_r.c == XC_ZERO); r_c_n = Y_r.c; r_s_n = Y_r.s;
                        end
                        4'd8: begin
                            r_e_n = ((X_r.c == XC_ZERO) && (Y_r.c == XC_ZERO)) ? 18'sd0 :
                                    (Y_r.c == XC_ZERO) ? X_r.e : Y_r.e;
                            if (add_zfast_ok_w) begin
                                r_meta_we = 1'b1; r_e_we = 1'b1;
                                if ((X_r.c == XC_ZERO) && (Y_r.c == XC_ZERO)) begin
                                    r_z_n = 1'b1; r_c_n = XC_ZERO;
                                    r_s_n = eff_sub_r ? (cw_r[11:10] == 2'b01) : eff_y_s_r;
                                end else if (Y_r.c == XC_ZERO) begin
                                    r_z_n = 1'b0; r_c_n = XC_NORM;
                                    r_s_n = X_r.s ^ (fop_is_sub && fop_rev);
                                end else begin
                                    r_z_n = 1'b0; r_c_n = XC_NORM;
                                    r_s_n = eff_y_s_r;
                                end
                            end
                        end
                        default: ;
                    endcase
                end

                UOP_NORM: begin
                    if (u_sub == 4'd0) begin // CLZ: unconditional r_meta_we + late 1-LUT R_r.z override!
                        r_meta_we = 1'b1;
                        if (r_m64_z_w && (R_r.m[2:0] == 3'd0)) begin
                            r_c_n = XC_ZERO;
                        end
                    end else if (u_sub == 4'd1) begin // SHL (uses unconditional lzr_r!)
                        if ((lzr_r != 7'd0) && ((u_flow != FLOW_BR) || (!R_r.m[66] && !R_r.z && !flag_q_r))) begin
                            r_meta_we = 1'b1; r_e_we = 1'b1; r_c_n = XC_NORM; r_z_n = 1'b0;
                        end
                    end
                end

                UOP_ROUND: begin
                    if (!u_sub[2]) begin // STD / EXT64 / M32 / M64 (interior normal only!)
                        if (!rnd_skip_w && !rnd_is_spec_w && !rnd_e_bnd_w) begin
                            r_meta_we = 1'b1; r_e_we = 1'b1; r_c_n = XC_NORM; r_z_n = 1'b0;
                        end
                    end else if (u_sub == 4'd4) begin // INT64N
                        if (!rnd_skip_w && !rnd_is_spec_w) begin
                            r_meta_we = 1'b1;
                            if (r_e_lt_1_w) begin
                                r_c_n = XC_ZERO; r_z_n = 1'b1;
                            end else begin
                                r_e_we = 1'b1; r_c_n = XC_NORM; r_z_n = 1'b0;
                            end
                        end
                    end else if (u_sub == 4'd5) begin // BND_PRP
                        r_e_n = cw_r[4] ? rnd_emin_ff_w : rnd_e_wrap_up_ff_w;
                        if (rnd_e_lt_emin_ff_w) r_e_we = 1'b1;
                    end else if (u_sub == 4'd6) begin // BND_RND
                        r_e_we = 1'b1;
                    end else if (u_sub == 4'd7) begin // BND_OVF (100% pure-FF post-round resolution!)
                        r_meta_we = 1'b1;
                        r_e_n     = rnd_was_den_r ? rnd_emin_ff_w :
                                    (!cw_r[3] ? rnd_e_wrap_dn_ff_w : (rnd_ovf_inf_ff_w ? 18'sd32767 : rnd_emax_ff_w));
                        if (rnd_was_den_r) begin
                            r_e_we = 1'b1;
                            r_z_n  = 1'b0;
                            if (r_m64_z_w) begin
                                r_c_n = XC_ZERO;
                            end else begin
                                r_c_n = R_r.m[66] ? XC_NORM : XC_DEN;
                            end
                        end else if (rnd_e_gt_emax_ff_w) begin
                            r_e_we = 1'b1;
                            if (!cw_r[3]) begin
                                r_c_n = XC_NORM; r_z_n = 1'b0;
                            end else if (rnd_ovf_inf_ff_w) begin
                                r_c_n = XC_INF; r_z_n = 1'b0; r_imm_use_int_w = 1'b1;
                            end else begin
                                r_c_n = XC_NORM; r_z_n = 1'b0; r_imm_use_int_w = 1'b1;
                            end
                        end else begin
                            r_c_n = XC_NORM; r_z_n = 1'b0;
                        end
                    end
                end

                UOP_MUL: begin
                    if (u_sub == 4'd0) begin
                        r_meta_we = 1'b1; r_e_we = 1'b1; r_c_n = XC_NORM; r_z_n = 1'b0; r_s_n = X_r.s ^ Y_r.s;
                    end else if (u_sub == 4'd2) begin
                        y_meta_we = 1'b1; y_z_n = unp_b_w.z; y_c_n = unp_b_w.c; y_s_n = unp_b_w.s; y_e_n = unp_b_w.e;
                        r_meta_we = 1'b1; r_e_we = 1'b1; r_c_n = XC_NORM; r_z_n = 1'b0; r_s_n = X_r.s ^ unp_b_w.s;
                    end else begin
                        if (mul_prod128_w[127]) r_e_we = 1'b1;
                    end
                end

                UOP_DIV: begin
                    case (u_sub)
                        4'd0, 4'd1: begin
                            r_meta_we = 1'b1; r_e_we = 1'b1; r_c_n = XC_NORM; r_z_n = 1'b0; r_s_n = X_r.s ^ Y_r.s;
                            r_e_n = ediff_xy_w + 18'sd16383;
                        end
                        4'd4: begin // STEP0
                            if (!div_rem_ge_w) r_e_we = 1'b1;
                        end
                        default: ;
                    endcase
                end

                UOP_SQRT: begin
                    if (u_sub <= 4'd1) begin
                        r_meta_we = 1'b1; r_e_we = 1'b1; r_c_n = XC_NORM; r_z_n = 1'b0; r_s_n = 1'b0; r_e_n = sqrt_re_w;
                    end
                end

                UOP_FILD: begin
                    r_meta_we = 1'b1; r_e_we = 1'b1; r_s_n = fild_sg_w; r_imm_use_int_w = 1'b1;
                    if (fild_is_z_w) begin
                        r_c_n = XC_ZERO; r_z_n = 1'b1; r_e_n = 18'sd0;
                    end else begin
                        r_c_n = XC_NORM; r_z_n = 1'b0; r_e_n = 18'sd16383 + 18'sd63;
                    end
                end

                UOP_FIST: begin
                    if (u_sub <= 4'd2) begin
                        r_meta_we = 1'b1; r_e_we = 1'b1;
                        r_z_n = (unp_ra_w.c == XC_ZERO); r_c_n = unp_ra_w.c; r_s_n = unp_ra_w.s;
                    end
                end

                UOP_PACKST: begin
                    if (u_sub == 4'd4)      st16_w = cw_r;
                    else if (u_sub == 4'd5) st16_w = sw_out;
                end

                UOP_PREM: begin
                    case (u_sub)
                        4'd0: begin
                            r_meta_we = 1'b1; r_e_we = 1'b1; r_s_n = X_r.s; r_z_n = 1'b0;
                        end
                        4'd4: begin // ADJ1
                            r_meta_we = 1'b1; r_s_n = !X_r.s;
                        end
                        4'd2: begin // FIN
                            r_meta_we = 1'b1;
                            if (prem_m64_z_w) begin
                                r_c_n = XC_ZERO; r_z_n = 1'b1; r_e_we = 1'b1; r_e_n = 18'sd0;
                            end else begin
                                r_c_n = XC_NORM; r_z_n = 1'b0;
                            end
                        end
                        default: ;
                    endcase
                end

                UOP_FSCALE: begin
                    case (u_sub)
                        4'd0: begin // Stage 2 SCALE: R <= X with R.e = X.e + pre-registered exp_k_r!
                            r_meta_we = 1'b1; r_e_we = 1'b1;
                            r_z_n = (X_r.c == XC_ZERO); r_c_n = X_r.c; r_s_n = X_r.s;
                            r_e_n = X_r.e + exp_k_r;
                        end
                        4'd1, 4'd9: begin
                            if (u_sub == 4'd1) begin
                                x_meta_we = 1'b1; x_e_n = 18'sd16383;
                            end
                            r_meta_we = 1'b1; r_e_we = 1'b1; r_s_n = fx_in18_w[17]; r_imm_use_int_w = 1'b1;
                            if (fx_is_z_w) begin
                                r_c_n = XC_ZERO; r_z_n = 1'b1; r_e_n = 18'sd0;
                            end else begin
                                r_c_n = XC_NORM; r_z_n = 1'b0; r_e_n = 18'sd16383 + 18'sd63;
                            end
                        end
                        4'd2: begin
                            r_meta_we = 1'b1; r_e_we = 1'b1;
                            r_z_n = (X_r.c == XC_ZERO); r_c_n = X_r.c; r_s_n = X_r.s;
                        end
                        4'd3: begin
                            r_meta_we = 1'b1; r_e_we = 1'b1; r_z_n = 1'b0;
                            if (fint_z_w) begin
                                r_c_n = XC_ZERO; r_imm_use_int_w = 1'b1;
                            end else if (fint_imag_w[64]) begin
                                r_c_n = XC_NORM; r_const_top4_w = 4'b0100;
                            end else begin
                                r_c_n = XC_NORM; r_imm_use_int_w = 1'b1;
                            end
                        end
                        4'd5: begin
                            r_meta_we = 1'b1; r_e_we = 1'b1; r_s_n = 1'b0; r_z_n = 1'b0; r_imm_use_int_w = 1'b1;
                            if (trig_z_w) begin
                                r_c_n = XC_ZERO;
                            end else begin
                                r_c_n = XC_NORM;
                            end
                        end
                        4'd8: begin
                            x_meta_we = 1'b1;
                            x_e_n = (X_r.m[66:59] >= 8'hB5) ? 18'sd16382 : 18'sd16383;
                        end
                        4'd10: begin
                            r_meta_we = 1'b1; r_e_we = 1'b1; r_s_n = X_r.s;
                            case (exp_kmag_w)
                                5'd0: begin r_c_n = XC_ZERO; r_z_n = 1'b1; r_e_n = 18'sd0;     r_const_top4_w = 4'b0000; end
                                5'd1: begin r_c_n = XC_NORM; r_z_n = 1'b0; r_e_n = 18'sd16380; r_const_top4_w = 4'b0100; end
                                5'd2: begin r_c_n = XC_NORM; r_z_n = 1'b0; r_e_n = 18'sd16381; r_const_top4_w = 4'b0100; end
                                5'd3: begin r_c_n = XC_NORM; r_z_n = 1'b0; r_e_n = 18'sd16381; r_const_top4_w = 4'b0110; end
                                5'd4: begin r_c_n = XC_NORM; r_z_n = 1'b0; r_e_n = 18'sd16382; r_const_top4_w = 4'b0100; end
                                5'd5: begin r_c_n = XC_NORM; r_z_n = 1'b0; r_e_n = 18'sd16382; r_const_top4_w = 4'b0101; end
                                5'd6: begin r_c_n = XC_NORM; r_z_n = 1'b0; r_e_n = 18'sd16382; r_const_top4_w = 4'b0110; end
                                5'd7: begin r_c_n = XC_NORM; r_z_n = 1'b0; r_e_n = 18'sd16382; r_const_top4_w = 4'b0111; end
                                default: begin r_c_n = XC_NORM; r_z_n = 1'b0; r_e_n = 18'sd16383; r_const_top4_w = 4'b0100; end
                            endcase
                        end
                        default: ;
                    endcase
                end

                UOP_BCD: begin
                    case (u_sub)
                        4'd0: begin
                            r_meta_we = 1'b1; r_e_we = 1'b1; r_c_n = XC_ZERO; r_z_n = 1'b1; r_s_n = 1'b0; r_e_n = 18'sd0;
                        end
                        4'd1: begin
                            x_meta_we = 1'b1; x_z_n = R_r.z; x_c_n = R_r.c; x_s_n = R_r.s; x_e_n = R_r.e;
                        end
                        4'd2: begin
                            r_meta_we = 1'b1; r_s_n = bcd_sign_r;
                        end
                        default: ;
                    endcase
                end

                UOP_SPECIAL: begin
                    case (u_sub)
                        4'd0: begin
                            r_meta_we = 1'b1; r_e_we = 1'b1; r_c_n = XC_QNAN; r_z_n = 1'b0;
                            r_s_n = nan_pick_x_w ? X_r.s : Y_r.s;
                            r_e_n = nan_pick_x_w ? X_r.e : Y_r.e;
                        end
                        4'd1: begin
                            r_meta_we = 1'b1; r_e_we = 1'b1; r_z_n = 1'b0; r_c_n = XC_QNAN; r_s_n = X_r.s;
                        end
                        4'd2: begin
                            r_const_top4_w = 4'b0110;
                            r_meta_we = 1'b1; r_e_we = 1'b1; r_z_n = 1'b0; r_c_n = XC_QNAN; r_s_n = 1'b1; r_e_n = 18'sd32767;
                        end
                        4'd3: begin
                            r_meta_we = 1'b1; r_e_we = 1'b1; r_z_n = 1'b1; r_c_n = XC_ZERO; r_e_n = 18'sd0;
                            case (u_imm12[2:0])
                                3'd1: r_s_n = X_r.s;
                                3'd2: r_s_n = X_r.s ^ Y_r.s;
                                3'd3: r_s_n = 1'b1;
                                3'd5: r_s_n = aux_s_r[1];
                                default: r_s_n = 1'b0;
                            endcase
                        end
                        4'd4: begin
                            r_const_top4_w = 4'b0100;
                            r_meta_we = 1'b1; r_e_we = 1'b1; r_z_n = 1'b0; r_c_n = XC_INF; r_e_n = 18'sd32767;
                            case (u_imm12[2:0])
                                3'd1: r_s_n = X_r.s;
                                3'd2: r_s_n = X_r.s ^ Y_r.s;
                                3'd3: r_s_n = 1'b1;
                                3'd4: r_s_n = eff_y_s_r;
                                3'd6: r_s_n = Y_r.s;
                                default: r_s_n = 1'b0;
                            endcase
                        end
                        4'd6: begin
                            r_const_top4_w = 4'b0100;
                            r_meta_we = 1'b1; r_e_we = 1'b1; r_z_n = 1'b0; r_c_n = XC_NORM; r_e_n = 18'sd16383; r_s_n = u_imm12[0];
                        end
                        default: ;
                    endcase
                end

                UOP_FLAG: begin
                    if ((u_sub == 4'd1) || (u_sub == 4'd2)) begin
                        r_const_top4_w = 4'b0110;
                        r_meta_we = 1'b1; r_e_we = 1'b1; r_z_n = 1'b0; r_c_n = XC_QNAN; r_s_n = 1'b1; r_e_n = 18'sd32767;
                    end
                end

                UOP_REG: begin
                    case (u_sub)
                        4'd0: begin
                            x_meta_we = 1'b1; x_z_n = Y_r.z; x_c_n = Y_r.c; x_s_n = Y_r.s; x_e_n = Y_r.e;
                            y_meta_we = 1'b1; y_z_n = X_r.z; y_c_n = X_r.c; y_s_n = X_r.s; y_e_n = X_r.e;
                        end
                        4'd1: begin x_meta_we = 1'b1; x_z_n = R_r.z; x_c_n = R_r.c; x_s_n = R_r.s; x_e_n = R_r.e; end
                        4'd2: begin y_meta_we = 1'b1; y_z_n = R_r.z; y_c_n = R_r.c; y_s_n = R_r.s; y_e_n = R_r.e; end
                        4'd3: begin y_meta_we = 1'b1; y_z_n = X_r.z; y_c_n = X_r.c; y_s_n = X_r.s; y_e_n = X_r.e; end
                        4'd4: begin x_meta_we = 1'b1; x_z_n = Y_r.z; x_c_n = Y_r.c; x_s_n = Y_r.s; x_e_n = Y_r.e; end
                        4'd5: begin x_meta_we = 1'b1; x_s_n = !X_r.s; end
                        4'd6: begin x_meta_we = 1'b1; x_s_n = 1'b0; end
                        4'd7: begin y_meta_we = 1'b1; y_s_n = !Y_r.s; end
                        4'd8: begin y_meta_we = 1'b1; y_s_n = 1'b0; end
                        4'd9: begin r_meta_we = 1'b1; r_s_n = !R_r.s; end
                        4'd11: begin
                            case (u_imm12[3:0])
                                4'd1: begin r_meta_we = 1'b1; r_s_n = R_r.s ^ aux_s_r[0] ^ quad_r[1]; end
                                4'd2: begin r_meta_we = 1'b1; r_s_n = R_r.s ^ quad_r[1] ^ quad_r[0]; end
                                4'd3: begin r_meta_we = 1'b1; r_s_n = R_r.s ^ aux_s_r[0]; end
                                4'd4: begin r_meta_we = 1'b1; r_s_n = eff_y_s_r; end
                                4'd6: begin r_meta_we = 1'b1; r_s_n = aux_s_r[1]; end
                                default: ;
                            endcase
                        end
                        default: ;
                    endcase
                end

                UOP_ENV: begin
                    case (u_sub)
                        4'd0: st16_w = tw_out;
                        4'd1: st16_w = cw_r;
                        4'd2: st16_w = sw_out;
                        default: ;
                    endcase
                end

                UOP_LOOP: begin
                    if ((u_sub == 4'd3) && (cnt_r != 7'd0)) begin
                        x_meta_we = 1'b1; x_z_n = R_r.z; x_c_n = R_r.c; x_s_n = R_r.s; x_e_n = R_r.e;
                    end
                end

                default: ;
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Reset-Free Wide Datapath Register Bank (COMPACT: X=4:1, Y=4:1, R=8:1!)
    // -------------------------------------------------------------------------
    wire x_qbit_w = (u_op == UOP_BCD) ? bcd_ge10_w : div_rem_ge_w;

    // Balanced 2-level st_d_r mux (shares st_d_sqrt_w slot with Radix-4 SRT QM -> 0 extra mux ports!)
    wire [79:0] st_d_sqrt_w = (u_op == UOP_DIV)
                            ? {12'd0, h_div_step0 ? (div_rem_ge_w ? 68'hFFFF_FFFF_FFFF_FFFF_F : 68'd0) : srt_qm_nxt_w}
                            : (u_sub == 4'd2)
                            ? {14'd0, st_d_r[63:0], 2'b00}
                            : (sqrt_eu_w[0] ? {14'd0, X_r.m[64:3], 4'd0} : {14'd0, X_r.m[65:3], 3'd0});
    logic [79:0] st_d_bcd_w;
    always_comb begin
        case (u_sub[2:0])
            3'd1:    st_d_bcd_w = {8'd0, st_d_r[67:0], 4'd0};
            3'd4:    st_d_bcd_w = 80'd0;
            3'd7:    st_d_bcd_w = {bcd_sign_r, 7'd0, R_r.m[3:0], st_d_r[71:4]};
            default: st_d_bcd_w = 80'hFFFF_C000_0000_0000_0000;
        endcase
    end

    // Unified 3:1 DSP multiplier inputs (act_mem_r[63:0] is ALREADY canonical 64-bit significand for m32/m64!)
    wire [63:0] mul_ma_w = h_mul_ma_x ? X_r.m[66:3] : ra_q[63:0];
    wire [63:0] mul_mb_w = (h_mul_mb_sel == 2'd0) ? Y_r.m[66:3] :
                           (h_mul_mb_sel == 2'd2) ? act_mem_r[63:0] : rb_q[63:0];

    wire [67:0] div_q_sel_w = R_r.m[67] ? st_d_r[67:0] : X_r.m;
    wire [67:0] div_q_fin_w = (div_pc_r == 2'd0) ? {42'd0, 1'b1, div_q_sel_w[24:0]} :
                              (div_pc_r == 2'd1) ? {12'd0, 1'b1, div_q_sel_w[54:0]} :
                                                   {2'd0,  1'b1, div_q_sel_w[64:0]};
    // Balanced 2-level split lo/hi R_r.m mux (merges alu_r_m_w into r_m_sel_w=0, halves control fanout!)
    wire [67:0] alu_r_m_w  = {
        1'b0,
        alu_ovf_w ? alu_res_w[67] : (alu_bor_w ? 1'b0 : alu_res_w[66]),
        alu_ovf_w ? alu_res_w[66:2] : alu_res_w[65:1],
        alu_ovf_w ? (alu_res_w[1] | alu_res_w[0]) : alu_res_w[0]
    };
    wire [67:0] x_m_nan_w  = {X_r.m[67:66], X_r.m[65] | r_nan_q_w, X_r.m[64:0]};
    wire [67:0] y_m_nan_w  = {Y_r.m[67:66], Y_r.m[65] | r_nan_q_w, Y_r.m[64:0]};
    wire [33:0] r_m_lo_03_w = !r_m_sel_lo_k[1] ? alu_r_m_w[33:0]
                            :  r_m_sel_lo_k[0] ? unp_r_w.m[33:0] : mul_m_w[33:0];
    wire [33:0] r_m_lo_47_w = r_m_sel_lo_k[1]
                            ? (r_m_sel_lo_k[0] ? r_imm_m_w[33:0] : div_r_init_w[33:0])
                            : (r_m_sel_lo_k[0] ? y_m_nan_w[33:0] : (r_m_div_fin_lo_k ? div_q_fin_w[33:0] : x_m_nan_w[33:0]));
    wire [33:0] r_m_hi_03_w = !r_m_sel_hi_k[1] ? alu_r_m_w[67:34]
                            :  r_m_sel_hi_k[0] ? unp_r_w.m[67:34] : mul_m_w[67:34];
    wire [33:0] r_m_hi_47_w = r_m_sel_hi_k[1]
                            ? (r_m_sel_hi_k[0] ? r_imm_m_w[67:34] : div_r_init_w[67:34])
                            : (r_m_sel_hi_k[0] ? y_m_nan_w[67:34] : (r_m_div_fin_hi_k ? div_q_fin_w[67:34] : x_m_nan_w[67:34]));
    wire [33:0] r_m_base_lo_w = r_m_sel_lo_k[2] ? r_m_lo_47_w : r_m_lo_03_w;
    wire [33:0] r_m_base_hi_w = r_m_sel_hi_k[2] ? r_m_hi_47_w : r_m_hi_03_w;
    // Isolate all non-shifter R_r.m sources behind (* keep *) so sh_out_w enters ONE 3-input 1-LUT right at R_r.m|d
    (* keep *) wire [33:0] r_m_nonsh_lo_k = r_m_top_s1_lo_k ? div_rem_sh_w[33:0] :
                                            r_m_top_s0_lo_k ? rnd_post_m_w[33:0] : r_m_base_lo_w;
    (* keep *) wire [33:0] r_m_nonsh_hi_k = r_m_top_s1_hi_k ? div_rem_sh_w[67:34] :
                                            r_m_top_s0_hi_k ? rnd_post_m_w[67:34] : r_m_base_hi_w;
    wire                   r_m_is_sh_lo_w = r_m_top_s1_lo_k && !r_m_top_s0_lo_k;
    wire                   r_m_is_sh_hi_w = r_m_top_s1_hi_k && !r_m_top_s0_hi_k;
    always_ff @(posedge clk) begin
        if (r_m_we_w) begin
            // synthesis translate_off
            if (!r_m_top_s1_lo_k && !r_m_top_s0_lo_k && (r_m_sel_w == 3'd7) && (r_imm_use_int_c !== r_imm_use_int_w))
                $fatal(1, "x87_fpu: r_imm_use_int_c=%b != r_imm_use_int_w=%b u_op=%0d u_sub=%0d",
                       r_imm_use_int_c, r_imm_use_int_w, u_op, u_sub);
            // synthesis translate_on
            R_r.m[33:0]  <= r_m_is_sh_lo_w ? sh_out_w[33:0]  : r_m_nonsh_lo_k;
            R_r.m[67:34] <= r_m_is_sh_hi_w ? sh_out_w[67:34] : r_m_nonsh_hi_k;
        end
    end

    // Flat 2-LUT Pre-Decoded R_r.e Mux + outermost 1-LUT rnd_cout67_w / alu_ovf_w override (cuts 4 LUTs & collapses 60:1->2:1!)
    wire signed [17:0] exp_max_ab_w = exp_lt_ab_w ? exp_b_w : exp_a_w;
    wire signed [17:0] prem_0_e_w   = ediff_xy_w[17]      ? X_r.e :
                                      (|ediff_xy_w[16:6]) ? {X_r.e[17:5] - 13'sd1, X_r.e[4:0]} : Y_r.e;
    wire signed [17:0] r_e_fast_w   = h_r_e_sub[1] ? (h_r_e_sub[0] ? r_e_inc_w  : unp_r_w.e)
                                                   : (h_r_e_sub[0] ? mul_e_sum_w : exp_max_ab_w);
    wire signed [17:0] r_e_xy_w     = h_r_e_sub[1] ? (h_r_e_sub[0] ? fsc_35_e_w : prem_0_e_w)
                                                   : (h_r_e_sub[0] ? Y_r.e      : X_r.e);
    (* keep *) wire signed [17:0] r_e_base_k =
        h_r_e_top[1] ? (h_r_e_top[0] ? r_e_n      : r_e_xy_w)
                     : (h_r_e_top[0] ? r_e_fast_w : R_r.e);
    wire r_e_p1_sel_w = (!h_r_e_top[1] && !h_r_e_top[0]) &&
                        ((u_op == UOP_ADD) ? alu_ovf_w : rnd_cout67_w);
    always_ff @(posedge clk) begin
        if (r_e_we) begin
            R_r.e <= r_e_p1_sel_w ? r_e_p1_w : r_e_base_k;
        end
    end

    // Balanced 2-level st_d_r mux (no redundant keeps on st_d_lo4/hi4 -> -43 ALMs!)
    wire [79:0] st_d_lo4_w = st_d_sel_w[1] ? (st_d_sel_w[0] ? ra_q[79:0]           : act_mem_r)
                                           : (st_d_sel_w[0] ? pack_r80_w           : {16'd0, pack_fp_st_w});
    wire [79:0] st_d_hi4_w = st_d_sel_w[1] ? (st_d_sel_w[0] ? st_d_bcd_w           : st_d_sqrt_w)
                                           : (st_d_sel_w[0] ? {16'd0, fist_res64_w}: {64'd0, st16_w});
    always_ff @(posedge clk) begin
        if (st_d_we_w) begin
            // synthesis translate_off
            if (st_v_r && !st_ack)
                $fatal(1, "x87_fpu: st_d_r overwritten while st_v_r=1 & !st_ack! u_op=%0d u_sub=%0d fop=%03h", u_op, u_sub, act_fop_r);
            // synthesis translate_on
            st_d_r <= st_d_sel_w[2] ? st_d_hi4_w : st_d_lo4_w;
        end
    end

    // Late 3-input 1-LUT R_r.z override for r_m64_z_w (cuts 5 LUTs / -3.5ns off R_r.m->R_r.z!)
    wire r_z_rmz_en_k =
        ((u_op == UOP_NORM)   && (u_sub == 4'd0))                  ? (R_r.m[2:0] == 3'd0) :
        ((u_op == UOP_ROUND)  && (u_sub == 4'd7) && rnd_was_den_r) ? 1'b1 :
        ((u_op == UOP_FSCALE) && (u_sub == 4'd3))                  ? !fint_rup_w :
        ((u_op == UOP_FSCALE) && (u_sub == 4'd5))                  ? (flag_q_r || !fint_rup_w) : 1'b0;
    wire r_z_base_k = r_z_n;

    always_ff @(posedge clk) begin
        if (x_m_we_w) begin
            if (x_m_clr_w) X_r.m <= 68'd0;
            else case (x_m_sel_w)
                2'd0: X_r.m <= unp_x_w.m;
                2'd1: X_r.m <= Y_r.m;
                2'd2: X_r.m <= R_r.m;
                default: X_r.m <= h_div_step0    ? {67'd0, !div_rem_ge_w} :
                                  h_div_srt_step ? srt_q_nxt_w :
                                                   {X_r.m[66:0], x_qbit_w};
            endcase
        end
        if (x_meta_we) begin
            X_r.z <= x_z_n; X_r.c <= x_c_n; X_r.s <= x_s_n; X_r.e <= x_e_n;
        end

        if (y_m_we_w) begin
            case (y_m_sel_w)
                2'd0: Y_r.m <= unp_y_w.m;
                2'd1: Y_r.m <= X_r.m;
                2'd2: Y_r.m <= R_r.m;
                default: Y_r.m <= sh_out_w;
            endcase
        end
        if (y_meta_we) begin
            Y_r.z <= y_z_n; Y_r.c <= y_c_n; Y_r.s <= y_s_n; Y_r.e <= y_e_n;
        end

        if (r_meta_we) begin
            R_r.z <= (r_m64_z_w && r_z_rmz_en_k) || r_z_base_k; R_r.c <= r_c_n; R_r.s <= r_s_n;
        end

        if (!in_consume_w && !in_q_r && in_valid) act_mem_r <= cmd_mem;
        else if (launch_from_buf_w)               act_mem_r <= q_head_mem_w;

        // 100% unconditional 9-DSP output registers (zero fabric CE -> packs ALL 9 including mp01_r in hard DSP!)
        begin
            logic [26:0] a0, a1, b0, b1;
            logic [9:0]  a2, b2;
            a0 = mul_ma_w[26:0];  a1 = mul_ma_w[53:27];  a2 = mul_ma_w[63:54];
            b0 = mul_mb_w[26:0];  b1 = mul_mb_w[53:27];  b2 = mul_mb_w[63:54];
            mp00_r <= a0 * b0;
            mp01_r <= a0 * b1;
            mp10_r <= a1 * b0;
            mp11_r <= a1 * b1;
            mp02_r <= a0 * b2;
            mp20_r <= a2 * b0;
            mp12_r <= a1 * b2;
            mp21_r <= a2 * b1;
            mp22_r <= a2 * b2;
        end
    end

    // Flattened 2-LUT stag_r + rotated rmap_rel_r update (ZERO top_r adders!)
    wire       fxch_do_w      = !((u_flow == FLOW_BR) && (empty_rel_r[0] || empty_rel_r[fop_sti]));
    wire       stag_fninit_w  = uop_active && (u_op == UOP_FLAG) && (u_sub == 4'd6);
    wire       stag_fxch_w    = (quick_fire_w && (q_head_qkind_w == 3'd1)) ||
                                (uop_active && (u_op == UOP_FLAG) && (u_sub == 4'd11) && fxch_do_w);
    wire [2:0] fxch_rel_i_w   = quick_fire_w ? q_head_fop_w[2:0] : fop_sti;
    wire [2:0] stag_fxch_ai_w = top_r + fxch_rel_i_w;
    wire       stag_env_rx_w  = (u_op == UOP_ENV) && (u_sub == 4'd7);
    wire       stag_we_w      = uop_active && !br_flagq_w &&
                                (stag_env_rx_w ||
                                 ((u_rw == RW_R_DST || u_rw == RW_R_PUSH || u_rw == RW_X_DST || u_rw == RW_X_PUSH) && wok_now_w));
    wire [2:0] stag_widx_w    = stag_env_rx_w ? (top_r + idx_r[2:0]) :
                                ((u_rw == RW_R_PUSH || u_rw == RW_X_PUSH) ? push_arch_w : dst_arch_w);
    wire [2:0] stag_phys_w    = stag_env_rx_w ? rmap_rel_r[idx_r[2:0]] :
                                ((u_rw == RW_R_PUSH || u_rw == RW_X_PUSH) ? push_phys_slot_w : dst_phys_slot_w);

    // Unified 2-bit stack rotation for rmap_rel_r (0=none, 1=+1/pop1, 2=+2/pop2, 3=-1/push)
    logic [1:0] rmap_rot_w;
    always_comb begin
        rmap_rot_w = 2'd0;
        if (quick_fire_w) begin
            if ((q_head_qkind_w == 3'd3) || (q_head_qkind_w == 3'd6))      rmap_rot_w = 2'd1;
            else if (q_head_qkind_w == 3'd4)                               rmap_rot_w = 2'd3;
        end else if (uop_active) begin
            if (!br_flagq_w) begin
                case (u_rw)
                    RW_R_DST, RW_X_DST:   if (wok_now_w && is_done_rom_w && !act_sup_pop_r) rmap_rot_w = fop_pops;
                    RW_R_PUSH, RW_X_PUSH: if (wok_now_w)                                    rmap_rot_w = 2'd3;
                    RW_POP1:              if (wok_now_w)                                    rmap_rot_w = 2'd1;
                    RW_POP_FOP:           if (pop_wok_w && !act_sup_pop_r)                  rmap_rot_w = fop_pops;
                    default: ;
                endcase
            end
            if (u_op == UOP_FLAG) begin
                if (u_sub == 4'd8)                       rmap_rot_w = 2'd1;
                else if (u_sub == 4'd9)                  rmap_rot_w = 2'd3;
                else if ((u_sub == 4'd10) && u_imm12[0]) rmap_rot_w = 2'd1;
            end
        end
    end
    // Physical-slot stag_r + rotated rmap_rel_r (ZERO 8:1 barrel rotator -> FLDENV/FRSTOR rotates via S_ENV_SYNC_TOP!)
    always_ff @(posedge clk) begin
        if (reset || (!abort_op && stag_fninit_w)) begin
            for (int k = 0; k < 8; k++) begin
                stag_r[k]     <= 4'd0;
                rmap_rel_r[k] <= k[2:0];
            end
        end else if (!abort_op) begin
            if (stag_we_w) begin
                stag_r[stag_phys_w] <= ram_wtag_w;
            end
            if (stag_fxch_w) begin
                rmap_rel_r[0]            <= rmap_rel_r[fxch_rel_i_w];
                rmap_rel_r[fxch_rel_i_w] <= rmap_rel_r[0];
            end else if (rmap_rot_w == 2'd1) begin
                for (int k = 0; k < 8; k++) rmap_rel_r[k] <= rmap_rel_r[3'(k) + 3'd1];
            end else if (rmap_rot_w == 2'd2) begin
                for (int k = 0; k < 8; k++) rmap_rel_r[k] <= rmap_rel_r[3'(k) + 3'd2];
            end else if (rmap_rot_w == 2'd3) begin
                for (int k = 0; k < 8; k++) rmap_rel_r[k] <= rmap_rel_r[3'(k) - 3'd1];
            end
        end
    end

    always_ff @(posedge clk) begin
        if (reset) begin
            for (int k = 0; k < 8; k++) tw_ovr_r[k] <= 2'b11;
        end else if (!abort_op) begin
            if (stag_fxch_w) begin
                tw_ovr_r[top_r]          <= tw_ovr_r[stag_fxch_ai_w];
                tw_ovr_r[stag_fxch_ai_w] <= tw_ovr_r[top_r];
            end else if (tw_env_ld_w && !u_imm12[0]) begin
                for (int k = 0; k < 8; k++)
                    tw_ovr_r[k] <= act_mem_r[2*k +: 2];
            end
        end
    end

    // Flattened 2-LUT tw_ovr_v_r update (100% pure-FF q_head_fop_w!)
    wire       tw_env_ld_w  = uop_active && (u_op == UOP_ENV) && (u_sub == 4'd6);
    wire       tw_pop1_w    = uop_active && !br_flagq_w && (
                                  ((u_rw == RW_POP1) && wok_now_w) ||
                                  (((u_rw == RW_R_DST) || (u_rw == RW_X_DST)) && wok_now_w && is_done_rom_w && !act_sup_pop_r && (fop_pops >= 2'd1)) ||
                                  ((u_rw == RW_POP_FOP) && pop_wok_w && !act_sup_pop_r && (fop_pops >= 2'd1))
                              );
    wire       tw_pop2_w    = uop_active && !br_flagq_w && (
                                  ((u_rw == RW_R_DST) && wok_now_w && is_done_rom_w && !act_sup_pop_r && (fop_pops == 2'd2)) ||
                                  ((u_rw == RW_POP_FOP) && pop_wok_w && !act_sup_pop_r && (fop_pops == 2'd2))
                              );
    wire       tw_ffree_w   = uop_active && (u_op == UOP_FLAG) && (u_sub == 4'd10);
    wire       tw_qf56_w    = quick_fire_w && ((q_head_qkind_w == 3'd5) || (q_head_qkind_w == 3'd6));
    wire       tw_qf6_w     = quick_fire_w && (q_head_qkind_w == 3'd6);
    wire [7:0] tw_clr_mask_w = (stag_we_w                       ? (8'd1 << stag_widx_w)               : 8'd0) |
                               ((tw_pop1_w || tw_qf6_w || (tw_ffree_w && u_imm12[0]))
                                                                ? (8'd1 << top_r)                     : 8'd0) |
                               (tw_pop2_w                       ? (8'd1 << (top_r + 3'd1))            : 8'd0) |
                               (tw_ffree_w                      ? (8'd1 << (top_r + fop_sti))         : 8'd0) |
                               (tw_qf56_w                       ? (8'd1 << (top_r + q_head_fop_w[2:0])) : 8'd0);

    always_ff @(posedge clk) begin
        if (reset || (!abort_op && stag_fninit_w)) begin
            tw_ovr_v_r <= 8'h00;
        end else if (!abort_op) begin
            if (stag_fxch_w) begin
                tw_ovr_v_r[top_r]          <= tw_ovr_v_r[stag_fxch_ai_w];
                tw_ovr_v_r[stag_fxch_ai_w] <= tw_ovr_v_r[top_r];
            end else if (tw_env_ld_w) begin
                for (int k = 0; k < 8; k++)
                    tw_ovr_v_r[k] <= u_imm12[0] ? 1'b0 : (act_mem_r[2*k +: 2] != 2'b11);
            end else begin
                tw_ovr_v_r <= tw_ovr_v_r & ~tw_clr_mask_w;
            end
        end
    end

    // Zero-carry UOP_FIST overflow check + split RAM/ALU-late vs pure-FF flag_q_r D-input!
    wire [14:0] fist_ra_e15_w = ra_q[78:64];
    wire        fist_e_hi_w   = |fist_ra_e15_w[13:6];
    wire        fist_e_gt16_w = fist_ra_e15_w[14] && (fist_e_hi_w || (|fist_ra_e15_w[5:4]) || (&fist_ra_e15_w[3:0]));
    wire        fist_e_gt32_w = fist_ra_e15_w[14] && (fist_e_hi_w || fist_ra_e15_w[5]      || (&fist_ra_e15_w[4:0]));
    wire        fist_e_gt64_w = fist_ra_e15_w[14] && (fist_e_hi_w || (&fist_ra_e15_w[5:0]));
    wire        fist_e_ovf_w  = ra_q[83] ? ((u_sub == 4'd0) ? fist_e_gt16_w : (u_sub == 4'd1) ? fist_e_gt32_w : fist_e_gt64_w)
                                         : (!ra_q[82] && (fist_ra_e15_w != 15'd0));
    wire        fq_ram_fist_w = (u_op == UOP_FIST)   && (u_sub <= 4'd2);
    wire        fq_alu_fist_w = (u_op == UOP_FIST)   && (u_sub == 4'd3);
    wire        fq_ram_unp_w  = (u_op == UOP_UNPACK) && (u_sub == 4'd15);
    wire        fq_ram_mul_w  = (u_op == UOP_MUL)    && (u_sub == 4'd2);
    wire        fq_ram_en_w   = fq_ram_fist_w || fq_ram_unp_w || fq_ram_mul_w;
    wire        fq_ram_d_w    = fq_ram_fist_w ? fist_e_ovf_w :
                                fq_ram_unp_w  ? !unp_ad_both_norm_w :
                                                ((X_r.c == XC_ZERO) || rb_q[82]);
    logic       fq_ff_en_w, fq_ff_d_w;
    always_comb begin
        fq_ff_en_w = 1'b0;
        fq_ff_d_w  = 1'b0;
        case (u_op)
            UOP_UNPACK: begin
                if ((u_sub == 4'd5) || (u_sub == 4'd6)) begin fq_ff_en_w = 1'b1; fq_ff_d_w = act_mem_slow_r; end
                else if (u_sub == 4'd3)                 begin fq_ff_en_w = 1'b1; fq_ff_d_w = empty_rel_r[fop_sti]; end
                else if (u_sub == 4'd0)                 begin fq_ff_en_w = 1'b1; fq_ff_d_w = empty_rel_r[((fop_mrm == 8'hD9) || (fop_mrm == 8'hE9)) ? 3'd1 : fop_sti]; end
            end
            UOP_ADD:    if (u_sub <= 4'd2)              begin fq_ff_en_w = 1'b1; fq_ff_d_w = alu_bor_w; end
            UOP_ROUND: begin
                if (!rnd_skip_w && !u_sub[2])           begin fq_ff_en_w = 1'b1; fq_ff_d_w = !rnd_is_spec_w && rnd_e_bnd_w; end
                else if (u_sub == 4'd5)                 begin fq_ff_en_w = 1'b1; fq_ff_d_w = rnd_e_lt_emin_ff_w && cw_r[4]; end
            end
            UOP_DIV, UOP_SQRT: if (u_sub == 4'd3)       begin fq_ff_en_w = 1'b1; fq_ff_d_w = rem_nz_w; end
            UOP_PREM: begin
                if (u_sub == 4'd0) begin fq_ff_en_w = 1'b1; fq_ff_d_w = ediff_xy_w[17]; end
                else if (u_sub == 4'd3) begin
                    fq_ff_en_w = 1'b1;
                    fq_ff_d_w  = !prem_incomp_r && (aux_s_r != 2'b10) && div_rem_ge_w &&
                                 (!mag_eq_w || ((aux_s_r == 2'b00) && prem_q3_r[0]));
                end
            end
            UOP_FSCALE: if ((u_sub == 4'd2) || (u_sub == 4'd4)) begin fq_ff_en_w = 1'b1; fq_ff_d_w = (X_r.e >= 18'sd16446); end
            UOP_BCD: begin
                if (u_sub == 4'd9)      begin fq_ff_en_w = 1'b1; fq_ff_d_w = bcd_ovf_r; end
                else if (u_sub == 4'd7) begin fq_ff_en_w = 1'b1; fq_ff_d_w = (idx_r != 8'd0); end
            end
            UOP_FLAG:   if (u_sub == 4'd14)             begin fq_ff_en_w = 1'b1; fq_ff_d_w = u_imm12[0]; end
            UOP_REG:    if (u_sub == 4'd11) begin
                if (u_imm12[3:0] == 4'd5)      begin fq_ff_en_w = 1'b1; fq_ff_d_w = aux_s_r[0]; end
                else if (u_imm12[3:0] == 4'd9) begin fq_ff_en_w = 1'b1; fq_ff_d_w = quad_r[1]; end
            end
            default: ;
        endcase
    end
    // Isolated non-FIST flag_q_r D-input so fist_ovf_alu_w (from 69b Add38) enters ONLY 1 final 3-LUT (-3.0ns off X87 #1!)
    (* keep *) wire fq_non_fist_k = fq_ram_en_w ? fq_ram_d_w : fq_ff_d_w;
    always_ff @(posedge clk) begin
        if (reset) flag_q_r <= 1'b0;
        else if (!abort_op && uop_active && (fq_alu_fist_w || fq_ram_en_w || fq_ff_en_w))
            flag_q_r <= fq_alu_fist_w ? fist_ovf_alu_w : fq_non_fist_k;
    end

    // Unconditional dedicated CLZ & BCD-overflow FFs (0 mux, 0 CE -> kills R_r.m->shamt_r & R_r.m->flag_q_r!)
    always_ff @(posedge clk) begin
        lzr_r     <= norm_shamt_w;
        bcd_ovf_r <= (R_r.m[64:18] >= 47'h0378_2DAC_E9D9);
    end

    // Direct 1-LUT 4:1 shamt_r block with pure 1-bit ROM enable h_shamt_we (kills all 7 ->shamt_r paths!)
    wire signed [17:0] ediff_yx_w   = Y_r.e - X_r.e;
    wire        [17:0] prep_abs_d_w = ediff_xy_w[17] ? ediff_yx_w : ediff_xy_w;
    wire         [6:0] prep_shamt_w = ((|prep_abs_d_w[17:7]) || (prep_abs_d_w[6] && (|prep_abs_d_w[5:2])))
                                    ? 7'd68 : prep_abs_d_w[6:0];
    wire         [6:0] fist_shamt_w = (!ra_q[83] || (!ra_q[78] && (!(&ra_q[77:67]) || (ra_q[66:64] < 3'd3))))
                                    ? 7'd68 : (7'd62 - ra_q[70:64]);
    logic        [6:0] sh_cold_d_w;
    always_comb begin
        case (u_op)
            UOP_ROUND:  sh_cold_d_w = rnd_den_sh_ff_w;
            UOP_DIV:    sh_cold_d_w = (div_pc_r == 2'd0) ? 7'd41 : (div_pc_r == 2'd1) ? 7'd11 : 7'd1;
            UOP_SQRT:   sh_cold_d_w = (div_pc_r == 2'd0) ? 7'd41 : (div_pc_r == 2'd1) ? 7'd12 : 7'd1;
            default:    sh_cold_d_w = (X_r.e <= 18'sd16378) ? 7'd68 : 7'(18'sd16446 - X_r.e);
        endcase
    end
    wire [6:0] sh_other_d_w = h_shamt_sel[1] ? (h_shamt_sel[0] ? sh_cold_d_w : prep_shamt_w) : fist_shamt_w;
    always_ff @(posedge clk) begin
        if (uop_active && h_shamt_we) begin
            shamt_r <= (h_shamt_sel == 2'd0) ? unp_shamt_w : sh_other_d_w;
        end
    end

    // -------------------------------------------------------------------------
    // Main Sequential Control & Status FSM (Small Control Registers Only!)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (reset) begin
            cw_r             <= 16'h037F;
            sw_flags_r       <= 16'h0000;
            top_r            <= 3'd0;
            empty_rel_r      <= 8'hFF;
            busy_r           <= 1'b0;
            disp_wait_r      <= 1'b0;
            pc_r             <= 10'd0;
            ret_sp_r         <= 2'd0;
            act_fop_r        <= 11'd0;
            act_sup_pop_r    <= 1'b0;
            act_mcls_r       <= 8'd0;
            act_attr_r       <= 9'd0;
            q_head_r         <= 3'd0;
            q_tail_r         <= 3'd0;
            q_cnt_r          <= 4'd0;
            st_v_r           <= 1'b0;
            st_sup_r         <= 1'b0;
            in_q_r           <= 1'b0;
            nx_primed_r      <= 1'b0;
            nx_primed_addr_r <= 10'd0;
            wblk_r           <= 1'b0;
            pend_exc_r       <= 8'd0;
            sh_m1_r          <= 1'b0;
            sh_m0_r          <= 1'b0;
            sh_l_r           <= 1'b0;
            sh_use_lzr_r     <= 1'b0;
            sh_swap_r        <= 1'b0;
            eff_sub_r        <= 1'b0;
            eff_y_s_r        <= 1'b0;
            cmp_lt_r         <= 1'b0;
            cmp_eq_r         <= 1'b0;
            cnt_r            <= 7'd0;
            idx_r            <= 8'd0;
            quad_r           <= 2'd0;
            aux_s_r          <= 2'd0;
            exp_k_r          <= 18'sd0;
            fist_w_r         <= 3'd0;
            rnd_fmt_r        <= 2'd0;
            rnd_prec_r       <= 2'd2;
            rnd_rc_r         <= 2'd0;
            rnd_was_den_r    <= 1'b0;
            div_pc_r         <= 2'd2;
            prem_incomp_r    <= 1'b0;
            prem_q3_r        <= 3'd0;
            bcd_sign_r       <= 1'b0;
        end else if (abort_op) begin
            busy_r      <= 1'b0;
            disp_wait_r <= 1'b0;
            q_head_r    <= 3'd0;
            q_tail_r    <= 3'd0;
            q_cnt_r     <= 4'd0;
            st_v_r      <= 1'b0;
            st_sup_r    <= 1'b0;
            in_q_r      <= 1'b0;
            wblk_r      <= 1'b0;
        end else begin
            nx_primed_r      <= 1'b1;
            nx_primed_addr_r <= disp_addr_w;

            wblk_r <= q_full_w || ((q_cnt_r == 4'd7) && buffer_cmd_w && !pop_q_w) ||
                      ((busy_r || !q_empty_w || buffer_cmd_w) && !cw_all_masked);

            if (st_v_r && st_ack) begin
                st_v_r   <= 1'b0;
                st_sup_r <= 1'b0;
            end

            if (in_consume_w)            in_q_r <= 1'b0;
            else if (!in_q_r && in_valid) begin
                in_q_r     <= 1'b1;
                act_mcls_r <= cmd_mcls_w;
            end

            if (quick_fire_w) begin
                logic [7:0] e_q;
                case (q_head_qkind_w)
                    3'd1: begin
                        sw_flags_r[9] <= 1'b0;
                    end
                    3'd2: ;
                    3'd3: begin
                        top_r         <= top_r + 3'd1;
                        empty_rel_r   <= {empty_rel_r[0], empty_rel_r[7:1]};
                        sw_flags_r[9] <= 1'b0;
                    end
                    3'd4: begin
                        top_r         <= top_r - 3'd1;
                        empty_rel_r   <= {empty_rel_r[6:0], empty_rel_r[7]};
                        sw_flags_r[9] <= 1'b0;
                    end
                    3'd5: begin
                        empty_rel_r[q_head_fop_w[2:0]] <= 1'b1;
                    end
                    3'd6: begin
                        e_q                    = empty_rel_r;
                        e_q[q_head_fop_w[2:0]] = 1'b1;
                        empty_rel_r            <= {1'b1, e_q[7:1]};
                        top_r                  <= top_r + 3'd1;
                    end
                    3'd7: begin
                        sw_flags_r[7:0] <= 8'h00;
                        sw_flags_r[15]  <= 1'b0;
                    end
                    default: ;
                endcase
            end

            if (buffer_cmd_w) begin
                cmdq_fop[q_tail_r] <= cmd_fop;
                q_tail_r           <= q_tail_r + 3'd1;
            end
            if (pop_q_w) q_head_r <= q_head_r + 3'd1;
            if (buffer_cmd_w && !pop_q_w)      q_cnt_r <= q_cnt_r + 4'd1;
            else if (!buffer_cmd_w && pop_q_w) q_cnt_r <= q_cnt_r - 4'd1;

            if (uop_active) begin
                if (is_call_w) begin
                    ret_stk_r[ret_sp_r] <= pc_r + 10'd1;
                    ret_sp_r            <= ret_sp_r + 2'd1;
                    pc_r                <= u_imm12[9:0];
                end else if (is_ret_w) begin
                    ret_sp_r <= ret_sp_r - 2'd1;
                    pc_r     <= ret_stk_r[ret_sp_r - 2'd1];
                end else if (is_br_w || is_loop_br_w) begin
                    pc_r <= u_imm12[9:0];
                end else if (!is_done_w) begin
                    pc_r <= pc_r + 10'd1;
                end

                if (!br_flagq_w) case (u_rw)
                    RW_R_DST, RW_X_DST: begin
                        if (wok_now_w) begin
                            logic [7:0] e_d;
                            e_d                = empty_rel_r;
                            e_d[act_dst_off_r] = 1'b0;
                            if (is_done_rom_w && !act_sup_pop_r) begin
                                if (fop_pops == 2'd1)      empty_rel_r <= {1'b1, e_d[7:1]};
                                else if (fop_pops == 2'd2) empty_rel_r <= {2'b11, e_d[7:2]};
                                else                       empty_rel_r <= e_d;
                                top_r <= top_r + {1'b0, fop_pops};
                            end else begin
                                empty_rel_r <= e_d;
                            end
                        end
                    end
                    RW_R_PUSH, RW_X_PUSH: begin
                        if (wok_now_w) begin
                            empty_rel_r <= {empty_rel_r[6:0], 1'b0};
                            top_r       <= push_arch_w;
                        end
                    end
                    RW_POP1: begin
                        if (wok_now_w) begin
                            empty_rel_r <= {1'b1, empty_rel_r[7:1]};
                            top_r       <= top_r + 3'd1;
                        end
                    end
                    RW_POP_FOP: begin
                        if (pop_wok_w && !act_sup_pop_r) begin
                            if (fop_pops == 2'd1)      empty_rel_r <= {1'b1, empty_rel_r[7:1]};
                            else if (fop_pops == 2'd2) empty_rel_r <= {2'b11, empty_rel_r[7:2]};
                            top_r <= top_r + {1'b0, fop_pops};
                        end
                    end
                    default: ;
                endcase

                case (u_op)
                    UOP_UNPACK: begin
                        if (h_unp_ad) begin
                            logic eff_x_s, eff_y_s;
                            eff_x_s      = h_unp_rrb ? R_r.s     : (ra_q[79] ^ (fop_is_sub && fop_rev));
                            eff_y_s      = h_unp_rrb ? unp_b_w.s : (unp_b_w.s ^ (fop_is_sub && !fop_rev));
                            eff_sub_r    <= eff_x_s ^ eff_y_s;
                            eff_y_s_r    <= eff_y_s;
                            sh_swap_r    <= exp_lt_ab_w;
                            sh_m1_r      <= exp_lt_ab_w;
                            sh_m0_r      <= exp_lt_ab_w;
                            sh_l_r       <= 1'b0;
                            sh_use_lzr_r <= 1'b0;
                        end
                    end

                    UOP_PREP_AD: begin
                        logic sub_op, rev_op, eff_x_s, eff_y_s;
                        sub_op       = (u_sub == 4'd0) ? fop_is_sub : (u_sub == 4'd2);
                        rev_op       = (u_sub == 4'd0) ? fop_rev    : 1'b0;
                        eff_x_s      = X_r.s ^ (sub_op && rev_op);
                        eff_y_s      = Y_r.s ^ (sub_op && !rev_op);
                        eff_sub_r    <= eff_x_s ^ eff_y_s;
                        eff_y_s_r    <= eff_y_s;
                        sh_swap_r    <= exp_lt_w;
                        sh_m1_r      <= exp_lt_w;
                        sh_m0_r      <= exp_lt_w;
                        sh_l_r       <= 1'b0;
                        sh_use_lzr_r <= 1'b0;
                    end

                    UOP_NORM: begin
                        if (u_sub == 4'd0) begin
                            sh_m1_r <= 1'b1; sh_m0_r <= 1'b0; sh_l_r <= 1'b1; sh_use_lzr_r <= 1'b1;
                        end
                    end

                    UOP_ROUND: begin
                        if (rnd_skip_w) begin
                            sh_m1_r <= 1'b1; sh_m0_r <= 1'b0; sh_l_r <= 1'b1; sh_use_lzr_r <= 1'b1;
                        end else if (!u_sub[2]) begin // STD / EXT64 / M32 / M64
                            if (!rnd_is_spec_w) begin
                                if (rnd_e_bnd_w) begin
                                    rnd_fmt_r  <= u_sub[1:0];
                                    rnd_prec_r <= rnd_prec_eff_w;
                                    rnd_rc_r   <= cw_r[11:10];
                                end else begin
                                    pend_exc_r <= pend_exc_r | (rnd_inx_w ? XE_PE : 8'd0) | (rnd_rup_w ? XE_C1 : 8'd0);
                                end
                            end
                        end else if (u_sub == 4'd5) begin // BND_PRP
                            if (rnd_e_lt_emin_ff_w && cw_r[4]) begin
                                rnd_was_den_r <= 1'b1;
                                sh_m1_r       <= 1'b0; sh_m0_r <= 1'b1; sh_l_r <= 1'b0; sh_use_lzr_r <= 1'b0;
                            end else if (rnd_e_lt_emin_ff_w && !cw_r[4]) begin
                                rnd_was_den_r <= 1'b0;
                                pend_exc_r    <= pend_exc_r | XE_UE;
                            end else begin
                                rnd_was_den_r <= 1'b0;
                            end
                        end else if (u_sub == 4'd6) begin // BND_RND
                            aux_s_r <= {rnd_rup_w, rnd_inx_w};
                        end else if (u_sub == 4'd7) begin // BND_OVF
                            if (rnd_was_den_r) begin
                                if (aux_s_r[0]) pend_exc_r <= pend_exc_r | XE_UE | XE_PE | (aux_s_r[1] ? XE_C1 : 8'd0);
                            end else if (rnd_e_gt_emax_ff_w) begin
                                if (!cw_r[3]) begin
                                    pend_exc_r <= pend_exc_r | XE_OE | (aux_s_r[0] ? XE_PE : 8'd0) | (aux_s_r[1] ? XE_C1 : 8'd0);
                                end else if (rnd_ovf_inf_ff_w) begin
                                    pend_exc_r <= pend_exc_r | XE_OE | XE_PE | XE_C1;
                                end else begin
                                    pend_exc_r <= (pend_exc_r | XE_OE | XE_PE) & ~XE_C1;
                                end
                            end else begin
                                pend_exc_r <= pend_exc_r | (aux_s_r[0] ? XE_PE : 8'd0) | (aux_s_r[1] ? XE_C1 : 8'd0);
                            end
                        end
                    end

                    UOP_DIV: begin
                        if ((u_sub == 4'd0) || (u_sub == 4'd1)) begin
                            div_pc_r <= div_pc_w;
                            cnt_r    <= 7'd1; // Ensures DIV_STEP0 always shifts rem<<1 without decoding h_div_step0!
                        end else if (u_sub == 4'd4) begin // STEP0 (Radix-4 SRT: 13 / 28 / 33 steps for 24/53/64-bit!)
                            cnt_r <= (div_pc_r == 2'd0) ? 7'd12 : (div_pc_r == 2'd1) ? 7'd27 : 7'd32;
                        end else if ((u_sub == 4'd2) && (cnt_r != 7'd0)) begin
                            cnt_r <= cnt_r - 7'd1;
                        end else if (u_sub == 4'd3) begin // FIN stage 1: setup barrel left-shift + sticky!
                            sh_m1_r <= 1'b1; sh_m0_r <= 1'b0; sh_l_r <= 1'b1; sh_use_lzr_r <= 1'b0;
                        end
                    end

                    UOP_SQRT: begin
                        if ((u_sub == 4'd0) || (u_sub == 4'd1)) begin
                            div_pc_r <= div_pc_w;
                            cnt_r    <= (div_pc_w == 2'd0) ? 7'd25 : (div_pc_w == 2'd1) ? 7'd54 : 7'd65;
                        end else if ((u_sub == 4'd2) && (cnt_r != 7'd0)) begin
                            cnt_r <= cnt_r - 7'd1;
                        end else if (u_sub == 4'd3) begin // FIN stage 1: setup barrel left-shift + sticky!
                            sh_m1_r <= 1'b1; sh_m0_r <= 1'b0; sh_l_r <= 1'b1; sh_use_lzr_r <= 1'b0;
                        end
                    end

                    UOP_CMP: if (!br_flagq_w) begin
                        logic unord, lt, eq, has_den;
                        has_den = (X_r.c == XC_DEN) || (Y_r.c == XC_DEN);
                        unord = (X_r.c == XC_QNAN || X_r.c == XC_SNAN || X_r.c == XC_UNS ||
                                 Y_r.c == XC_QNAN || Y_r.c == XC_SNAN || Y_r.c == XC_UNS ||
                                 (u_sub <= 4'd1 && pend_exc_r[6]));
                        if (u_sub == 4'd2) begin
                            cmp_lt_r <= xy_y_gt_x_w;
                            cmp_eq_r <= exp_eq_w && mag_eq_w;
                        end else begin
                            if (unord) begin
                                lt = 1'b1; eq = 1'b1;
                                if ((u_sub == 4'd0) || X_r.c == XC_SNAN || Y_r.c == XC_SNAN || X_r.c == XC_UNS || Y_r.c == XC_UNS)
                                    pend_exc_r <= pend_exc_r | XE_IE;
                            end else begin
                                if (has_den && (u_sub <= 4'd1)) pend_exc_r <= pend_exc_r | XE_DE;
                                if (X_r.c == XC_ZERO && Y_r.c == XC_ZERO) begin
                                    lt = 1'b0; eq = 1'b1;
                                end else if (X_r.c == XC_INF && Y_r.c == XC_INF) begin
                                    eq = (X_r.s == Y_r.s); lt = X_r.s && !Y_r.s;
                                end else if (X_r.c == XC_INF) begin
                                    eq = 1'b0; lt = X_r.s;
                                end else if (Y_r.c == XC_INF) begin
                                    eq = 1'b0; lt = !Y_r.s;
                                end else if (X_r.s != Y_r.s) begin
                                    eq = 1'b0; lt = X_r.s;
                                end else begin
                                    eq = exp_eq_w && mag_eq_w;
                                    lt = eq ? 1'b0 : (X_r.s ? !xy_y_gt_x_w : xy_y_gt_x_w);
                                end
                            end
                            cmp_lt_r <= lt;
                            cmp_eq_r <= eq;
                            if (u_sub <= 4'd1) begin
                                sw_flags_r[14] <= unord || eq;
                                sw_flags_r[10] <= unord;
                                sw_flags_r[9]  <= 1'b0;
                                sw_flags_r[8]  <= unord || lt;
                            end
                        end
                    end

                    UOP_FIST: begin
                        case (u_sub)
                            4'd0, 4'd1, 4'd2: begin
                                fist_w_r     <= u_sub[2:0];
                                sh_m1_r      <= 1'b0; sh_m0_r <= 1'b1; sh_l_r <= 1'b0; sh_use_lzr_r <= 1'b0;
                            end
                            4'd3: begin // Stage 1 ROUND: save inx/rup in aux_s_r (overflow -> flag_q_r in flat block!)
                                aux_s_r  <= {fint_rup_w, fint_inx_w};
                            end
                            4'd4: begin // INDEF
                                pend_exc_r <= pend_exc_r | XE_IE;
                                st_v_r     <= 1'b1;
                                st_sup_r   <= !pop_wok_w;
                            end
                            4'd5: begin // Stage 2 PACK: check pure-FF R_r.m overflow + commit st_v_r!
                                pend_exc_r <= pend_exc_r | fist_exc_w;
                                st_v_r     <= 1'b1;
                                st_sup_r   <= !pop_wok_w;
                            end
                            default: ;
                        endcase
                    end

                    UOP_PACKST: if (!br_flagq_w) begin
                        st_v_r   <= 1'b1;
                        st_sup_r <= fop_is_store ? !wok_now_w : 1'b0;
                    end

                    UOP_PREM: begin
                        case (u_sub)
                            4'd0: begin
                                prem_q3_r <= 3'd0;
                                if (ediff_xy_w < 18'sd0) begin
                                    cnt_r         <= 7'd0;
                                    prem_incomp_r <= 1'b0;
                                    aux_s_r       <= (ediff_xy_w == -18'sd1) ? 2'b01 : 2'b10;
                                end else if (ediff_xy_w >= 18'sd64) begin
                                    cnt_r         <= 7'd32;
                                    prem_incomp_r <= 1'b1;
                                    aux_s_r       <= 2'b00;
                                end else begin
                                    cnt_r         <= 7'(ediff_xy_w);
                                    prem_incomp_r <= 1'b0;
                                    aux_s_r       <= 2'b00;
                                end
                            end
                            4'd1: begin
                                if (flag_q_r) begin
                                    cnt_r <= 7'd0;
                                end else begin
                                    prem_q3_r <= {prem_q3_r[1:0], div_rem_ge_w};
                                    if (cnt_r != 7'd0) cnt_r <= cnt_r - 7'd1;
                                end
                            end
                            4'd4: begin // ADJ1
                                prem_q3_r <= (aux_s_r == 2'b01) ? 3'd1 : (prem_q3_r + 3'd1);
                            end
                            4'd2: begin // FIN
                                sw_flags_r[10] <= prem_incomp_r;
                                if (!prem_incomp_r) begin
                                    sw_flags_r[8]  <= prem_q3_r[2];
                                    sw_flags_r[14] <= prem_q3_r[1];
                                    sw_flags_r[9]  <= prem_q3_r[0];
                                    pend_exc_r[7]  <= prem_q3_r[0];
                                end
                            end
                            default: ;
                        endcase
                    end

                    UOP_FSCALE: begin
                        case (u_sub)
                            4'd2: begin
                                sh_m1_r <= 1'b0; sh_m0_r <= 1'b1; sh_l_r <= 1'b0; sh_use_lzr_r <= 1'b0;
                            end
                            4'd3: if (fint_inx_w) pend_exc_r <= pend_exc_r | XE_PE | (fint_rup_w ? XE_C1 : 8'd0);
                            4'd5: quad_r   <= trig_qi_w[1:0];
                            4'd8: exp_k_r  <= (X_r.m[66:59] >= 8'hB5) ? (sqrt_eu_w + 18'sd1) : sqrt_eu_w;
                            4'd10: idx_r   <= u_imm12[7:0] + 8'(exp_ks_w + 6'sd8);
                            4'd11: exp_k_r <= fsc_signed_w;
                            4'd12: exp_k_r <= 18'sd0;
                            default: ;
                        endcase
                    end

                    UOP_BCD: begin
                        case (u_sub)
                            4'd0: begin bcd_sign_r <= act_mem_r[79]; cnt_r <= 7'd17; end
                            4'd1: begin idx_r <= u_imm12[7:0] + {4'd0, st_d_r[71:68]}; end
                            4'd3: begin bcd_sign_r <= R_r.s; aux_s_r <= {fint_rup_w, fint_inx_w}; end
                            4'd4: begin idx_r <= 8'd17; end
                            4'd9: begin
                                if (!bcd_ovf_r && aux_s_r[0])
                                    pend_exc_r <= pend_exc_r | XE_PE | (aux_s_r[1] ? XE_C1 : 8'd0);
                            end
                            4'd5: begin cnt_r <= 7'd59; end
                            4'd6: if (cnt_r != 7'd0) cnt_r <= cnt_r - 7'd1;
                            4'd7: begin
                                if (idx_r != 8'd0) idx_r <= idx_r - 8'd1;
                            end
                            default: ;
                        endcase
                    end

                    UOP_SPECIAL: begin
                        case (u_sub)
                            4'd0: if ((X_r.c == XC_SNAN) || (Y_r.c == XC_SNAN)) pend_exc_r <= pend_exc_r | XE_IE;
                            4'd1: if (X_r.c == XC_SNAN) pend_exc_r <= pend_exc_r | XE_IE;
                            4'd5: begin // FXAM (uses X_r.s!)
                                sw_flags_r[9] <= empty_rel_r[0] ? 1'b0 : X_r.s;
                                if (empty_rel_r[0]) begin
                                    {sw_flags_r[14], sw_flags_r[10], sw_flags_r[8]} <= 3'b101;
                                end else begin
                                    case (X_r.c)
                                        XC_UNS:          {sw_flags_r[14], sw_flags_r[10], sw_flags_r[8]} <= 3'b000;
                                        XC_QNAN, XC_SNAN:{sw_flags_r[14], sw_flags_r[10], sw_flags_r[8]} <= 3'b001;
                                        XC_NORM:         {sw_flags_r[14], sw_flags_r[10], sw_flags_r[8]} <= 3'b010;
                                        XC_INF:          {sw_flags_r[14], sw_flags_r[10], sw_flags_r[8]} <= 3'b011;
                                        XC_ZERO:         {sw_flags_r[14], sw_flags_r[10], sw_flags_r[8]} <= 3'b100;
                                        XC_DEN:          {sw_flags_r[14], sw_flags_r[10], sw_flags_r[8]} <= 3'b110;
                                        default:         {sw_flags_r[14], sw_flags_r[10], sw_flags_r[8]} <= 3'b000;
                                    endcase
                                end
                            end
                            default: ;
                        endcase
                    end

                    UOP_FLAG: begin
                        case (u_sub)
                            4'd0: pend_exc_r <= pend_exc_r | u_imm12[7:0];
                            4'd1: pend_exc_r <= pend_exc_r | XE_IE | XE_SF | XE_C1;
                            4'd2: pend_exc_r <= (pend_exc_r | XE_IE | XE_SF) & ~XE_C1;
                            4'd3: begin pend_exc_r[7] <= 1'b0; sw_flags_r[9] <= 1'b0; end
                            4'd4: sw_flags_r[10] <= u_imm12[0];
                            4'd5: cw_r <= sanitize_cw(act_mem_r[15:0]);
                            4'd6: begin
                                cw_r        <= 16'h037F;
                                sw_flags_r  <= 16'h0000;
                                top_r       <= 3'd0;
                                empty_rel_r <= 8'hFF;
                            end
                            4'd7: begin sw_flags_r[7:0] <= 8'h00; sw_flags_r[15] <= 1'b0; end
                            4'd8: begin
                                top_r       <= top_r + 3'd1;
                                empty_rel_r <= {empty_rel_r[0], empty_rel_r[7:1]};
                                if (!u_imm12[0]) sw_flags_r[9] <= 1'b0;
                            end
                            4'd9: begin
                                top_r         <= top_r - 3'd1;
                                empty_rel_r   <= {empty_rel_r[6:0], empty_rel_r[7]};
                                sw_flags_r[9] <= 1'b0;
                            end
                            4'd10: begin
                                logic [7:0] e_f;
                                e_f          = empty_rel_r;
                                e_f[fop_sti] = 1'b1;
                                if (u_imm12[0]) begin
                                    empty_rel_r <= {1'b1, e_f[7:1]};
                                    top_r       <= top_r + 3'd1;
                                end else begin
                                    empty_rel_r <= e_f;
                                end
                            end
                            4'd11: if (fxch_do_w) begin
                                empty_rel_r[0]       <= empty_rel_r[fop_sti];
                                empty_rel_r[fop_sti] <= empty_rel_r[0];
                                sw_flags_r[9]        <= 1'b0;
                            end
                            4'd12: pend_exc_r <= 8'd0;
                            4'd13: quad_r     <= u_imm12[1:0];
                            4'd15: idx_r      <= u_imm12[7:0];
                            default: ;
                        endcase
                    end

                    UOP_REG: begin
                        case (u_sub)
                            4'd10: aux_s_r <= {Y_r.s, X_r.s};
                            4'd11: begin
                                case (u_imm12[3:0])
                                    4'd7:  quad_r[1] <= 1'b1;
                                    4'd8:  quad_r[1] <= 1'b0;
                                    4'd10: idx_r     <= idx_r + 8'd17;
                                    default: ;
                                endcase
                            end
                            4'd14: idx_r <= idx_r + 8'd1;
                            4'd15: idx_r <= idx_r - 8'd1;
                            default: ;
                        endcase
                    end

                    UOP_ENV: begin
                        case (u_sub)
                            4'd0: begin
                                st_v_r <= 1'b1; st_sup_r <= 1'b0;
                                if (u_imm12[0]) cw_r[5:0] <= 6'h3F;
                            end
                            4'd1, 4'd2, 4'd3: begin st_v_r <= 1'b1; st_sup_r <= 1'b0; end
                            4'd4: begin
                                sw_flags_r <= {act_mem_r[15:14], 3'd0, act_mem_r[10:0]};
                                cnt_r      <= {4'd0, act_mem_r[13:11] - top_r};
                            end
                            4'd5: cw_r <= sanitize_cw(act_mem_r[15:0]);
                            4'd6: begin
                                for (int k = 0; k < 8; k++) begin
                                    empty_rel_r[k] <= (act_mem_r[2*(top_r + 3'(k)) +: 2] == 2'b11);
                                end
                            end
                            default: ;
                        endcase
                    end

                    UOP_LOOP: begin
                        case (u_sub)
                            4'd0: cnt_r <= u_imm12[6:0];
                            4'd1: if (cnt_r != 7'd0) cnt_r <= cnt_r - 7'd1;
                            4'd2: begin idx_r <= u_imm12[7:0]; cnt_r <= {1'b0, u_cond}; end
                            4'd3: if (cnt_r != 7'd0) begin cnt_r <= cnt_r - 7'd1; idx_r <= idx_r + 8'd1; end
                            default: ;
                        endcase
                    end

                    default: ;
                endcase

                if (is_done_w) begin
                    if (u_op != UOP_FLAG || u_sub != 4'd6) begin
                        sw_flags_r[6:0] <= sw_flags_r[6:0] | eff_pend_w[6:0];
                        if (eff_pend_w[7]) sw_flags_r[9] <= 1'b1;
                        else if ((u_op != UOP_CMP) && (u_op != UOP_PREM) && (u_op != UOP_SPECIAL) && (u_op != UOP_ENV))
                            sw_flags_r[9] <= 1'b0;
                    end
                    if (!launch_from_buf_w) begin
                        busy_r <= 1'b0;
                    end
                end
            end else if (disp_wait_r) begin
                disp_wait_r <= 1'b0;
                pc_r        <= disp_q;
            end

            if (launch_from_buf_w) begin
                busy_r        <= 1'b1;
                act_fop_r     <= q_head_fop_w;
                act_sup_pop_r <= q_head_sup_w;
                act_mcls_r    <= q_head_mcls_w;
                act_attr_r    <= q_head_attr_w;
                pend_exc_r    <= 8'd0;
                ret_sp_r      <= 2'd0;
                disp_wait_r   <= !disp_hit_now_w;
                if (disp_hit_now_w) pc_r <= disp_q;
            end
        end
    end

    assign debug_state = {busy_r, q_full_w, st_v_r, error_n, 2'b00, pc_r, sw_out};

`ifdef VERILATOR
    // DPI exports for 86Box full-system co-simulation (cosim_host.cpp)
`ifdef Z486_COSIM
    /* verilator lint_off BLKANDNBLK */
    export "DPI-C" task cosim_load_x87;
    task cosim_load_x87(input int cw, input int sw, input int tw, input int row,
                        input int lo, input int hi, input int se);
        if (row < 0) begin
            cw_r        = cw[15:0];
            sw_flags_r  = sw[15:0];
            top_r       = sw[13:11];
            busy_r      = 1'b0;
            pend_rw_v_r = 1'b0;
            st_v_r      = 1'b0;
            q_cnt_r     = 4'd0;
            q_head_r    = 3'd0;
            q_tail_r    = 3'd0;
            for (int r = 0; r < 8; r++) begin
                logic [2:0] arch_s;
                arch_s         = top_r + 3'(r);
                rmap_rel_r[r]  = arch_s;
                empty_rel_r[r] = (tw[arch_s*2 +: 2] == 2'b11);
                tw_ovr_v_r[r]  = (tw[r*2 +: 2] != 2'b11);
                tw_ovr_r[r]    = tw[r*2 +: 2];
            end
        end else begin
            logic [79:0] load_w;
            logic  [3:0] tag4_w;
            load_w = {se[15:0], hi, lo};
            tag4_w = tag4_from_80(load_w);
            ram_a[{5'd0, row[2:0]}] = {tag4_w, load_w};
            ram_b[{5'd0, row[2:0]}] = {tag4_w, load_w};
            stag_r[row[2:0]]        = tag4_w;
        end
    endtask
    /* verilator lint_on BLKANDNBLK */
`endif

    export "DPI-C" function cosim_x87_word;
    function int cosim_x87_word(input int idx);
        logic [79:0] r;
        logic [2:0]  p;
        if (idx == 0) return int'(cw_out);
        if (idx == 1) return int'(sw_out);
        if (idx == 2) return int'(tw_out);
        p = rmap_rel_r[3'((idx - 3) / 3) - top_r];
        r = (pend_rw_v_r && ({5'd0, p} == pend_rw_addr_r)) ? pend_rw_data_w[79:0] : ram_a[{5'd0, p}][79:0];
        case ((idx - 3) % 3)
            0: return int'(r[31:0]);
            1: return int'(r[63:32]);
            default: return int'(r[79:64]);
        endcase
    endfunction
`endif

endmodule
