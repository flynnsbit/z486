//
// Clean-Room Unified 68-Bit Microcoded x87 FPU Package (z486)
//
// Single-datapath 80-bit extended-precision FPU:
//   - Dual-copy 256 x 84-bit M10K Register/Constant RAM (R0..R7, T0..T7, K16..K255)
//   - Unpacked 68-bit working registers X, Y, R ({ovf, int, frac[62:0], G, R, S})
//   - Shared 68b adder/rounder, 2-cycle 68x68 DSP multiplier (9 DSPs),
//     68b barrel shifter + CLZ, Radix-4 (2-bit/cycle) FDIV, 1-bit/cycle FSQRT
//   - 1536 x 40-bit horizontal microcode ROM + 1024 x 12-bit dispatch ROM
//
package x87_fpu_pkg;

    // -------------------------------------------------------------------------
    // Operand class tags (3-bit)
    // -------------------------------------------------------------------------
    localparam logic [2:0]
        XC_ZERO = 3'd0,
        XC_DEN  = 3'd1,
        XC_NORM = 3'd2,
        XC_INF  = 3'd3,
        XC_QNAN = 3'd4,
        XC_SNAN = 3'd5,
        XC_UNS  = 3'd6;

    // Exception & C1 pending bitmask (8-bit): {C1, SF, PE, UE, OE, ZE, DE, IE}
    localparam logic [7:0]
        XE_IE = 8'h01,
        XE_DE = 8'h02,
        XE_ZE = 8'h04,
        XE_OE = 8'h08,
        XE_UE = 8'h10,
        XE_PE = 8'h20,
        XE_SF = 8'h40,
        XE_C1 = 8'h80;

    // Unpacked internal 68-bit floating-point register
    typedef struct packed {
        logic               z;      // Original raw exponent field was 0
        logic [2:0]         c;      // Class (XC_*)
        logic               s;      // Sign bit
        logic signed [17:0] e;      // Signed biased exponent (bias = 16383)
        logic [67:0]        m;      // {ovf, int_bit, frac[62:0], G, R, S}
    } x87_ureg_t;

    // -------------------------------------------------------------------------
    // 40-bit Horizontal Microcode Word Layout:
    //   [39:35] op    (5b) : Primary datapath operation (UOP_*)
    //   [34:31] sub   (4b) : Sub-operation / variant
    //   [30:27] ra    (4b) : Port A RAM read source (RSEL_*)
    //   [26:23] rb    (4b) : Port B RAM read source (RSEL_*)
    //   [22:20] rw    (3b) : RAM write & stack pointer action (RW_*)
    //   [19:18] flow  (2b) : Control flow (FLOW_*)
    //   [17:12] cond  (6b) : Branch condition (UCOND_*) / misc small imm
    //   [11:0]  imm12 (12b): 11-bit branch/call target OR 8-bit constant/imm
    // -------------------------------------------------------------------------

    // Primary opcodes [39:35]
    localparam logic [4:0]
        UOP_NOP     = 5'd0,   // No datapath op (RAM read/write/branch/done only)
        UOP_UNPACK  = 5'd1,   // Unpack RAM/cmd_mem into X and/or Y (sub selects mode)
        UOP_PREP_AD = 5'd2,   // FADD/FSUB prep: compare exp/mag, swap X/Y, compute shamt & eff_sub
        UOP_ALIGN   = 5'd3,   // Right-shift Y.m by shamt_r with sticky -> Y.m
        UOP_ADD     = 5'd4,   // 68-bit adder: R.m = X.m +/- Y.m (sub selects ADD/SUB/RSUB/NEG/ABS/COPY)
        UOP_NORM    = 5'd5,   // Normalize R (or X/Y) via CLZ left-shift or 1-bit right-shift
        UOP_ROUND   = 5'd6,   // IEEE-754 round R according to PC/RC/format (sub selects format)
        UOP_MUL     = 5'd7,   // Pipelined 68x68 DSP multiply (sub=0 launch, 1 collect->R, 2 launch+exp)
        UOP_DIV     = 5'd8,   // Radix-4 (2-bit/cycle) FDIV (sub=0 init, 1 step, 2 finish->R)
        UOP_SQRT    = 5'd9,   // 1-bit/cycle FSQRT (sub=0 init, 1 step, 2 finish->R)
        UOP_CMP     = 5'd10,  // Compare X vs Y -> SW C3/C2/C0 (+ IE/DE check)
        UOP_FILD    = 5'd11,  // Convert signed int16/32/64 from cmd_mem -> R
        UOP_FIST    = 5'd12,  // Convert X -> signed int16/32/64 into st_d (sub selects step/width)
        UOP_PACKST  = 5'd13,  // Pack R/X/CW/SW/TW/raw80 -> st_d & assert st_v
        UOP_PREM    = 5'd14,  // FPREM/FPREM1 step & init (sub=0 init, 1 step, 2 finish)
        UOP_FSCALE  = 5'd15,  // FSCALE / FXTRACT / FRNDINT helpers
        UOP_BCD     = 5'd16,  // FBLD / FBSTP double-dabble nibble encode/decode
        UOP_SPECIAL = 5'd17,  // Special value & NaN/Zero/Inf/Indef generators + FXAM
        UOP_FLAG    = 5'd18,  // Set/clear pend_exc, SW CC/C1/C2, CW, TOP, empty, FNINIT, FNCLEX
        UOP_REG     = 5'd19,  // Working reg moves/swaps/sign ops/exp ops (X<->Y, R->X, R->Y, etc.)
        UOP_ENV     = 5'd20,  // FLDENV / FRSTOR / FSTENV / FSAVE item stream ops
        UOP_LOOP    = 5'd21;  // Loop counter set / decrement-and-branch (uses cnt_r)

    // Port A / Port B RAM read selectors [30:27] / [26:23]
    localparam logic [3:0]
        RSEL_NONE = 4'd0,     // No RAM read / hold
        RSEL_ST0  = 4'd1,     // Stack ST(0)
        RSEL_ST1  = 4'd2,     // Stack ST(1)
        RSEL_STI  = 4'd3,     // Stack ST(cmd_modrm[2:0])
        RSEL_STM1 = 4'd4,     // Stack ST(-1) = (top - 1)
        RSEL_T0   = 4'd5,     // Temp T0 (addr 8)
        RSEL_T1   = 4'd6,     // Temp T1 (addr 9)
        RSEL_T2   = 4'd7,     // Temp T2 (addr 10)
        RSEL_T3   = 4'd8,     // Temp T3 (addr 11)
        RSEL_T4   = 4'd9,     // Temp T4 (addr 12)
        RSEL_T5   = 4'd10,    // Temp T5 (addr 13)
        RSEL_T6   = 4'd11,    // Temp T6 (addr 14)
        RSEL_T7   = 4'd12,    // Temp T7 (addr 15)
        RSEL_KON  = 4'd13,    // Constant ROM/RAM at imm12[7:0] (or idx_r when sub[3]=1)
        RSEL_IDX  = 4'd14,    // Indexed RAM at idx_r (for poly table / FRSTOR / FSAVE)
        RSEL_DST  = 4'd15;    // Destination stack slot (ST(0) or ST(i) per fop_dst_sti)

    // RAM write & stack pointer actions [22:20]
    localparam logic [2:0]
        RW_NONE     = 3'd0,   // No RAM write
        RW_R_DST    = 3'd1,   // Pack R -> dst stack slot (ST(0) or ST(i)), commit if wok
        RW_R_PUSH   = 3'd2,   // Push (top-1) & pack R -> new ST(0), commit if wok
        RW_R_TEMP   = 3'd3,   // Pack R -> temp T[rb[2:0]] (addr 8 + rb[2:0])
        RW_X_DST    = 3'd4,   // Pack X (or raw80_r) -> dst stack slot
        RW_X_PUSH   = 3'd5,   // Push (top-1) & write raw80_r/X -> new ST(0)
        RW_POP1     = 3'd6,   // Pop 1 stack slot (mark empty[top]=1, top+1)
        RW_POP_FOP  = 3'd7;   // Pop fop_pops (0/1/2) stack slots (if wok)

    // Control flow [19:18]
    localparam logic [1:0]
        FLOW_NEXT   = 2'd0,   // pc <= pc + 1
        FLOW_BR     = 2'd1,   // if (cond_eval) pc <= imm12[10:0] else pc + 1
        FLOW_CALL   = 2'd2,   // push pc+1, pc <= imm12[10:0]
        FLOW_END    = 2'd3;   // cond[0]=0: RET (pop ret_stk); cond[0]=1: DONE (finish cmd!)

    // Branch conditions [17:12] (bit 5 = invert when cond[5:0] < 64; let's use [17]=invert, [16:12]=32 conditions!)
    // Actually 6 bits = 64 conditions (32 positive + 32 inverted via bit [17] = inv!):
    localparam logic [4:0]
        UC_TRUE       = 5'd0,  // Always true (unconditional JMP)
        UC_BOTH_NORM  = 5'd1,  // X.c==NORM && Y.c==NORM && !st_fault (fast path!)
        UC_X_NORM     = 5'd2,  // X.c==NORM
        UC_X_ZERO     = 5'd3,  // X.c==ZERO
        UC_X_DEN      = 5'd4,  // X.c==DEN
        UC_X_INF      = 5'd5,  // X.c==INF
        UC_X_NAN      = 5'd6,  // X.c==QNAN || X.c==SNAN
        UC_X_UNS      = 5'd7,  // X.c==UNS
        UC_Y_NORM     = 5'd8,  // Y.c==NORM
        UC_Y_ZERO     = 5'd9,  // Y.c==ZERO
        UC_Y_DEN      = 5'd10, // Y.c==DEN
        UC_Y_INF      = 5'd11, // Y.c==INF
        UC_Y_NAN      = 5'd12, // Y.c==QNAN || Y.c==SNAN
        UC_X_SIGN     = 5'd13, // X.s == 1
        UC_Y_SIGN     = 5'd14, // Y.s == 1
        UC_R_ZERO     = 5'd15, // R.m == 0
        UC_R_NEED_NRM = 5'd16, // !R.m[67] && !R.m[66] (cancellation -> needs CLZ norm!)
        UC_ST0_EMPTY  = 5'd17, // empty[top]
        UC_STI_EMPTY  = 5'd18, // empty[top + i]
        UC_ST1_EMPTY  = 5'd19, // empty[top + 1]
        UC_STM1_FULL  = 5'd20, // !empty[top - 1] (stack overflow!)
        UC_EFF_SUB    = 5'd21, // eff_sub_r == 1
        UC_FOP_REV    = 5'd22, // Reversed operand order (FSUBR/FDIVR)
        UC_FOP_POP    = 5'd23, // Instruction pops stack (FADDP/FSTP/FCOMP/etc.)
        UC_CNT_NZ     = 5'd24, // cnt_r != 0 (loop continue)
        UC_UNM_EXC    = 5'd25, // Unmasked exception pending (!wok)
        UC_CMP_LT     = 5'd26, // cmp_lt_r
        UC_CMP_EQ     = 5'd27, // cmp_eq_r
        UC_FLAG_Q     = 5'd28, // General auxiliary predicate flag_q_r (e.g. |x|>=2^63, FIST ovf, C2, etc.)
        UC_IN_VALID   = 5'd29, // Stream input ready (in_q_r)
        UC_ST_BUSY    = 5'd30, // Store output busy (st_v_r && !st_ack)
        UC_MISC       = 5'd31; // Misc predicate (quad_r[0] / fop_extra)

    // -------------------------------------------------------------------------
    // Fixed Constant & Temp RAM Addresses (0..255)
    // -------------------------------------------------------------------------
    localparam logic [7:0]
        ADDR_T0       = 8'd8,
        ADDR_T1       = 8'd9,
        ADDR_T2       = 8'd10,
        ADDR_T3       = 8'd11,
        ADDR_T4       = 8'd12,
        ADDR_T5       = 8'd13,
        ADDR_T6       = 8'd14,
        ADDR_T7       = 8'd15,
        // Architectural FLD constants (16..22)
        ADDR_K_ONE    = 8'd16,
        ADDR_K_L2T    = 8'd17,
        ADDR_K_L2E    = 8'd18,
        ADDR_K_PI     = 8'd19,
        ADDR_K_LG2    = 8'd20,
        ADDR_K_LN2    = 8'd21,
        ADDR_K_ZERO   = 8'd22,
        // Helper constants (23..31)
        ADDR_K_HALF   = 8'd23,
        ADDR_K_TWO    = 8'd24,
        ADDR_K_INDEF  = 8'd25,
        ADDR_K_PIO2_0 = 8'd26,
        ADDR_K_PIO2_1 = 8'd27,
        ADDR_K_PIO2_2 = 8'd28,
        ADDR_K_PIO4   = 8'd29,
        ADDR_K_INV_PIO2 = 8'd30,
        ADDR_K_TWO_LN2  = 8'd31;

    // -------------------------------------------------------------------------
    // Helper Functions (Pure Combinational, Synthesizable)
    // -------------------------------------------------------------------------
    function automatic logic [3:0] tag4_from_80(input logic [79:0] w);
        logic       is_z, is_inf, is_norm, is_mid;
        logic [14:0] ex;
        logic [63:0] sg;
        ex      = w[78:64];
        sg      = w[63:0];
        is_z    = (ex == 15'd0) && (sg == 64'd0);
        is_inf  = (ex == 15'h7FFF) && (sg == 64'h8000_0000_0000_0000);
        is_norm = (ex != 15'd0) && (ex != 15'h7FFF) && sg[63];
        is_mid  = is_norm && ((ex[14:12] == 3'b011) || (ex[14:12] == 3'b100));
        return {is_norm, is_z, is_inf, is_mid};
    endfunction

    function automatic logic [1:0] tw2_from_tag4(input logic is_empty, input logic [3:0] t4);
        if (is_empty) return 2'b11;       // Empty
        if (t4[2])    return 2'b01;       // Zero
        if (t4[3])    return 2'b00;       // Valid normal
        return 2'b10;                     // Special (NaN / Inf / Denormal / Unnormal)
    endfunction

    function automatic x87_ureg_t unpack_m80(input logic [79:0] w);
        x87_ureg_t r;
        r.s = w[79];
        r.m = {1'b0, w[63:0], 3'b000};
        r.e = {3'b000, w[78:64]};
        r.z = (w[78:64] == 15'd0);
        if (w[78:64] == 15'd0) begin
            r.c = (w[63:0] == 64'd0) ? XC_ZERO : XC_DEN;
            r.e = (w[63:0] == 64'd0) ? 18'sd0 : 18'sd1;
        end else if (!w[63]) begin
            r.c = XC_UNS;
        end else if (w[78:64] == 15'h7FFF) begin
            r.c = (w[62:0] == 63'd0) ? XC_INF : (w[62] ? XC_QNAN : XC_SNAN);
        end else begin
            r.c = XC_NORM;
        end
        return r;
    endfunction

    function automatic x87_ureg_t unpack_m32(input logic [31:0] w);
        x87_ureg_t r;
        logic [7:0]  ex;
        logic [22:0] fr;
        ex  = w[30:23];
        fr  = w[22:0];
        r.s = w[31];
        r.z = 1'b0;
        if (ex == 8'd0) begin
            if (fr == 23'd0) begin
                r.c = XC_ZERO;
                r.e = 18'sd0;
                r.m = 68'd0;
            end else begin
                r.c = XC_DEN;
                r.e = 18'sd16257; // 16383 - 126
                r.m = {2'b00, fr, 43'd0};
            end
        end else if (ex == 8'hFF) begin
            r.e = 18'sd32767;
            if (fr == 23'd0) begin
                r.c = XC_INF;
                r.m = {2'b01, 66'd0};
            end else begin
                r.c = fr[22] ? XC_QNAN : XC_SNAN;
                r.m = {2'b01, 1'b1, fr[21:0], 43'd0}; // Quietened payload
            end
        end else begin
            r.c = XC_NORM;
            r.e = 18'sd16256 + {10'd0, ex}; // 16383 - 127 + ex
            r.m = {2'b01, fr, 43'd0};
        end
        return r;
    endfunction

    function automatic x87_ureg_t unpack_m64(input logic [63:0] w);
        x87_ureg_t r;
        logic [10:0] ex;
        logic [51:0] fr;
        ex  = w[62:52];
        fr  = w[51:0];
        r.s = w[63];
        r.z = 1'b0;
        if (ex == 11'd0) begin
            if (fr == 52'd0) begin
                r.c = XC_ZERO;
                r.e = 18'sd0;
                r.m = 68'd0;
            end else begin
                r.c = XC_DEN;
                r.e = 18'sd15361; // 16383 - 1022
                r.m = {2'b00, fr, 14'd0};
            end
        end else if (ex == 11'h7FF) begin
            r.e = 18'sd32767;
            if (fr == 52'd0) begin
                r.c = XC_INF;
                r.m = {2'b01, 66'd0};
            end else begin
                r.c = fr[51] ? XC_QNAN : XC_SNAN;
                r.m = {2'b01, 1'b1, fr[50:0], 14'd0}; // Quietened payload
            end
        end else begin
            r.c = XC_NORM;
            r.e = 18'sd15360 + {7'd0, ex}; // 16383 - 1023 + ex
            r.m = {2'b01, fr, 14'd0};
        end
        return r;
    endfunction

    function automatic logic [79:0] pack_m80(input x87_ureg_t r);
        logic [14:0] ex;
        if (r.c == XC_ZERO)      return {r.s, 15'd0, 64'd0};
        if (r.c == XC_INF)       return {r.s, 15'h7FFF, 64'h8000_0000_0000_0000};
        if (r.c == XC_QNAN || r.c == XC_SNAN) return {r.s, 15'h7FFF, r.m[66:3]};
        if (r.c == XC_UNS)       return {r.s, r.e[14:0], r.m[66:3]};
        ex = (r.e == 18'sd32767) ? 15'h7FFF : (r.m[66] ? r.e[14:0] : 15'd0);
        return {r.s, ex, r.m[66:3]};
    endfunction

    // 80387/487 write-ok predicate: returns 1 if architectural result / store commits
    function automatic logic x87_write_ok(input logic [7:0] pend, input logic [15:0] cw, input logic is_store);
        logic [5:0] unm;
        unm = pend[5:0] & ~cw[5:0];
        if ((pend[0] && unm[0]) || (pend[2] && unm[2])) return 1'b0; // Unmasked IE or ZE
        if (pend[1] && unm[1]) return 1'b0;                          // Unmasked DE
        if (is_store && (unm[3] || unm[4])) return 1'b0;             // Store suppresses on unmasked OE/UE
        return 1'b1;
    endfunction

    // 64-bit leading-zero counter (returns 0..64)
    function automatic logic [6:0] clz64(input logic [63:0] v);
        logic [6:0] n;
        logic [31:0] v32;
        logic [15:0] v16;
        logic [7:0]  v8;
        logic [3:0]  v4;
        logic [1:0]  v2;
        if (v == 64'd0) return 7'd64;
        n = 7'd0;
        if (v[63:32] == 32'd0) begin n[5] = 1'b1; v32 = v[31:0]; end else v32 = v[63:32];
        if (v32[31:16] == 16'd0) begin n[4] = 1'b1; v16 = v32[15:0]; end else v16 = v32[31:16];
        if (v16[15:8] == 8'd0) begin n[3] = 1'b1; v8 = v16[7:0]; end else v8 = v16[15:8];
        if (v8[7:4] == 4'd0) begin n[2] = 1'b1; v4 = v8[3:0]; end else v4 = v8[7:4];
        if (v4[3:2] == 2'd0) begin n[1] = 1'b1; v2 = v4[1:0]; end else v2 = v4[3:2];
        if (v2[1] == 1'b0) n[0] = 1'b1;
        return n;
    endfunction

    // 68-bit right shift with sticky bit folded into LSB (m[0])
    function automatic logic [67:0] shr68_sticky(input logic [67:0] v, input logic [6:0] sh);
        logic [67:0] r;
        logic        st;
        if (sh >= 7'd68) begin
            return {67'd0, |v};
        end
        r  = v;
        st = 1'b0;
        if (sh[6]) begin st = st | (|r[63:0]); r = {64'd0, r[67:64]}; end
        if (sh[5]) begin st = st | (|r[31:0]); r = {32'd0, r[67:32]}; end
        if (sh[4]) begin st = st | (|r[15:0]); r = {16'd0, r[67:16]}; end
        if (sh[3]) begin st = st | (|r[7:0]);  r = {8'd0,  r[67:8]};  end
        if (sh[2]) begin st = st | (|r[3:0]);  r = {4'd0,  r[67:4]};  end
        if (sh[1]) begin st = st | (|r[1:0]);  r = {2'd0,  r[67:2]};  end
        if (sh[0]) begin st = st | r[0];       r = {1'b0,  r[67:1]};  end
        r[0] = r[0] | st;
        return r;
    endfunction

    // Clean CW load (bit 6 = 1, reserved bits 15:13, 7 = 0)
    function automatic logic [15:0] sanitize_cw(input logic [15:0] v);
        return (v & 16'h1F3F) | 16'h0040;
    endfunction

endpackage
