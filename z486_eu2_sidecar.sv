//
// z486x EU2 Sidecar: Compact Iterative Shifter, 3-DSP Multiplier & Single-Adder Non-Restoring Divider
//
`include "z486_platform.svh"
`include "z486_types.svh"

module z486_eu2_sidecar (
    input  logic        clk,
    input  logic        reset_n,

    input  logic        start,
    input  logic [5:0]  op,          // OP_SHIFT_MAR, OP_SHL..OP_SHRD, OP_MUL..OP_IDIV
    input  logic [1:0]  sz_enc,      // 0=8b, 1=16b, 2=32b
    input  logic [2:0]  mar_reg,     // ModR/M reg[2:0] for OP_SHIFT_MAR (0..7 = ROL..SAR)
    input  logic [2:0]  flag_ctl,
    input  logic [14:0] imm15,       // imm15==1 -> 2/3-operand IMUL (do not write T0)
    input  logic [31:0] src_a,       // value / dividend low (or AX for 8b DIV)
    input  logic [31:0] src_b,       // count / multiplier / dividend high (or divisor8 for 8b DIV)
    input  logic [31:0] t1_in,       // divisor for 16/32b DIV/IDIV, or count for 3-op SHLD/SHRD
    input  logic [31:0] eflags_in,

    output logic        busy,
    output logic        done,
    output logic        div_fault,   // #DE (vector 0) on DIV/IDIV divide-by-zero or overflow
    output logic [31:0] res_out,
    output logic [31:0] res_non_mul_out,
    output logic        t0_we,
    output logic [31:0] t0_out,
    output logic        eflags_we,
    output logic [31:0] eflags_out
);

    typedef enum logic [3:0] {
        S_IDLE      = 4'd0,
        S_SHIFT_A   = 4'd1,
        S_SHIFT_RUN = 4'd2,
        S_SHIFT_B   = 4'd3,
        S_MUL_W     = 4'd4,
        S_DIV_INIT  = 4'd5,
        S_DIV_ABS_A = 4'd6,
        S_DIV_ABS_B = 4'd7,
        S_DIV_ABS_C = 4'd8,
        S_DIV_NORM  = 4'd9,
        S_DIV_RUN   = 4'd10,
        S_DIV_END   = 4'd11,
        S_DIV_NEG_Q = 4'd12,
        S_DIV_NEG_R = 4'd13,
        S_BSF       = 4'd14,
        S_CMPXCHG   = 4'd15
    } state_t;

    state_t      state;
    logic [5:0]  op_r;
    logic [1:0]  sz_r;
    logic [2:0]  fctl_r;
    logic        two_op_imul_r;
    logic [2:0]  sh_sop_r;
    logic        sh_is_shxd_r, sh_shxd_right_r;
    logic [31:0] a_r, b_r, c_r, efl_r;

    // Compact 1-bit/cycle iterative shift/rotate/SHLD/SHRD registers (fast reg shifts run 1c in z486.sv!)
    logic [4:0]  sh_cnt_r;
    logic        sh_orig1_r, sh_orig_nz_r, sh_cf_r, sh_orig_msb_r;

    function automatic logic odd_par8_n(input logic [7:0] b);
        begin
            odd_par8_n = ~(^b);
        end
    endfunction

    wire [31:0] wmask32_w = (sz_r == 2'd0) ? 32'h0000_00FF :
                            (sz_r == 2'd1) ? 32'h0000_FFFF : 32'hFFFF_FFFF;

    // -------------------------------------------------------------------------
    // Compact Iterative Shift / Rotate / SHLD / SHRD Flag Evaluator
    // -------------------------------------------------------------------------
    logic [31:0] sh_efl_comb;
    logic        sh_efl_we_comb;

    always_comb begin
        logic cf, of_f, zf, sf, pf, new_msb, new_msb1;
        logic upd_szp, upd_cf_of, clr_af;

        cf             = sh_cf_r;
        of_f           = efl_r[EFL_BIT_OF];
        new_msb        = (sz_r == 2'd0) ? a_r[7] : (sz_r == 2'd1) ? a_r[15] : a_r[31];
        new_msb1       = (sz_r == 2'd0) ? a_r[6] : (sz_r == 2'd1) ? a_r[14] : a_r[30];
        sh_efl_comb    = efl_r;
        sh_efl_we_comb = 1'b0;
        upd_szp        = 1'b0;
        upd_cf_of      = 1'b0;
        clr_af         = 1'b0;

        if (sh_orig_nz_r) begin
            if (sh_is_shxd_r) begin
                if (sh_orig1_r) of_f = sh_orig_msb_r ^ new_msb;
                upd_szp = (fctl_r != FLG_NONE);
            end else begin
                case (sh_sop_r)
                    3'd0: begin if (sh_orig1_r) of_f = new_msb ^ cf;               upd_cf_of = (fctl_r == FLG_SHIFT); end
                    3'd1: begin if (sh_orig1_r) of_f = new_msb ^ new_msb1;         upd_cf_of = (fctl_r == FLG_SHIFT); end
                    3'd2: begin if (sh_orig1_r) of_f = new_msb ^ cf;               upd_cf_of = (fctl_r == FLG_SHIFT); end
                    3'd3: begin if (sh_orig1_r) of_f = sh_orig_msb_r ^ efl_r[EFL_BIT_CF]; upd_cf_of = (fctl_r == FLG_SHIFT); end
                    3'd4, 3'd6: begin if (sh_orig1_r) of_f = new_msb ^ cf;         upd_szp = (fctl_r == FLG_SHIFT); clr_af = 1'b1; end
                    default: begin
                        if (sh_orig1_r) of_f = (sh_sop_r == 3'd5) ? sh_orig_msb_r : 1'b0;
                        upd_szp = (fctl_r == FLG_SHIFT);
                        clr_af  = 1'b1;
                    end
                endcase
            end
        end

        zf = (a_r == 32'd0);
        sf = new_msb;
        pf = odd_par8_n(a_r[7:0]);
        if (upd_szp) begin
            sh_efl_comb = (efl_r & (clr_af ? ~32'h0000_08D5 : ~32'h0000_08C5)) |
                          (cf ? 32'h1 : 32'd0) | (pf ? 32'h4 : 32'd0) |
                          (zf ? 32'h40 : 32'd0) | (sf ? 32'h80 : 32'd0) |
                          (of_f ? 32'h800 : 32'd0);
            sh_efl_we_comb = 1'b1;
        end else if (upd_cf_of) begin
            sh_efl_comb    = (efl_r & ~32'h0000_0801) | (cf ? 32'h1 : 32'd0) | (of_f ? 32'h800 : 32'd0);
            sh_efl_we_comb = 1'b1;
        end
    end

    // -------------------------------------------------------------------------
    // 3-DSP Multiplier (`dsp_mul.sv`)
    // -------------------------------------------------------------------------
    wire        mul_start_pulse = start && (op == OP_MUL || op == OP_IMUL);
    wire [63:0] mul_prod;
    wire        mul_done;

    dsp_mul u_dsp_mul (
        .clk          (clk),
        .reset_n      (reset_n),
        .start        (mul_start_pulse),
        .op_size      (sz_enc),
        .is_signed    (op == OP_IMUL),
        .multiplicand (src_a),
        .multiplier   (src_b),
        .product      (mul_prod),
        .done         (mul_done),
        .active       ()
    );

    // -------------------------------------------------------------------------
    // Single-Adder 1-Bit/Cycle Non-Restoring + 4-Bit Leading-Zero-Skip Divider
    // Shares ONE 36-bit add/sub across non-restoring steps, remainder restore,
    // overflow compare, and all IDIV 2's-complement negations (-270b adders!).
    // -------------------------------------------------------------------------
    logic [5:0]  div_rem_steps;
    logic        div_r_nonneg;
    logic        div_signed;
    logic        div_neg_q, div_neg_r, div_neg_dvs_r, div_lo_nz_r;

    logic [35:0] div_alu_a, div_alu_b, div_alu_res;
    logic        div_alu_sub, div_alu_cin;
    logic [31:0] div_q_next, div_r_next;
    logic        div_rn_next;
    logic [31:0] div_step_efl;

    always_comb begin
        logic        q_msb, a_msb, b_msb, res_msb, carry, div_pf, af, div_zf, div_sf, of_d;
        logic [35:0] r_s36, r1_sh36;
        logic [31:0] a_s, res_s;

        q_msb   = (sz_r == 2'd0) ? a_r[7] : (sz_r == 2'd1) ? a_r[15] : a_r[31];
        r_s36   = div_r_nonneg ? {4'd0, (b_r & wmask32_w)}
                               : {4'hF, (b_r & wmask32_w) | ~wmask32_w};
        r1_sh36 = {r_s36[34:0], q_msb};

        div_alu_a   = r1_sh36;
        div_alu_b   = {4'd0, c_r};
        div_alu_sub = div_r_nonneg;
        div_alu_cin = 1'b0;

        case (state)
            S_DIV_ABS_A,
            S_DIV_NEG_Q: begin div_alu_a = 36'd0; div_alu_b = {4'd0, a_r}; div_alu_sub = 1'b1; end
            S_DIV_ABS_B: begin div_alu_a = 36'd0; div_alu_b = {4'd0, b_r}; div_alu_sub = 1'b1; div_alu_cin = div_lo_nz_r; end
            S_DIV_ABS_C: begin div_alu_a = 36'd0; div_alu_b = {4'd0, c_r}; div_alu_sub = 1'b1; end
            S_DIV_NEG_R: begin div_alu_a = 36'd0; div_alu_b = {4'd0, b_r}; div_alu_sub = 1'b1; end
            S_DIV_NORM:  begin div_alu_a = {4'd0, b_r}; div_alu_b = {4'd0, c_r}; div_alu_sub = 1'b1; end
            S_DIV_END:   begin div_alu_a = {4'd0, b_r}; div_alu_b = {4'd0, c_r}; div_alu_sub = 1'b0; end
            S_CMPXCHG:   begin div_alu_a = {4'd0, c_r}; div_alu_b = {4'd0, a_r}; div_alu_sub = 1'b1; end
            default: ;
        endcase

        div_alu_res = div_alu_sub ? (div_alu_a - div_alu_b - {35'd0, div_alu_cin})
                                  : (div_alu_a + div_alu_b);

        div_rn_next = ~div_alu_res[35];
        div_q_next  = {a_r[30:0], div_rn_next} & wmask32_w;
        div_r_next  = div_alu_res[31:0] & wmask32_w;

        // Exact 386/486 undocumented DIV flags from final non-restoring step
        a_s     = r1_sh36[31:0] & wmask32_w;
        res_s   = div_r_next;
        a_msb   = (sz_r == 2'd0) ? a_s[7]   : (sz_r == 2'd1) ? a_s[15]   : a_s[31];
        b_msb   = (sz_r == 2'd0) ? c_r[7]   : (sz_r == 2'd1) ? c_r[15]   : c_r[31];
        res_msb = (sz_r == 2'd0) ? res_s[7] : (sz_r == 2'd1) ? res_s[15] : res_s[31];
        carry   = (sz_r == 2'd0) ? (div_alu_res[8]  ^ r1_sh36[8])  :
                  (sz_r == 2'd1) ? (div_alu_res[16] ^ r1_sh36[16]) :
                                   (div_alu_res[32] ^ r1_sh36[32]);
        div_pf  = odd_par8_n(res_s[7:0]);
        af      = ((a_s ^ c_r ^ res_s) & 32'h10) != 32'd0;
        div_zf  = (res_s == 32'd0);
        div_sf  = res_msb;
        of_d    = div_r_nonneg ? ((a_msb ^ b_msb) && (a_msb ^ res_msb))
                               : ((~(a_msb ^ b_msb)) && (a_msb ^ res_msb));

        div_step_efl = (efl_r & ~32'h0000_08D5) |
                       (carry  ? 32'h001 : 32'd0) |
                       (div_pf ? 32'h004 : 32'd0) |
                       (af     ? 32'h010 : 32'd0) |
                       (div_zf ? 32'h040 : 32'd0) |
                       (div_sf ? 32'h080 : 32'd0) |
                       (of_d   ? 32'h800 : 32'd0);
    end

    // -------------------------------------------------------------------------
    // Main EU2 State Machine
    // -------------------------------------------------------------------------
    logic        done_r, div_fault_r, t0_we_r, eflags_we_r;

    logic        mul_fire_c, mul_t0_we_c, mul_efl_we_c;
    logic [31:0] mul_res_c, mul_t0_c, mul_efl_c;
    always_comb begin
        logic        ov;
        logic [31:0] lo_v, hi_v;
        mul_fire_c   = (state == S_MUL_W) && mul_done;
        mul_t0_we_c  = 1'b0;
        mul_t0_c     = 32'd0;
        if (sz_r == 2'd0) begin
            lo_v = {16'd0, mul_prod[39:24]};
            hi_v = 32'd0;
            ov   = (op_r == OP_IMUL) ? (mul_prod[39:32] != {8{mul_prod[31]}})
                                     : (mul_prod[39:32] != 8'd0);
        end else if (sz_r == 2'd1) begin
            lo_v        = {16'd0, mul_prod[31:16]};
            hi_v        = {16'd0, mul_prod[47:32]};
            ov          = (op_r == OP_IMUL) ? (mul_prod[47:32] != {16{mul_prod[31]}})
                                            : (mul_prod[47:32] != 16'd0);
            mul_t0_we_c = !two_op_imul_r;
            mul_t0_c    = hi_v;
        end else begin
            lo_v        = mul_prod[31:0];
            hi_v        = mul_prod[63:32];
            ov          = (op_r == OP_IMUL) ? (mul_prod[63:32] != {32{mul_prod[31]}})
                                            : (mul_prod[63:32] != 32'd0);
            mul_t0_we_c = !two_op_imul_r;
            mul_t0_c    = hi_v;
        end
        mul_res_c    = lo_v;
        mul_efl_we_c = (fctl_r != FLG_NONE);
        mul_efl_c    = (efl_r & ~32'h0000_0801) | (ov ? 32'h0000_0801 : 32'd0);
    end

    assign busy            = (state != S_IDLE);
    assign done            = done_r || mul_fire_c;
    assign div_fault       = div_fault_r;
    assign res_out         = mul_fire_c ? mul_res_c : a_r;
    assign res_non_mul_out = a_r;
    assign t0_we           = t0_we_r || (mul_fire_c && mul_t0_we_c);
    assign t0_out          = mul_fire_c ? mul_t0_c : b_r;
    assign eflags_we       = eflags_we_r || (mul_fire_c && mul_efl_we_c);
    assign eflags_out      = (mul_fire_c && mul_efl_we_c) ? mul_efl_c : efl_r;

    // Reset-free guarded datapath registers (~185 FFs: all initialized on start in S_IDLE -> saves ~60 ALMs!)
    always_ff @(posedge clk) begin
        case (state)
            S_IDLE: begin
                if (start) begin
                    op_r            <= op;
                    sz_r            <= sz_enc;
                    fctl_r          <= flag_ctl;
                    two_op_imul_r   <= (imm15 == 15'd1);
                    sh_is_shxd_r    <= (op == OP_SHLD || op == OP_SHRD);
                    sh_shxd_right_r <= (op == OP_SHRD);
                    sh_sop_r        <= (op == OP_SHL) ? 3'd4 :
                                       (op == OP_SHR) ? 3'd5 :
                                       (op == OP_SAR) ? 3'd7 : mar_reg;
                    a_r             <= src_a;
                    b_r             <= src_b;
                    c_r             <= t1_in;
                    efl_r           <= eflags_in;
                    if (op == OP_DIV || op == OP_IDIV) begin
                        div_signed <= (op == OP_IDIV);
                    end else if (op == OP_CMPXCHG_STEP) begin
                        logic [31:0] cmask;
                        cmask = (sz_enc == 2'd0) ? 32'h0000_00FF : (sz_enc == 2'd1) ? 32'h0000_FFFF : 32'hFFFF_FFFF;
                        a_r   <= src_a & cmask;
                        b_r   <= src_b & cmask;
                        c_r   <= t1_in & cmask;
                    end
                end
            end
            S_MUL_W: ;
            S_CMPXCHG: begin
                logic eq_v, acc_msb, dst_msb, sf_v, cf_v, af_v, of_v, pf_v;
                eq_v    = (c_r == a_r);
                acc_msb = (sz_r == 2'd0) ? c_r[7] : (sz_r == 2'd1) ? c_r[15] : c_r[31];
                dst_msb = (sz_r == 2'd0) ? a_r[7] : (sz_r == 2'd1) ? a_r[15] : a_r[31];
                sf_v    = (sz_r == 2'd0) ? div_alu_res[7]  : (sz_r == 2'd1) ? div_alu_res[15] : div_alu_res[31];
                cf_v    = (sz_r == 2'd0) ? div_alu_res[8]  : (sz_r == 2'd1) ? div_alu_res[16] : div_alu_res[32];
                af_v    = ((c_r ^ a_r ^ div_alu_res[31:0]) & 32'h10) != 32'd0;
                of_v    = (acc_msb ^ dst_msb) && (acc_msb ^ sf_v);
                pf_v    = odd_par8_n(div_alu_res[7:0]);
                if (eq_v) a_r <= b_r;
                efl_r   <= (efl_r & ~32'h0000_08D5) |
                           (cf_v ? 32'h001 : 32'd0) | (pf_v ? 32'h004 : 32'd0) |
                           (af_v ? 32'h010 : 32'd0) | (eq_v ? 32'h040 : 32'd0) |
                           (sf_v ? 32'h080 : 32'd0) | (of_v ? 32'h800 : 32'd0);
            end
            S_BSF: begin
                logic [31:0] ua, bs_in;
                logic [4:0]  bpos;
                logic        is_bsr_v;
                is_bsr_v = (op_r == OP_BSR);
                ua       = a_r & wmask32_w;
                for (int k = 0; k < 32; k++)
                    bs_in[k] = is_bsr_v ? ua[31 - k] : ua[k];
                bpos = 5'd0;
                for (int k = 31; k >= 0; k--)
                    if (bs_in[k]) bpos = k[4:0];
                if (ua == 32'd0) begin
                    a_r <= 32'd0;
                    efl_r[EFL_BIT_ZF] <= 1'b1;
                end else begin
                    a_r <= is_bsr_v ? {27'd0, 5'd31 - bpos} : {27'd0, bpos};
                    efl_r[EFL_BIT_ZF] <= 1'b0;
                end
            end
            S_DIV_INIT: begin
                logic neg_dvd, neg_dvs;
                if (sz_r == 2'd0) begin
                    neg_dvd       = div_signed && a_r[15];
                    neg_dvs       = div_signed && b_r[7];
                    a_r           <= {24'd0, a_r[7:0]};
                    b_r           <= {24'd0, a_r[15:8]};
                    c_r           <= {24'd0, b_r[7:0]};
                    div_rem_steps <= 6'd8;
                end else if (sz_r == 2'd1) begin
                    neg_dvd       = div_signed && b_r[15];
                    neg_dvs       = div_signed && c_r[15];
                    a_r           <= {16'd0, a_r[15:0]};
                    b_r           <= {16'd0, b_r[15:0]};
                    c_r           <= {16'd0, c_r[15:0]};
                    div_rem_steps <= 6'd16;
                end else begin
                    neg_dvd       = div_signed && b_r[31];
                    neg_dvs       = div_signed && c_r[31];
                    div_rem_steps <= 6'd32;
                end
                div_neg_q     <= neg_dvd ^ neg_dvs;
                div_neg_r     <= neg_dvd;
                div_neg_dvs_r <= neg_dvs;
                div_r_nonneg  <= 1'b1;
            end
            S_DIV_ABS_A: begin
                a_r         <= div_alu_res[31:0] & wmask32_w;
                div_lo_nz_r <= (a_r != 32'd0);
            end
            S_DIV_ABS_B: b_r <= div_alu_res[31:0] & wmask32_w;
            S_DIV_ABS_C: c_r <= div_alu_res[31:0] & wmask32_w;
            S_DIV_NORM: begin
                // Non-restoring 1-bit divider (saves ~230 ALUTs vs 3-subtractor radix-4)
                // Compact 2-way 16b/8b leading-zero skip (replaces 11-way 33:1 mux on a_r -> -180 ALMs!)
                if (!((c_r == 32'd0) || !div_alu_res[35]) && (b_r == 32'd0)) begin
                    if (sz_r == 2'd2) begin
                        if (a_r[31:16] == 16'd0)      begin a_r <= {a_r[15:0], 16'd0}; div_rem_steps <= 6'd16; end
                        else if (a_r[31:24] == 8'd0)  begin a_r <= {a_r[23:0],  8'd0}; div_rem_steps <= 6'd24; end
                    end else if (sz_r == 2'd1) begin
                        if (a_r[15:8] == 8'd0)        begin a_r <= {16'd0, a_r[7:0], 8'd0}; div_rem_steps <= 6'd8; end
                    end
                end
            end
            S_SHIFT_A: begin
                logic [4:0] cnt;
                cnt           = sh_is_shxd_r ? c_r[4:0] : b_r[4:0];
                a_r           <= a_r & wmask32_w;
                b_r           <= b_r & wmask32_w;
                sh_cnt_r      <= cnt;
                sh_orig1_r    <= (cnt == 5'd1);
                sh_orig_nz_r  <= (cnt != 5'd0);
                sh_cf_r       <= efl_r[EFL_BIT_CF];
                sh_orig_msb_r <= (sz_r == 2'd0) ? a_r[7] : (sz_r == 2'd1) ? a_r[15] : a_r[31];
            end
            S_SHIFT_RUN: begin
                logic        is_right, msb_a, lsb_a, in_bit;
                logic [31:0] a_next, b_next;
                msb_a    = (sz_r == 2'd0) ? a_r[7] : (sz_r == 2'd1) ? a_r[15] : a_r[31];
                lsb_a    = a_r[0];
                is_right = sh_is_shxd_r ? sh_shxd_right_r : sh_sop_r[0];
                b_next   = b_r;
                if (sh_is_shxd_r) begin
                    in_bit = is_right ? b_r[0] : ((sz_r == 2'd1) ? b_r[15] : b_r[31]);
                    b_next = is_right
                           ? ((sz_r == 2'd1) ? {16'd0, b_r[0], b_r[15:1]} : {1'b0, b_r[31:1]})
                           : ((sz_r == 2'd1) ? {16'd0, b_r[14:0], b_r[15]} : {b_r[30:0], 1'b0});
                end else begin
                    case (sh_sop_r[2:1])
                        2'd0:    in_bit = is_right ? lsb_a : msb_a;
                        2'd1:    in_bit = sh_cf_r;
                        2'd2:    in_bit = 1'b0;
                        default: in_bit = is_right ? msb_a : 1'b0;
                    endcase
                end
                if (!is_right) begin
                    a_next = {a_r[30:0], in_bit} & wmask32_w;
                end else begin
                    a_next = (sz_r == 2'd0) ? {24'd0, in_bit, a_r[7:1]}  :
                             (sz_r == 2'd1) ? {16'd0, in_bit, a_r[15:1]} :
                                              {in_bit, a_r[31:1]};
                end
                a_r     <= a_next;
                b_r     <= b_next;
                sh_cf_r <= is_right ? lsb_a : msb_a;
                if (sh_cnt_r != 5'd1) sh_cnt_r <= sh_cnt_r - 5'd1;
            end
            S_SHIFT_B: efl_r <= sh_efl_comb;
            S_DIV_RUN: begin
                a_r          <= div_q_next;
                b_r          <= div_r_next;
                div_r_nonneg <= div_rn_next;
                if (div_rem_steps == 6'd1) begin
                    if (!div_signed) efl_r <= div_step_efl;
                end else begin
                    div_rem_steps <= div_rem_steps - 6'd1;
                end
            end
            S_DIV_END: begin
                logic [31:0] ur;
                logic        uq_msb, uq_low_nz, ovf;
                ur        = (div_r_nonneg ? b_r : div_r_next) & wmask32_w;
                uq_msb    = (sz_r == 2'd0) ? a_r[7] : (sz_r == 2'd1) ? a_r[15] : a_r[31];
                uq_low_nz = (sz_r == 2'd0) ? (a_r[6:0]  != 7'd0)  :
                            (sz_r == 2'd1) ? (a_r[14:0] != 15'd0) : (a_r[30:0] != 31'd0);
                ovf       = div_signed && (div_neg_q ? (uq_msb && uq_low_nz) : uq_msb);
                b_r       <= ur;
                if (!ovf && !(div_signed && div_neg_q) && !(div_signed && div_neg_r)) begin
                    if (div_signed) efl_r <= efl_r & ~32'h0000_0001;
                    if (sz_r == 2'd0) a_r <= {16'd0, ur[7:0], a_r[7:0]};
                end
            end
            S_DIV_NEG_Q: begin
                logic [31:0] sq;
                sq = div_alu_res[31:0] & wmask32_w;
                if (div_neg_r) begin
                    a_r <= sq;
                end else begin
                    efl_r <= efl_r & ~32'h0000_0001;
                    if (sz_r == 2'd0) a_r <= {16'd0, b_r[7:0], sq[7:0]};
                    else              a_r <= sq;
                end
            end
            S_DIV_NEG_R: begin
                logic [31:0] sr;
                sr    = div_alu_res[31:0] & wmask32_w;
                efl_r <= efl_r & ~32'h0000_0001;
                if (sz_r == 2'd0) a_r <= {16'd0, sr[7:0], a_r[7:0]};
                else              b_r <= sr;
            end
            default: ;
        endcase
    end

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            state       <= S_IDLE;
            done_r      <= 1'b0;
            div_fault_r <= 1'b0;
            t0_we_r     <= 1'b0;
            eflags_we_r <= 1'b0;
        end else begin
            done_r      <= 1'b0;
            div_fault_r <= 1'b0;
            t0_we_r     <= 1'b0;
            eflags_we_r <= 1'b0;

            case (state)
                S_IDLE: begin
                    if (start) begin
                        if (op == OP_MUL || op == OP_IMUL)      state <= S_MUL_W;
                        else if (op == OP_DIV || op == OP_IDIV) state <= S_DIV_INIT;
                        else if (op == OP_BSF || op == OP_BSR)  state <= S_BSF;
                        else if (op == OP_CMPXCHG_STEP)         state <= S_CMPXCHG;
                        else                                    state <= S_SHIFT_A;
                    end
                end

                S_CMPXCHG, S_BSF: begin
                    eflags_we_r <= 1'b1;
                    done_r      <= 1'b1;
                    state       <= S_IDLE;
                end

                S_DIV_INIT: begin
                    logic ctl_neg_dvd, ctl_neg_dvs;
                    ctl_neg_dvd = div_signed && ((sz_r == 2'd0) ? a_r[15] : (sz_r == 2'd1) ? b_r[15] : b_r[31]);
                    ctl_neg_dvs = div_signed && ((sz_r == 2'd0) ? b_r[7]  : (sz_r == 2'd1) ? c_r[15] : c_r[31]);
                    if (ctl_neg_dvd)      state <= S_DIV_ABS_A;
                    else if (ctl_neg_dvs) state <= S_DIV_ABS_C;
                    else                  state <= S_DIV_NORM;
                end

                S_DIV_ABS_A: state <= S_DIV_ABS_B;
                S_DIV_ABS_B: state <= div_neg_dvs_r ? S_DIV_ABS_C : S_DIV_NORM;
                S_DIV_ABS_C: state <= S_DIV_NORM;

                S_DIV_NORM: begin
                    if ((c_r == 32'd0) || !div_alu_res[35]) begin
                        done_r      <= 1'b1;
                        div_fault_r <= 1'b1;
                        state       <= S_IDLE;
                    end else begin
                        state <= S_DIV_RUN;
                    end
                end

                S_SHIFT_A: begin
                    logic [4:0] ctl_cnt;
                    ctl_cnt = sh_is_shxd_r ? c_r[4:0] : b_r[4:0];
                    state   <= (ctl_cnt == 5'd0) ? S_SHIFT_B : S_SHIFT_RUN;
                end

                S_SHIFT_RUN: begin
                    if (sh_cnt_r == 5'd1) state <= S_SHIFT_B;
                end

                S_SHIFT_B: begin
                    eflags_we_r <= sh_efl_we_comb;
                    done_r      <= 1'b1;
                    state       <= S_IDLE;
                end

                S_MUL_W: begin
                    if (mul_done) begin
                        state <= S_IDLE;
                    end
                end

                S_DIV_RUN: begin
                    if (div_rem_steps == 6'd1)
                        state <= S_DIV_END;
                end

                S_DIV_END: begin
                    logic ctl_uq_msb, ctl_uq_low_nz, ctl_ovf;
                    ctl_uq_msb    = (sz_r == 2'd0) ? a_r[7] : (sz_r == 2'd1) ? a_r[15] : a_r[31];
                    ctl_uq_low_nz = (sz_r == 2'd0) ? (a_r[6:0]  != 7'd0)  :
                                    (sz_r == 2'd1) ? (a_r[14:0] != 15'd0) : (a_r[30:0] != 31'd0);
                    ctl_ovf       = div_signed && (div_neg_q ? (ctl_uq_msb && ctl_uq_low_nz) : ctl_uq_msb);
                    if (ctl_ovf) begin
                        div_fault_r <= 1'b1;
                        done_r      <= 1'b1;
                        state       <= S_IDLE;
                    end else if (div_signed && div_neg_q) begin
                        state <= S_DIV_NEG_Q;
                    end else if (div_signed && div_neg_r) begin
                        state <= S_DIV_NEG_R;
                    end else begin
                        eflags_we_r <= 1'b1;
                        if (sz_r != 2'd0) t0_we_r <= 1'b1;
                        done_r <= 1'b1;
                        state  <= S_IDLE;
                    end
                end

                S_DIV_NEG_Q: begin
                    if (div_neg_r) begin
                        state <= S_DIV_NEG_R;
                    end else begin
                        eflags_we_r <= 1'b1;
                        if (sz_r != 2'd0) t0_we_r <= 1'b1;
                        done_r <= 1'b1;
                        state  <= S_IDLE;
                    end
                end

                S_DIV_NEG_R: begin
                    eflags_we_r <= 1'b1;
                    if (sz_r != 2'd0) t0_we_r <= 1'b1;
                    done_r <= 1'b1;
                    state  <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
