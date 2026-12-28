//
// z486x Prefetch Queue (32B) + 512-Entry M10K BTB + 4-Entry RSB + 4KB M10K Loop Cache
// Zero MLABs (10 M10Ks: 8 data + 2 epoch/tag), 1-cycle 2-bank redirect refill, 0-cycle seq loop refill.
//
`include "z486_platform.svh"
`include "z486_types.svh"

module z486_btb_pf (
    input  logic         clk,
    input  logic         reset_n,

    // Segment & coherence context
    input  logic [31:0]  cs_base,
    input  logic [31:0]  cs_limit,
    input  logic         cs_changed,          // 1-cycle pulse when CS base/limit changed in z486
    input  logic         pf_hold,             // Hold new icache launches while CS/PM transition is in flight

    // EX authoritative flush (mispredict, far branch, exception, interrupt, SMC)
    input  logic         ex_flush_valid,
    input  logic [31:0]  ex_flush_eip,
    input  logic         ex_flush_wait_drain, // Hold fetch until store queue drains on SMC
    input  logic         ex_flush_rsb_keep,   // Preserve/restore RSB pointers on non-CALL/RET branch mispredict
    input  logic [1:0]   ex_flush_rsb_sp,
    input  logic [2:0]   ex_flush_rsb_cnt,
    input  logic         stores_drained,

    // EX branch resolution -> BTB & GShare PHT update
    input  logic         ex_br_valid,
    input  logic [31:0]  ex_br_eip,
    input  logic         ex_br_taken,
    input  logic         ex_br_is_ind,
    input  logic         ex_br_is_cond,
    input  logic [31:0]  ex_br_tgt,
    input  logic [1:0]   ex_br_old_ctr,
    input  logic [11:0]  ex_br_pht_idx,

    // D1 speculative branch redirect + RSB push/pop + GHR update
    input  logic         d1_consume_valid,
    input  logic [3:0]   d1_consume_len,      // 1..15 bytes consumed from ibuf
    input  logic         d1_redirect_valid,   // D1 predicted taken branch (JMP/CALL/RET/Jcc)
    input  logic [31:0]  d1_redirect_eip,
    input  logic [11:0]  d1_redirect_lane12,
    input  logic         d1_back_ok,
    input  logic [4:0]   d1_back_dist5,
    input  logic         d1_fwd_ok,
    input  logic [4:0]   d1_fwd_dist5,
    input  logic         d1_cond_br_valid,
    input  logic         d1_cond_br_taken,
    input  logic         d1_rsb_push,
    input  logic [31:0]  d1_rsb_push_eip,
    input  logic         d1_rsb_pop,
    input  logic         d1_no_acc_pfx,

    // Self-modifying code snoop from EX commits + fast pure-FF page guard for D2 chaining
    input  logic         smc_wr_valid,
    input  logic [31:0]  smc_wr_lin,
    input  logic         ic_loop_inv,         // Invalidate loop buffer (DMA snoop / TLB flush / INVLPG)
    output logic         smc_hit_out,
    input  logic         ex_store_blk_valid,
    input  logic [25:0]  ex_store_blk_in,
    output logic         smc_chain_guard_out,

    // Output 12-byte window + precomputed prefix flags to D1
    output logic [5:0]   ibuf_count,          // 0..32 valid entries in queue
    output logic [31:0]  d1_eip_out,          // Architectural EIP of ibuf_bytes[0]
    output logic [7:0]   ibuf_bytes [0:11],
    output logic         ibuf_b0_is_pfx,      // Registered predecode of is_pfx(ibuf_bytes[0])
    output logic         ibuf_b1_is_pfx,      // Registered predecode of is_pfx(ibuf_bytes[1])
    output logic         ibuf_b0_is_rel8,     // Registered predecode of is_rel8(ibuf_bytes[0])
    output logic         ibuf_b1_is_rel8,     // Registered predecode of is_rel8(ibuf_bytes[1])
    output logic         ibuf_b0_is_0f,       // Registered predecode of (ibuf_bytes[0] == 8'h0F)
    output logic         ibuf_b0_is_66,       // Registered predecode of (ibuf_bytes[0] == 8'h66)
    output logic         ibuf_b0_is_67,       // Registered predecode of (ibuf_bytes[0] == 8'h67)
    output logic         ibuf_b0_mrm0,        // Fill-time predecoded 1B has_modrm
    output logic [2:0]   ibuf_b0_imm0,        // Fill-time predecoded 1B imm class (0..7)
    output logic [2:0]   ibuf_b0_p1,          // Fill-time predecoded 0F {mrm1, ik4, ik1}
    output logic         ibuf_b1_mrm0,
    output logic [2:0]   ibuf_b1_imm0,
    output logic [2:0]   ibuf_b1_p1,
    output logic         ibuf_fault_valid,    // 1 if tail byte [ibuf_count-1] is a fetch fault marker
    output logic [1:0]   ibuf_fault_kind,     // 1=#GP(0) CS limit, 2=#PF
    output logic [31:0]  ibuf_pf_lin,
    output logic [2:0]   ibuf_pf_code,

    // BTB, GShare PHT & RSB prediction outputs aligned with d1_eip_out
    output logic         btb_hit_out,
    output logic         btb_take_out,
    output logic [1:0]   btb_ctr_out,
    output logic [11:0]  btb_pht_idx_out,
    output logic         btb_ind_valid_out,
    output logic [31:0]  btb_ind_tgt_out,
    output logic         rsb_valid_out,
    output logic [31:0]  rsb_tgt_out,
    output logic [1:0]   rsb_sp_out,
    output logic [2:0]   rsb_cnt_out,

    // Instruction cache / MMU line fetch interface
    output logic         pf_ic_req,
    output logic [31:0]  pf_ic_lin,
    input  logic         pf_ic_accepted,
    input  logic         pf_ic_done,
    input  logic         pf_ic_pfault,
    input  logic [2:0]   pf_ic_pfcode,
    input  logic [127:0] pf_ic_line
);

    // -------------------------------------------------------------------------
    // 512-Entry Synchronous M10K BTB (zero FF valid/ctr arrays; 9-bit init sweep)
    // Entry [41:0] = {valid(1), ind_v(1), tag[5:0], ctr[1:0], tgt[31:0]}
    // -------------------------------------------------------------------------
    `Z486_BLOCK_RAM_NO_RW_CHECK reg [41:0] btb_mem [0:511];
    logic [41:0] btb_q;
    logic [8:0]  btb_rd_idx;

    logic        btb_init_done;
    logic [8:0]  btb_init_idx;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            btb_init_done <= 1'b0;
            btb_init_idx  <= 9'd0;
        end else if (!btb_init_done) begin
            btb_init_idx <= btb_init_idx + 9'd1;
            if (btb_init_idx == 9'h1FF) btb_init_done <= 1'b1;
        end
    end

    wire [8:0] ex_btb_idx = ex_br_eip[8:0];
    wire [5:0] ex_btb_tag = ex_br_eip[14:9] ^ ex_br_eip[20:15];
    wire [1:0] ex_new_ctr = ex_br_taken
                          ? ((ex_br_old_ctr == 2'd3) ? 2'd3 : (ex_br_old_ctr + 2'd1))
                          : ((ex_br_old_ctr == 2'd0) ? 2'd0 : (ex_br_old_ctr - 2'd1));

    wire        btb_we    = !btb_init_done || ex_br_valid;
    wire [8:0]  btb_waddr = !btb_init_done ? btb_init_idx : ex_btb_idx;
    wire [41:0] btb_wdata = !btb_init_done ? 42'd0
                                           : {1'b1, ex_br_is_ind, ex_btb_tag, ex_new_ctr, ex_br_tgt};

    // -------------------------------------------------------------------------
    // 4K x 2-bit Synchronous M10K GShare PHT (+1 M10K; 12-bit spec/arch GHR)
    // -------------------------------------------------------------------------
    `Z486_BLOCK_RAM_NO_RW_CHECK reg [1:0] pht_mem [0:4095];
    initial begin
        for (int i = 0; i < 4096; i++) pht_mem[i] = 2'b01;
    end
    logic [11:0] spec_ghr, arch_ghr;
    logic [1:0]  pht_q;
    logic [11:0] pht_idx_q;
    logic [11:0] pht_rd_idx;

    // -------------------------------------------------------------------------
    // 4-Entry Return Stack Buffer (RSB) + Registered rsb_top_r
    // -------------------------------------------------------------------------
    logic [31:0] rsb_stk [0:3];
    logic [1:0]  rsb_sp;
    logic [2:0]  rsb_cnt;
    logic        rsb_push_q;
    logic [31:0] rsb_push_eip_q;
    logic [31:0] rsb_top_r;

    wire [1:0] rsb_top_idx = rsb_sp - 2'd1;
    wire [1:0] rsb_eff_sp  = rsb_push_q ? (rsb_sp + 2'd1) : rsb_sp;
    wire [2:0] rsb_eff_cnt = rsb_push_q ? ((rsb_cnt < 3'd4) ? (rsb_cnt + 3'd1) : 3'd4) : rsb_cnt;
    assign rsb_valid_out = rsb_push_q || (rsb_cnt != 3'd0);
    assign rsb_tgt_out   = rsb_top_r;
    assign rsb_sp_out    = rsb_eff_sp;
    assign rsb_cnt_out   = rsb_eff_cnt;

    // -------------------------------------------------------------------------
    // Predecode Helpers for 12-Byte Window Head
    // -------------------------------------------------------------------------
    function automatic logic is_pfx_or_0f(input logic [7:0] b);
        begin
            case (b)
                8'h0F, 8'h26, 8'h2E, 8'h36, 8'h3E, 8'h64, 8'h65,
                8'h66, 8'h67, 8'hF0, 8'hF2, 8'hF3: is_pfx_or_0f = 1'b1;
                default:                           is_pfx_or_0f = 1'b0;
            endcase
        end
    endfunction

    function automatic logic is_mrm0_fn(input logic [7:0] b);
        begin
            is_mrm0_fn = ((b[7:6] == 2'b00) && !b[2]) ||
                         (b == 8'h62) || (b == 8'h63) || (b == 8'h69) || (b == 8'h6B) ||
                         (b[7:4] == 4'h8) ||
                         (b == 8'hC0) || (b == 8'hC1) || (b[7:2] == 6'b1100_01) ||
                         (b[7:2] == 6'b1101_00) || (b[7:3] == 5'b1101_1) ||
                         (b[7:1] == 7'b1111_011) || (b[7:1] == 7'b1111_111);
        end
    endfunction

    function automatic logic [2:0] imm0_class_fn(input logic [7:0] b);
        begin
            if (b[7:1] == 7'b1111_011)           imm0_class_fn = 3'd7; // F6/F7
            else if (b == 8'h9A || b == 8'hEA)   imm0_class_fn = 3'd6; // far
            else if (b[7:2] == 6'b1010_00)       imm0_class_fn = 3'd5; // asz (moffs)
            else if (((b[7:6] == 2'b00) && (b[2:0] == 3'd5)) ||
                     (b[7:3] == 5'b1011_1) ||
                     (b == 8'h68) || (b == 8'h69) || (b == 8'h81) || (b == 8'hA9) ||
                     (b == 8'hC7) || (b == 8'hE8) || (b == 8'hE9))
                                                 imm0_class_fn = 3'd4; // osz
            else if (b == 8'hC8)                 imm0_class_fn = 3'd3; // ENTER (3B)
            else if (b == 8'hC2 || b == 8'hCA)   imm0_class_fn = 3'd2; // RET imm16 (2B)
            else if (((b[7:6] == 2'b00) && (b[2:0] == 3'd4)) ||
                     (b[7:4] == 4'h7) || (b[7:3] == 5'b1011_0) || (b[7:3] == 5'b1110_0) ||
                     (b == 8'h6A) || (b == 8'h6B) || (b == 8'h80) || (b == 8'h82) || (b == 8'h83) ||
                     (b == 8'hA8) || (b == 8'hC0) || (b == 8'hC1) || (b == 8'hC6) || (b == 8'hCD) ||
                     (b == 8'hD4) || (b == 8'hD5) || (b == 8'hEB))
                                                 imm0_class_fn = 3'd1; // 1B
            else                                 imm0_class_fn = 3'd0; // 0B
        end
    endfunction

    function automatic logic [2:0] p1_predec_fn(input logic [7:0] b);
        logic mrm, ik4, ik1;
        begin
            mrm = (b[7:2] == 6'b0000_00) ||
                  ((b[7:4] == 4'h2) && (b[3:0] <= 4'd4 || b[3:0] == 4'd6)) ||
                  (b[7:4] == 4'h9) ||
                  (b == 8'hA3) || (b == 8'hA4) || (b == 8'hA5) ||
                  (b == 8'hAB) || (b == 8'hAC) || (b == 8'hAD) || (b == 8'hAF) ||
                  (b[7:3] == 5'b1011_0) ||
                  ((b[7:4] == 4'hB) && (b[3:0] >= 4'hA)) ||
                  (b[7:1] == 7'b1100_000);
            ik4 = (b[7:4] == 4'h8);
            ik1 = (b == 8'hA4) || (b == 8'hAC) || (b == 8'hBA);
            p1_predec_fn = {mrm, ik4, ik1};
        end
    endfunction

    function automatic logic is_rel8_fn(input logic [7:0] b);
        begin
            is_rel8_fn = (b == 8'hEB) || (b[7:4] == 4'h7) || (b[7:2] == 6'b1110_00);
        end
    endfunction

    function automatic logic [8:0] predec_byte9_fn(input logic [7:0] bb);
        begin
            predec_byte9_fn = {
                is_rel8_fn(bb),
                is_pfx_or_0f(bb),
                is_mrm0_fn(bb),
                imm0_class_fn(bb),
                p1_predec_fn(bb)
            };
        end
    endfunction
    function automatic logic [11:0] predec_byte_full_fn(input logic [7:0] bb);
        begin
            predec_byte_full_fn = {
                (bb == 8'h67),
                (bb == 8'h66),
                (bb == 8'h0F),
                predec_byte9_fn(bb)
            };
        end
    endfunction

    // -------------------------------------------------------------------------
    // 4KB (256-Bank = 128 Even + 128 Odd) Synchronous M10K Loop Buffer (ZERO MLABs!)
    // - line_buf_e/o: 128 x 128b data M10Ks (8 M10Ks total; written ONLY on L1I fills!)
    // - line_tag_e/o: 128 x 16b {epoch[7:0], tag[7:0]} M10Ks (2 M10Ks total; 1MB region via code_hi12_r)
    // -------------------------------------------------------------------------
    (* altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) logic [11:0] q_win_pre0_q;
    (* altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) logic [8:0]  q_win_pre1_q;
    (* altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) logic [7:0]  q_win [0:11];

    `Z486_BLOCK_RAM_NO_RW_CHECK reg [127:0] line_buf_e [0:127];
    `Z486_BLOCK_RAM_NO_RW_CHECK reg [127:0] line_buf_o [0:127];
    `Z486_BLOCK_RAM_NO_RW_CHECK reg  [15:0] line_tag_e [0:127];
    `Z486_BLOCK_RAM_NO_RW_CHECK reg  [15:0] line_tag_o [0:127];
    logic [127:0] lb_even_q, lb_odd_q;
    logic  [15:0] lt_even_q, lt_odd_q;

    logic [11:0]  code_hi12_r;
    logic  [7:0]  code_lo_p8_r, code_hi_p8_r;
    logic         code_box_v_r;
    logic  [7:0]  lbuf_epoch_r;
    logic         lbuf_clr_active_r;
    logic  [6:0]  lbuf_clr_idx_r;
    logic         lb_data_e_haz_r, lb_data_o_haz_r;
    logic         lb_tag_e_haz_r,  lb_tag_o_haz_r;
    logic  [6:0]  lb_data_widx_r,  lb_tag_e_widx_r, lb_tag_o_widx_r;

    (* maxfan = 64, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) logic [11:0] rd_ptr;
    logic         q_win_stale_r;
    wire d1_cons_f      = d1_consume_valid;
    (* keep *) wire d1_cons_win_lo = d1_consume_valid;
    (* keep *) wire d1_cons_win_hi = d1_consume_valid;
    wire d1_cons_stale  = d1_consume_valid;
    wire d1_cons_eip    = d1_consume_valid;
    wire d1_cons_btb    = d1_consume_valid;
    (* keep, maxfan = 16 *) wire d1_redir_f = d1_redirect_valid;
    wire d1_redir_eip   = d1_redirect_valid;
    wire d1_redir_btb   = d1_redirect_valid;
    (* altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) logic [5:0]  q_cnt;
    (* preserve, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) logic q_cnt_zero_r;
    (* altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) logic [31:0] pf_eip;
    (* altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) logic [31:0] pf_lin_r;
    logic        pf_cs_stale_r;
    (* preserve *) logic [31:0] cs_base_pf_r;
    wire         cs_base_diff_w = (cs_base != cs_base_pf_r);
    (* altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) logic        pf_lim_exceeded_r;
    wire         pf_cs_stale_w = pf_cs_stale_r || cs_changed || cs_base_diff_w;
    (* preserve, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) logic [31:0] d1_eip;
    logic        fault_stopped;
    logic [1:0]  fault_kind_r;
    logic        wait_smc_drain;

    (* maxfan = 8 *) logic req_inflight;
    logic        req_mmu_owned;
    (* maxfan = 8 *) logic req_discard;
    logic [31:0] req_eip_lat;
    logic [31:0] req_lin_lat;
    logic [27:0] d1_blk16_0_r;
    logic [23:0] prev_cs_base_hi_r;
    logic        d1_lin_stale_r;
    logic [31:0] pf_fault_lin_r;
    logic [2:0]  pf_fault_code_r;

    assign ibuf_count       = q_win_stale_r ? 6'd0 : q_cnt;
    assign d1_eip_out       = d1_eip;
    assign ibuf_fault_valid = fault_stopped;
    assign ibuf_fault_kind  = fault_kind_r;
    assign ibuf_pf_lin      = pf_fault_lin_r;
    assign ibuf_pf_code     = pf_fault_code_r;

    always_comb begin
        for (int k = 0; k < 12; k++)
            ibuf_bytes[k] = q_win[k];
    end
    assign ibuf_b0_is_pfx  = q_win_pre0_q[7];
    assign ibuf_b0_mrm0    = q_win_pre0_q[6];
    assign ibuf_b0_imm0    = q_win_pre0_q[5:3];
    assign ibuf_b0_p1      = q_win_pre0_q[2:0];
    assign ibuf_b0_is_rel8 = q_win_pre0_q[8];
    assign ibuf_b1_is_pfx  = q_win_pre1_q[7];
    assign ibuf_b1_mrm0    = q_win_pre1_q[6];
    assign ibuf_b1_imm0    = q_win_pre1_q[5:3];
    assign ibuf_b1_p1      = q_win_pre1_q[2:0];
    assign ibuf_b1_is_rel8 = q_win_pre1_q[8];
    assign ibuf_b0_is_0f   = q_win_pre0_q[9];
    assign ibuf_b0_is_66   = q_win_pre0_q[10];
    assign ibuf_b0_is_67   = q_win_pre0_q[11];

    // Carry-select next D1 EIP + dedicated 9-bit BTB / 12-bit PHT index adder
    wire [27:0] d1_eip_hi_inc = d1_eip[31:4] + 28'd1;
    wire [4:0]  d1_eip_lo_sum = {1'b0, d1_eip[3:0]} + {1'b0, d1_consume_len};
    (* maxfan = 12 *) wire d1_eip_lo_carry = d1_eip_lo_sum[4];
    wire [31:0] d1_seq_eip    = {d1_eip_lo_carry ? d1_eip_hi_inc : d1_eip[31:4], d1_eip_lo_sum[3:0]};
    wire [11:0] d1_seq_btb12  = d1_eip[11:0] + {8'd0, d1_consume_len};
    wire        d1_redir_nofl_w  = !ex_flush_valid && d1_redir_btb;
    wire        d1_cons_nofl_w   = !ex_flush_valid && d1_cons_btb;
    wire [11:0] arch_ghr_next    = (ex_br_valid && ex_br_is_cond) ? {arch_ghr[10:0], ex_br_taken} : arch_ghr;
    (* keep *) wire [8:0]  btb_idle_fl_k = ex_flush_valid ? ex_flush_eip[8:0] : d1_eip[8:0];
    (* keep *) wire [11:0] pht_idle_fl_k = ex_flush_valid ? (ex_flush_eip[11:0] ^ arch_ghr_next) : (d1_eip[11:0] ^ spec_ghr);
    assign btb_rd_idx            = d1_redir_nofl_w ? d1_redirect_eip[8:0] :
                                   d1_cons_nofl_w  ? d1_seq_btb12[8:0]    : btb_idle_fl_k;
    assign pht_rd_idx            = d1_redir_nofl_w ? (d1_redirect_eip[11:0] ^ spec_ghr) :
                                   d1_cons_nofl_w  ? (d1_seq_btb12 ^ spec_ghr)          : pht_idle_fl_k;

    always_ff @(posedge clk) begin
        if (btb_we) btb_mem[btb_waddr] <= btb_wdata;
        btb_q <= btb_mem[btb_rd_idx];
        if (ex_br_valid && ex_br_is_cond) pht_mem[ex_br_pht_idx] <= ex_new_ctr;
        pht_q     <= pht_mem[pht_rd_idx];
        pht_idx_q <= pht_rd_idx;
    end

    wire [5:0] d1_btb_tag    = d1_eip[14:9] ^ d1_eip[20:15];
    wire       btb_tag_match = btb_init_done && btb_q[41] && (btb_q[39:34] == d1_btb_tag);
    assign btb_hit_out       = btb_tag_match;
    assign btb_take_out      = btb_tag_match && pht_q[1];
    assign btb_ctr_out       = pht_q;
    assign btb_pht_idx_out   = pht_idx_q;
    assign btb_ind_valid_out = btb_tag_match && btb_q[40];
    assign btb_ind_tgt_out   = btb_q[31:0];

    // Exact 16B-line SMC snoop + code-page bounding box [code_lo_p8_r..code_hi_p8_r] (0% false data/stack evictions in PM!)
    wire [31:0] d1_lin_sum_w   = cs_base_pf_r + d1_eip;
    wire [27:0] d1_blk16_now   = d1_lin_sum_w[31:4];
    wire [27:0] smc_chk0_w     = smc_wr_lin[31:4];
    wire [27:0] smc_chk1_w     = smc_wr_lin[31:4] + 28'd1;
    wire [7:0]  smc_b0_w       = smc_chk0_w[7:0];
    wire [7:0]  smc_b1_w       = smc_chk1_w[7:0];
    wire [6:0]  smc_even_idx_w = smc_b0_w[0] ? smc_b1_w[7:1] : smc_b0_w[7:1];
    wire [6:0]  smc_odd_idx_w  = smc_b0_w[7:1];
    wire        smc_in_box0_c  = code_box_v_r && (smc_chk0_w[27:16] == code_hi12_r) &&
                                 (smc_chk0_w[15:8] >= code_lo_p8_r) && (smc_chk0_w[15:8] <= code_hi_p8_r);
    wire        smc_in_box1_c  = code_box_v_r && (smc_chk1_w[27:16] == code_hi12_r) &&
                                 (smc_chk1_w[15:8] >= code_lo_p8_r) && (smc_chk1_w[15:8] <= code_hi_p8_r);
    wire        smc_inv_e_c    = smc_wr_valid && (smc_b0_w[0] ? smc_in_box1_c : smc_in_box0_c);
    wire        smc_inv_o_c    = smc_wr_valid && (smc_b0_w[0] ? smc_in_box0_c : smc_in_box1_c);
    wire        smc_in_box_any = smc_wr_valid && (smc_in_box0_c || smc_in_box1_c);
    wire [27:0] smc_diff_w     = smc_chk0_w - d1_blk16_0_r;
    wire        smc_in_range_c = ((smc_diff_w[27:2] == 26'd0) && !q_cnt_zero_r) ||
                                 (smc_diff_w[27:2] == 26'h3FF_FFFF);
    wire        smc_win_hit    = (d1_lin_stale_r && (q_cnt != 6'd0)) || smc_in_range_c;
    wire        smc_hit_req    = req_inflight && ((smc_chk0_w == req_lin_lat[31:4]) ||
                                                  (smc_chk1_w == req_lin_lat[31:4]));
    wire        smc_hit_req_fill_c = smc_wr_valid &&
                                     ((smc_chk0_w == req_lin_lat[31:4]) ||
                                      (smc_chk1_w == req_lin_lat[31:4]));
    wire        smc_hit_pf_c   = (smc_chk0_w == pf_lin_r[31:4]) || (smc_chk1_w == pf_lin_r[31:4]);
    assign smc_hit_out        = smc_wr_valid && (smc_win_hit || smc_hit_req || (q_cnt_zero_r && smc_hit_pf_c));
    assign smc_chain_guard_out = 1'b0;

    // Pure-FF pf_lin_r & pf_lim_exceeded_r
    wire [31:0] pf_lin_now            = pf_lin_r;
    wire        cs_limit_exceeded_now = pf_lim_exceeded_r;
    wire        ic_loop_inv_now       = pf_hold || ic_loop_inv || (ex_flush_valid && ex_flush_wait_drain);
    wire        ic_fill_data_en       = req_inflight && pf_ic_done && !req_discard;
    wire        ic_fill_good_c        = ic_fill_data_en && !pf_ic_pfault;
    wire        raw_ic_ret            = ic_fill_good_c;

    wire [4:0]  next_avail_cnt  = 5'd16 - {1'b0, pf_lin_now[3:0]};
    wire [5:0]  next_avail2_cnt = {1'b0, next_avail_cnt} + 6'd16;
    wire [32:0] pf_rem_lim33    = {1'b0, cs_limit} - {1'b0, pf_eip};
    wire [31:0] next_rem_lim    = pf_rem_lim33[31:0];
    wire        cs_stale_lim_c  = pf_rem_lim33[32];
    wire        pf_nowrap_c     = (pf_eip[31:4] != 28'hFFF_FFFF);
    wire        pf_nowrap2_c    = (pf_eip[31:5] != 27'h7FF_FFFF);
    wire        next_lim_fits   = !cs_limit_exceeded_now &&
                                  ((next_rem_lim[31:4] != 28'd0) ||
                                   ({1'b0, next_avail_cnt} <= ({2'b00, next_rem_lim[3:0]} + 6'd1)));
    wire        next_lim_fits2  = !cs_limit_exceeded_now && pf_nowrap2_c &&
                                  ((next_rem_lim[31:5] != 27'd0) ||
                                   ({1'b0, next_avail2_cnt} <= ({2'b00, next_rem_lim[4:0]} + 7'd1)));
    logic [4:0] next_fill_push_cnt;
    logic       next_fill_hit_lim;
    always_comb begin
        if (cs_limit_exceeded_now) begin
            next_fill_push_cnt = 5'd1;
            next_fill_hit_lim  = 1'b1;
        end else if (next_lim_fits) begin
            next_fill_push_cnt = next_avail_cnt;
            next_fill_hit_lim  = 1'b0;
        end else begin
            next_fill_push_cnt = {1'b0, next_rem_lim[3:0]} + 5'd2;
            next_fill_hit_lim  = 1'b1;
        end
    end
    logic [4:0]  fill_push_cnt;
    logic        fill_hit_lim;

    // 4KB M10K Loop Cache Hit Check (1-cycle 2-bank hit on q_cnt==0; 0-cycle seq hit on q_cnt<=16!)
    wire        q_win_b0_hold_ic_c = d1_no_acc_pfx && !q_win_stale_r &&
                                     (((q_win[0] == 8'hC3) && !q_cnt_zero_r) ||
                                      (((q_win[0] == 8'hC2) || (q_win[0] == 8'hE8) ||
                                        (q_win[0] == 8'hE9) || (q_win[0] == 8'hEB)) && (q_cnt >= 6'd5)));
    wire        bank_free_c     = (q_cnt <= 6'd16);
    wire        direct_ic_ok    = !pf_hold && !pf_cs_stale_w && !fault_stopped && !wait_smc_drain && !req_inflight &&
                                  !q_win_b0_hold_ic_c && bank_free_c && !cs_limit_exceeded_now;
    wire        loop_ic_ok      = !pf_hold && !pf_cs_stale_w && !fault_stopped && !wait_smc_drain && (!req_inflight || req_discard) &&
                                  bank_free_c && !cs_limit_exceeded_now;

    wire [7:0]  rd_ptr_bank1_w  = rd_ptr[11:4] + 8'd1;
    wire [6:0]  rd_ptr_even_idx_w = rd_ptr[4] ? rd_ptr_bank1_w[7:1] : rd_ptr[11:5];
    wire [6:0]  rd_ptr_odd_idx_w  = rd_ptr[11:5];
    wire        lb_de_haz_w     = lb_data_e_haz_r && (lb_data_widx_r  == rd_ptr_even_idx_w);
    wire        lb_do_haz_w     = lb_data_o_haz_r && (lb_data_widx_r  == rd_ptr_odd_idx_w);
    wire        lb_te_haz_w     = lb_tag_e_haz_r  && (lb_tag_e_widx_r == rd_ptr_even_idx_w);
    wire        lb_to_haz_w     = lb_tag_o_haz_r  && (lb_tag_o_widx_r == rd_ptr_odd_idx_w);

    wire [15:0] lb_b0_tag_q     = rd_ptr[4] ? lt_odd_q    : lt_even_q;
    wire [15:0] lb_b1_tag_q     = rd_ptr[4] ? lt_even_q   : lt_odd_q;
    wire        lb_b0_thaz_w    = rd_ptr[4] ? lb_to_haz_w : lb_te_haz_w;
    wire        lb_b1_thaz_w    = rd_ptr[4] ? lb_te_haz_w : lb_to_haz_w;
    wire        lb_b0_dhaz_w    = rd_ptr[4] ? lb_do_haz_w : lb_de_haz_w;
    wire        lb_b1_dhaz_w    = rd_ptr[4] ? lb_de_haz_w : lb_do_haz_w;
    // Pure-FF !smc_wr_valid gate on lbuf_en_w (severs ex_mem_lin_r -> Add9 -> smc_in_box1_c -> last_ic_hit_c -> q_cnt -5.049ns S05 #1;
    // exact smc_in_box0_c/1_c stays on tag invalidation smc_inv_e_c/o_c so data stores never evict loop cache lines!)
    wire        lbuf_en_w       = !lbuf_clr_active_r && !ic_loop_inv_now && !smc_wr_valid &&
                                  (pf_lin_now[31:20] == code_hi12_r);
    wire [27:0] pf_lin_b1_full  = pf_lin_now[31:4] + 28'd1;
    wire        pf_b0_hit_c     = lbuf_en_w && !lb_b0_thaz_w && !lb_b0_dhaz_w &&
                                  (lb_b0_tag_q[15:8] == lbuf_epoch_r) && (lb_b0_tag_q[7:0] == pf_lin_now[19:12]);
    wire        pf_b1_hit_c     = pf_b0_hit_c && next_lim_fits2 && !lb_b1_thaz_w && !lb_b1_dhaz_w &&
                                  (pf_lin_b1_full[27:16] == code_hi12_r) &&
                                  (lb_b1_tag_q[15:8] == lbuf_epoch_r) && (lb_b1_tag_q[7:0] == pf_lin_b1_full[15:8]);
    wire        pf_b1_seq_hit_c = lbuf_en_w && !lb_b1_thaz_w && !lb_b1_dhaz_w &&
                                  (pf_lin_now[11:4] == rd_ptr_bank1_w) &&
                                  (lb_b1_tag_q[15:8] == lbuf_epoch_r) && (lb_b1_tag_q[7:0] == pf_lin_now[19:12]);
    wire        last_ic_hit_c   = q_cnt_zero_r ? pf_b0_hit_c : pf_b1_seq_hit_c;
    wire        can_issue_ic    = !ex_flush_valid && direct_ic_ok && !last_ic_hit_c;
    wire        can_issue_loop  = !ex_flush_valid && loop_ic_ok   &&  last_ic_hit_c;

    wire        ic_pf_ret       = req_inflight && pf_ic_done && !req_discard && pf_ic_pfault;
    wire        lim_marker      = !pf_hold && !pf_cs_stale_w && !req_inflight && !fault_stopped && !wait_smc_drain &&
                                  (q_cnt <= 6'd16) && cs_limit_exceeded_now;
    wire        fast_loop_hit_c = can_issue_loop && !ic_pf_ret && !raw_ic_ret && !lim_marker;
    wire        fast_loop_b2_c  = fast_loop_hit_c && q_cnt_zero_r && pf_b1_hit_c;
    wire        use_ic_ret      = raw_ic_ret || fast_loop_hit_c;

    wire        eff_sel_live_w  = !(req_inflight && !req_discard);
    wire [5:0]  eff_push_cnt    = eff_sel_live_w ? (fast_loop_b2_c ? next_avail2_cnt : {1'b0, next_fill_push_cnt})
                                                 : {1'b0, fill_push_cnt};
    wire        eff_hit_lim     = eff_sel_live_w ? (fast_loop_b2_c ? 1'b0 : next_fill_hit_lim)
                                                 : fill_hit_lim;
    wire [31:0] eff_eip_lat     = eff_sel_live_w ? pf_eip     : req_eip_lat;
    wire [31:0] eff_lin_lat     = eff_sel_live_w ? pf_lin_now : req_lin_lat;
    wire [5:0]  eff_f_cnt       = (ic_pf_ret || lim_marker) ? 6'd1 : (use_ic_ret ? eff_push_cnt : 6'd0);

    // Precompute linear address & 33-bit carry-chain CS-limit checks from local cs_base_pf_r
    wire [31:0] flush_or_pf_lin_c    = cs_base_pf_r + (ex_flush_valid ? ex_flush_eip : pf_eip);
    wire [31:0] cs_stale_lin_c       = flush_or_pf_lin_c;
    wire [31:0] d1_redir_lin_c       = cs_base_pf_r + d1_redirect_eip;
    wire [32:0] redir_or_flush_sub_c = {1'b0, cs_limit} - {1'b0, ex_flush_valid ? ex_flush_eip : d1_redirect_eip};
    wire        d1_redir_lim_c       = redir_or_flush_sub_c[32];
    wire [31:0] ex_flush_lin_c       = flush_or_pf_lin_c;
    wire        ex_flush_lim_c       = redir_or_flush_sub_c[32];
    // Dedicated local 12-bit flush index adder right beside line_buf_e/o M10Ks (severs segs[1].base -> Add19 -> +7.53ns IC S04 #1!)
    (* keep *) wire [11:0] fl_lo12_k = cs_base_pf_r[11:0] + ex_flush_eip[11:0];
    wire [31:0] pf_eip_adv_c         = eff_eip_lat + {26'd0, eff_push_cnt};
    wire [31:0] pf_lin_adv_c         = eff_lin_lat + {26'd0, eff_push_cnt};
    wire [32:0] pf_lim_adv_sub       = {1'b0, cs_limit} - {1'b0, pf_eip_adv_c};
    wire        pf_lim_adv_c         = pf_lim_adv_sub[32];

    assign pf_ic_req = (req_inflight && !req_mmu_owned && !req_discard) || can_issue_ic;
    assign pf_ic_lin = pf_lin_now;

    wire  [3:0] sh_amt = d1_cons_f ? d1_consume_len : 4'd0;

    // Next-cycle rd_ptr & parallel M10K lookahead read address (severs serial 12b+8b carry from q_win -> M10K addr!)
    wire [11:0] next_rd_ptr      = d1_cons_f ? (rd_ptr + {8'd0, d1_consume_len}) : rd_ptr;
    wire [11:0] rd_ptr_noredir_k = d1_cons_f
                                 ? next_rd_ptr
                                 : ((pf_cs_stale_w && q_cnt_zero_r && !req_inflight) ? cs_stale_lin_c[11:0] : rd_ptr);
    wire [11:0] rd_ptr_next_w    = ex_flush_valid ? ex_flush_lin_c[11:0] :
                                   d1_redir_f     ? d1_redirect_lane12   : rd_ptr_noredir_k;
    wire [6:0]  rd_ptr_even_p1_w  = rd_ptr_even_idx_w + 7'd1;
    wire [6:0]  rd_ptr_odd_p1_w   = rd_ptr_odd_idx_w  + 7'd1;
    wire        cons_cross_bank_w = ({1'b0, rd_ptr[3:0]} + {1'b0, d1_consume_len}) >= 5'd16;
    wire [6:0]  cons_even_idx_w   = (!rd_ptr[4] && cons_cross_bank_w) ? rd_ptr_even_p1_w : rd_ptr_even_idx_w;
    wire [6:0]  cons_odd_idx_w    = ( rd_ptr[4] && cons_cross_bank_w) ? rd_ptr_odd_p1_w  : rd_ptr_odd_idx_w;
    wire [7:0]  fl_bank1_w        = fl_lo12_k[11:4] + 8'd1;
    wire [6:0]  fl_even_idx_w     = fl_lo12_k[4] ? fl_bank1_w[7:1] : fl_lo12_k[11:5];
    wire [6:0]  fl_odd_idx_w      = fl_lo12_k[11:5];
    wire [7:0]  redir_bank1_w     = d1_redirect_lane12[11:4] + 8'd1;
    wire [6:0]  redir_even_idx_w  = d1_redirect_lane12[4] ? redir_bank1_w[7:1] : d1_redirect_lane12[11:5];
    wire [6:0]  redir_odd_idx_w   = d1_redirect_lane12[11:5];
    wire [7:0]  csst_bank1_w      = cs_stale_lin_c[11:4] + 8'd1;
    wire [6:0]  idle_even_idx_w   = (pf_cs_stale_w && q_cnt_zero_r && !req_inflight)
                                  ? (cs_stale_lin_c[4] ? csst_bank1_w[7:1] : cs_stale_lin_c[11:5])
                                  : rd_ptr_even_idx_w;
    wire [6:0]  idle_odd_idx_w    = (pf_cs_stale_w && q_cnt_zero_r && !req_inflight)
                                  ? cs_stale_lin_c[11:5]
                                  : rd_ptr_odd_idx_w;
    // Split tag vs data M10K read-index drivers so line_tag_e/o and 4x line_buf_e/o M10Ks don't share one high-IC address net
    (* keep *) wire [6:0] rd_nxt_even_data_k = ex_flush_valid ? fl_even_idx_w    :
                                               d1_redir_f     ? redir_even_idx_w :
                                               d1_cons_f      ? cons_even_idx_w  : idle_even_idx_w;
    (* keep *) wire [6:0] rd_nxt_odd_data_k  = ex_flush_valid ? fl_odd_idx_w     :
                                               d1_redir_f     ? redir_odd_idx_w  :
                                               d1_cons_f      ? cons_odd_idx_w   : idle_odd_idx_w;
    (* keep *) wire [6:0] rd_nxt_even_tag_k  = ex_flush_valid ? fl_even_idx_w    :
                                               d1_redir_f     ? redir_even_idx_w :
                                               d1_cons_f      ? cons_even_idx_w  : idle_even_idx_w;
    (* keep *) wire [6:0] rd_nxt_odd_tag_k   = ex_flush_valid ? fl_odd_idx_w     :
                                               d1_redir_f     ? redir_odd_idx_w  :
                                               d1_cons_f      ? cons_odd_idx_w   : idle_odd_idx_w;

    // Registered M10K bank indices for pure-FF ic_byp compare + 4x 32-bit drivers (kills -5.015ns S04 #15!)
    logic [6:0] rd_ptr_even_idx_r, rd_ptr_odd_idx_r;
    // Bypass pf_ic_line directly over M10K output when an L1I fill returns for the active rd_ptr bank
    // 8x 16-bit drivers (cuts ic_byp_o0_k fo=43->16 & req_inflight fo=74->8 on S03 #1 -5.477ns!)
    wire        ic_byp_en_w       = req_inflight && !req_discard;
    wire        ic_byp_e_match_w  = ic_byp_en_w && !req_lin_lat[4] && (req_lin_lat[11:5] == rd_ptr_even_idx_r);
    wire        ic_byp_o_match_w  = ic_byp_en_w &&  req_lin_lat[4] && (req_lin_lat[11:5] == rd_ptr_odd_idx_r);
    (* keep *) wire ic_byp_e0_k   = ic_byp_e_match_w;
    (* keep *) wire ic_byp_e1_k   = ic_byp_e_match_w;
    (* keep *) wire ic_byp_e2_k   = ic_byp_e_match_w;
    (* keep *) wire ic_byp_e3_k   = ic_byp_e_match_w;
    (* keep *) wire ic_byp_e4_k   = ic_byp_e_match_w;
    (* keep *) wire ic_byp_e5_k   = ic_byp_e_match_w;
    (* keep *) wire ic_byp_e6_k   = ic_byp_e_match_w;
    (* keep *) wire ic_byp_e7_k   = ic_byp_e_match_w;
    (* keep *) wire ic_byp_o0_k   = ic_byp_o_match_w;
    (* keep *) wire ic_byp_o1_k   = ic_byp_o_match_w;
    (* keep *) wire ic_byp_o2_k   = ic_byp_o_match_w;
    (* keep *) wire ic_byp_o3_k   = ic_byp_o_match_w;
    (* keep *) wire ic_byp_o4_k   = ic_byp_o_match_w;
    (* keep *) wire ic_byp_o5_k   = ic_byp_o_match_w;
    (* keep *) wire ic_byp_o6_k   = ic_byp_o_match_w;
    (* keep *) wire ic_byp_o7_k   = ic_byp_o_match_w;
    (* keep *) wire ic_byp_e_a_k  = ic_byp_e_match_w;
    (* keep *) wire ic_byp_o_a_k  = ic_byp_o_match_w;
    wire [127:0] eff_lbuf_e_w     = {ic_byp_e7_k ? pf_ic_line[127:112] : lb_even_q[127:112],
                                     ic_byp_e6_k ? pf_ic_line[111:96]  : lb_even_q[111:96],
                                     ic_byp_e5_k ? pf_ic_line[95:80]   : lb_even_q[95:80],
                                     ic_byp_e4_k ? pf_ic_line[79:64]   : lb_even_q[79:64],
                                     ic_byp_e3_k ? pf_ic_line[63:48]   : lb_even_q[63:48],
                                     ic_byp_e2_k ? pf_ic_line[47:32]   : lb_even_q[47:32],
                                     ic_byp_e1_k ? pf_ic_line[31:16]   : lb_even_q[31:16],
                                     ic_byp_e0_k ? pf_ic_line[15:0]    : lb_even_q[15:0]};
    wire [127:0] eff_lbuf_o_w     = {ic_byp_o7_k ? pf_ic_line[127:112] : lb_odd_q[127:112],
                                     ic_byp_o6_k ? pf_ic_line[111:96]  : lb_odd_q[111:96],
                                     ic_byp_o5_k ? pf_ic_line[95:80]   : lb_odd_q[95:80],
                                     ic_byp_o4_k ? pf_ic_line[79:64]   : lb_odd_q[79:64],
                                     ic_byp_o3_k ? pf_ic_line[63:48]   : lb_odd_q[63:48],
                                     ic_byp_o2_k ? pf_ic_line[47:32]   : lb_odd_q[47:32],
                                     ic_byp_o1_k ? pf_ic_line[31:16]   : lb_odd_q[31:16],
                                     ic_byp_o0_k ? pf_ic_line[15:0]    : lb_odd_q[15:0]};

    wire        ic_ret_stale_w    = fast_loop_hit_c || ic_fill_good_c;
    wire        q_cnt_zero_k      = q_cnt_zero_r;
    wire        q_win_reload_c    = q_cnt_zero_k || q_win_stale_r;
    wire        ic_ret_pend_ff_w  = ic_ret_stale_w && !q_cnt_zero_k && (q_cnt < 6'd12);
    wire        ic_ret_reload_c   = !d1_cons_f && ic_ret_pend_ff_w;
    wire        q_win_reload_eff_c = q_win_reload_c || ic_ret_reload_c;
    wire        q_win_sel_reload_w = q_win_reload_eff_c;

    logic [31:0] lbuf_dw      [0:7];
    logic [7:0]  rd_aligned   [0:18];
    logic [7:0]  reload_win   [0:11];
    logic [7:0]  cons_win     [0:11];
    logic [7:0]  q_win_next   [0:11];
    logic [11:0] q_win_pre0_next;
    logic [8:0]  q_win_pre1_next;

    logic [8:0]  q_pre9_arr  [1:8];
    logic [2:0]  q_pfx3_arr  [1:7];
    always_comb begin
        for (int pk = 1; pk <= 8; pk++) begin
            q_pre9_arr[pk] = predec_byte9_fn(q_win[pk]);
        end
        for (int pk = 1; pk <= 7; pk++) begin
            q_pfx3_arr[pk] = {q_win[pk] == 8'h67, q_win[pk] == 8'h66, q_win[pk] == 8'h0F};
        end
    end

    always_comb begin
        logic [2:0]   rd_d0_c, rd_d1_c, rd_d2_c, rd_d3_c, rd_d4_c, rd_d5_c;
        logic [7:0]   rd_raw22_c [0:21];
        logic [11:0]  lbuf_pre0_c, cons_pre0_c;
        logic [8:0]   lbuf_pre1_c, cons_pre1_c;

        lbuf_dw[0] = eff_lbuf_e_w[31:0];   lbuf_dw[1] = eff_lbuf_e_w[63:32];
        lbuf_dw[2] = eff_lbuf_e_w[95:64];  lbuf_dw[3] = eff_lbuf_e_w[127:96];
        lbuf_dw[4] = eff_lbuf_o_w[31:0];   lbuf_dw[5] = eff_lbuf_o_w[63:32];
        lbuf_dw[6] = eff_lbuf_o_w[95:64];  lbuf_dw[7] = eff_lbuf_o_w[127:96];

        // Pure-FF rd_ptr[4:0] aligned 19B window directly from M10K output regs (ZERO decoder/spec_redir!)
        rd_d0_c = rd_ptr[4:2];
        rd_d1_c = rd_ptr[4:2] + 3'd1;
        rd_d2_c = rd_ptr[4:2] + 3'd2;
        rd_d3_c = rd_ptr[4:2] + 3'd3;
        rd_d4_c = rd_ptr[4:2] + 3'd4;
        rd_d5_c = rd_ptr[4:2] + 3'd5;
        for (int b = 0; b < 4; b++) begin
            rd_raw22_c[b]      = lbuf_dw[rd_d0_c][b*8 +: 8];
            rd_raw22_c[b + 4]  = lbuf_dw[rd_d1_c][b*8 +: 8];
            rd_raw22_c[b + 8]  = lbuf_dw[rd_d2_c][b*8 +: 8];
            rd_raw22_c[b + 12] = lbuf_dw[rd_d3_c][b*8 +: 8];
            rd_raw22_c[b + 16] = lbuf_dw[rd_d4_c][b*8 +: 8];
        end
        rd_raw22_c[20] = lbuf_dw[rd_d5_c][7:0];
        rd_raw22_c[21] = lbuf_dw[rd_d5_c][15:8];
        for (int k = 0; k < 19; k++) begin
            case (rd_ptr[1:0])
                2'd0:    rd_aligned[k] = rd_raw22_c[k];
                2'd1:    rd_aligned[k] = rd_raw22_c[k + 1];
                2'd2:    rd_aligned[k] = rd_raw22_c[k + 2];
                default: rd_aligned[k] = rd_raw22_c[k + 3];
            endcase
        end
        for (int k = 0; k < 12; k++) begin
            reload_win[k] = rd_aligned[k];
        end
        lbuf_pre0_c = predec_byte_full_fn(reload_win[0]);
        lbuf_pre1_c = predec_byte9_fn(reload_win[1]);

        for (int k = 0; k < 5; k++) begin
            case (d1_consume_len[2:0])
                3'd1:    cons_win[k] = q_win[k + 1];
                3'd2:    cons_win[k] = q_win[k + 2];
                3'd3:    cons_win[k] = q_win[k + 3];
                3'd4:    cons_win[k] = q_win[k + 4];
                3'd5:    cons_win[k] = q_win[k + 5];
                3'd6:    cons_win[k] = q_win[k + 6];
                default: cons_win[k] = q_win[k + 7];
            endcase
        end
        for (int k = 5; k < 12; k++) begin
            case (d1_consume_len[2:0])
                3'd1:    cons_win[k] = rd_aligned[k + 1];
                3'd2:    cons_win[k] = rd_aligned[k + 2];
                3'd3:    cons_win[k] = rd_aligned[k + 3];
                3'd4:    cons_win[k] = rd_aligned[k + 4];
                3'd5:    cons_win[k] = rd_aligned[k + 5];
                3'd6:    cons_win[k] = rd_aligned[k + 6];
                default: cons_win[k] = rd_aligned[k + 7];
            endcase
        end

        for (int k = 0; k < 12; k++) begin
            q_win_next[k] = q_win_sel_reload_w ? reload_win[k] : cons_win[k];
        end

        case (d1_consume_len[2:0])
            3'd1:    begin cons_pre0_c = {q_pfx3_arr[1], q_pre9_arr[1]}; cons_pre1_c = q_pre9_arr[2]; end
            3'd2:    begin cons_pre0_c = {q_pfx3_arr[2], q_pre9_arr[2]}; cons_pre1_c = q_pre9_arr[3]; end
            3'd3:    begin cons_pre0_c = {q_pfx3_arr[3], q_pre9_arr[3]}; cons_pre1_c = q_pre9_arr[4]; end
            3'd4:    begin cons_pre0_c = {q_pfx3_arr[4], q_pre9_arr[4]}; cons_pre1_c = q_pre9_arr[5]; end
            3'd5:    begin cons_pre0_c = {q_pfx3_arr[5], q_pre9_arr[5]}; cons_pre1_c = q_pre9_arr[6]; end
            3'd6:    begin cons_pre0_c = {q_pfx3_arr[6], q_pre9_arr[6]}; cons_pre1_c = q_pre9_arr[7]; end
            default: begin cons_pre0_c = {q_pfx3_arr[7], q_pre9_arr[7]}; cons_pre1_c = q_pre9_arr[8]; end
        endcase

        q_win_pre0_next = q_win_sel_reload_w ? lbuf_pre0_c : cons_pre0_c;
        q_win_pre1_next = q_win_sel_reload_w ? lbuf_pre1_c : cons_pre1_c;
    end

    // M10K Loop Buffer & Tag Write Control (data_we ALWAYS updates line_tag at same idx; simultaneous smc_inv bumps epoch!)
    wire       data_we_e_c      = ic_fill_good_c && !req_lin_lat[4];
    wire       data_we_o_c      = ic_fill_good_c &&  req_lin_lat[4];
    wire       smc_fill_coll_c  = (smc_inv_e_c && data_we_e_c) || (smc_inv_o_c && data_we_o_c);
    wire       region_chg_c     = ic_fill_good_c && (req_lin_lat[31:20] != code_hi12_r);
    wire       need_epoch_bump  = !lbuf_clr_active_r && (ic_loop_inv_now || region_chg_c || smc_fill_coll_c);
    wire       epoch_wraps_c    = need_epoch_bump && (lbuf_epoch_r == 8'hFF);
    wire [7:0] next_epoch_c     = need_epoch_bump ? (epoch_wraps_c ? 8'd1 : (lbuf_epoch_r + 8'd1)) : lbuf_epoch_r;
    wire       fill_tag_ok_c    = ic_fill_good_c && !lbuf_clr_active_r && !ic_loop_inv_now &&
                                  !smc_hit_req_fill_c && !epoch_wraps_c;
    wire       tag_we_e_c       = lbuf_clr_active_r || data_we_e_c || smc_inv_e_c;
    wire       tag_we_o_c       = lbuf_clr_active_r || data_we_o_c || smc_inv_o_c;
    wire [6:0] tag_waddr_e_c    = lbuf_clr_active_r ? lbuf_clr_idx_r : (data_we_e_c ? req_lin_lat[11:5] : smc_even_idx_w);
    wire [6:0] tag_waddr_o_c    = lbuf_clr_active_r ? lbuf_clr_idx_r : (data_we_o_c ? req_lin_lat[11:5] : smc_odd_idx_w);
    wire [15:0] tag_wdata_e_c   = (!lbuf_clr_active_r && data_we_e_c && fill_tag_ok_c) ? {next_epoch_c, req_lin_lat[19:12]} : 16'd0;
    wire [15:0] tag_wdata_o_c   = (!lbuf_clr_active_r && data_we_o_c && fill_tag_ok_c) ? {next_epoch_c, req_lin_lat[19:12]} : 16'd0;

    // Dedicated Synchronous M10K Read/Write Blocks (pure Simple Dual-Port M10K inference!)
    always_ff @(posedge clk) begin
        if (data_we_e_c) line_buf_e[req_lin_lat[11:5]] <= pf_ic_line;
        if (data_we_o_c) line_buf_o[req_lin_lat[11:5]] <= pf_ic_line;
        lb_even_q <= line_buf_e[rd_nxt_even_data_k];
        lb_odd_q  <= line_buf_o[rd_nxt_odd_data_k];

        if (tag_we_e_c) line_tag_e[tag_waddr_e_c] <= tag_wdata_e_c;
        if (tag_we_o_c) line_tag_o[tag_waddr_o_c] <= tag_wdata_o_c;
        lt_even_q <= line_tag_e[rd_nxt_even_tag_k];
        lt_odd_q  <= line_tag_o[rd_nxt_odd_tag_k];
    end

    // Reset-free data payload FFs
    always_ff @(posedge clk) begin
        d1_blk16_0_r       <= d1_blk16_now;
        prev_cs_base_hi_r  <= cs_base_pf_r[31:8];
        if (ic_pf_ret) begin
            pf_fault_lin_r  <= req_lin_lat;
            pf_fault_code_r <= pf_ic_pfcode;
        end
        if (!ex_flush_valid && (d1_redir_f || d1_cons_f) && d1_rsb_push) begin
            rsb_push_eip_q <= d1_rsb_push_eip;
        end
        if (ex_flush_valid) begin
            rsb_top_r <= rsb_stk[ex_flush_rsb_sp - 2'd1];
        end else if ((d1_redir_f || d1_cons_f) && d1_rsb_push) begin
            rsb_top_r <= d1_rsb_push_eip;
        end else if (d1_redir_f && !d1_rsb_push && d1_rsb_pop) begin
            rsb_top_r <= rsb_push_q ? rsb_stk[rsb_sp - 2'd1] : rsb_stk[rsb_sp - 2'd2];
        end
        if (d1_cons_win_lo || q_win_reload_eff_c) begin
            q_win_pre0_q <= q_win_pre0_next;
            q_win_pre1_q <= q_win_pre1_next;
            for (int k = 0; k < 5; k++) begin
                q_win[k] <= q_win_next[k];
            end
        end
        if (d1_cons_win_hi || q_win_reload_eff_c) begin
            for (int k = 5; k < 12; k++) begin
                q_win[k] <= q_win_next[k];
            end
        end
        if (direct_ic_ok) begin
            req_eip_lat   <= pf_eip;
            req_lin_lat   <= pf_lin_now;
            fill_push_cnt <= next_fill_push_cnt;
            fill_hit_lim  <= next_fill_hit_lim;
        end
        if (!ex_flush_valid && rsb_push_q) begin
            rsb_stk[rsb_sp] <= rsb_push_eip_q;
        end
    end

    wire [5:0] q_rem_cons_w     = q_cnt - {2'b00, d1_consume_len};
    wire [4:0] cons_sum5_w      = {1'b0, rd_ptr[3:0]} + {1'b0, d1_consume_len};
    wire       lb_any_dhaz_w    = (lb_de_haz_w && !ic_byp_e_a_k) || (lb_do_haz_w && !ic_byp_o_a_k);
    wire       stale_on_cons_w  = !ex_flush_valid &&
                                  (lb_any_dhaz_w ||
                                   (d1_consume_len > 4'd7) ||
                                   (cons_sum5_w >= 5'd21) ||
                                   (ic_ret_stale_w && (q_cnt != 6'd0) && (q_rem_cons_w < 6'd5)));
    wire       stale_no_cons_w  = !ex_flush_valid && !d1_redir_f && lb_any_dhaz_w &&
                                  (q_win_stale_r || ic_ret_reload_c);

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            rd_ptr            <= 12'hFF0;
            rd_ptr_even_idx_r <= 7'h00;
            rd_ptr_odd_idx_r  <= 7'h7F;
            cs_base_pf_r      <= 32'hFFFF_0000;
        end else begin
            rd_ptr            <= rd_ptr_next_w;
            rd_ptr_even_idx_r <= rd_nxt_even_tag_k;
            rd_ptr_odd_idx_r  <= rd_nxt_odd_tag_k;
            cs_base_pf_r      <= cs_base;
            // synthesis translate_off
            if ((rd_ptr_even_idx_r !== rd_ptr_even_idx_w) || (rd_ptr_odd_idx_r !== rd_ptr_odd_idx_w))
                $fatal(1, "z486_btb_pf: rd_ptr_idx_r mismatch e=%02h/%02h o=%02h/%02h rd_ptr=%03h",
                       rd_ptr_even_idx_r, rd_ptr_even_idx_w, rd_ptr_odd_idx_r, rd_ptr_odd_idx_w, rd_ptr);
            // synthesis translate_on
        end
    end

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            q_cnt             <= 6'd0;
            q_cnt_zero_r      <= 1'b1;
            spec_ghr          <= 12'd0;
            arch_ghr          <= 12'd0;
            pf_eip            <= 32'h0000_FFF0;
            pf_lin_r          <= 32'hFFFF_FFF0;
            pf_cs_stale_r     <= 1'b1;
            pf_lim_exceeded_r <= 1'b0;
            d1_eip            <= 32'h0000_FFF0;
            fault_stopped     <= 1'b0;
            fault_kind_r      <= 2'd0;
            wait_smc_drain    <= 1'b0;
            req_inflight      <= 1'b0;
            req_mmu_owned     <= 1'b0;
            req_discard       <= 1'b0;
            d1_lin_stale_r    <= 1'b1;
            code_hi12_r       <= 12'hFFF;
            code_lo_p8_r      <= 8'hFF;
            code_hi_p8_r      <= 8'h00;
            code_box_v_r      <= 1'b0;
            lbuf_epoch_r      <= 8'd1;
            lbuf_clr_active_r <= 1'b1;
            lbuf_clr_idx_r    <= 7'd0;
            lb_data_e_haz_r   <= 1'b0;
            lb_data_o_haz_r   <= 1'b0;
            lb_tag_e_haz_r    <= 1'b0;
            lb_tag_o_haz_r    <= 1'b0;
            lb_data_widx_r    <= 7'd0;
            lb_tag_e_widx_r   <= 7'd0;
            lb_tag_o_widx_r   <= 7'd0;
            q_win_stale_r     <= 1'b0;
            rsb_sp            <= 2'd0;
            rsb_cnt           <= 3'd0;
            rsb_push_q        <= 1'b0;
        end else begin
            if (wait_smc_drain && stores_drained) begin
                wait_smc_drain <= 1'b0;
            end

            // Register write indices only (ZERO rd_nxt / decoder path -> kills -16.2ns lb_*_haz_r!)
            lb_data_e_haz_r <= data_we_e_c;
            lb_data_o_haz_r <= data_we_o_c;
            lb_tag_e_haz_r  <= tag_we_e_c;
            lb_tag_o_haz_r  <= tag_we_o_c;
            if (data_we_e_c || data_we_o_c) lb_data_widx_r  <= req_lin_lat[11:5];
            if (tag_we_e_c)                 lb_tag_e_widx_r <= tag_waddr_e_c;
            if (tag_we_o_c)                 lb_tag_o_widx_r <= tag_waddr_o_c;

            // Epoch / clear sweep + code-page bounding box [code_lo_p8_r..code_hi_p8_r]
            if (lbuf_clr_active_r) begin
                lbuf_clr_idx_r <= lbuf_clr_idx_r + 7'd1;
                if (lbuf_clr_idx_r == 7'h7F) lbuf_clr_active_r <= 1'b0;
                code_box_v_r   <= 1'b0;
            end else if (need_epoch_bump) begin
                lbuf_epoch_r <= next_epoch_c;
                if (epoch_wraps_c) begin
                    lbuf_clr_active_r <= 1'b1;
                    lbuf_clr_idx_r    <= 7'd0;
                    code_box_v_r      <= 1'b0;
                end else if (fill_tag_ok_c) begin
                    code_box_v_r <= 1'b1;
                    code_lo_p8_r <= req_lin_lat[19:12];
                    code_hi_p8_r <= req_lin_lat[19:12];
                end else begin
                    code_box_v_r <= 1'b0;
                end
            end else if (fill_tag_ok_c) begin
                if (!code_box_v_r) begin
                    code_box_v_r <= 1'b1;
                    code_lo_p8_r <= req_lin_lat[19:12];
                    code_hi_p8_r <= req_lin_lat[19:12];
                end else begin
                    if (req_lin_lat[19:12] < code_lo_p8_r) code_lo_p8_r <= req_lin_lat[19:12];
                    if (req_lin_lat[19:12] > code_hi_p8_r) code_hi_p8_r <= req_lin_lat[19:12];
                end
            end
            if (region_chg_c) begin
                code_hi12_r <= req_lin_lat[31:20];
            end

            if ((req_inflight || can_issue_ic) && pf_ic_accepted) begin
                req_inflight  <= 1'b1;
                req_mmu_owned <= 1'b1;
            end

            if (req_inflight && pf_ic_done) begin
                req_inflight  <= 1'b0;
                req_mmu_owned <= 1'b0;
                req_discard   <= 1'b0;
            end

            d1_lin_stale_r  <= ex_flush_valid || d1_redir_eip || (cs_base_pf_r[31:8] != prev_cs_base_hi_r);
            q_win_stale_r   <= !d1_redir_f && (d1_cons_stale ? stale_on_cons_w : stale_no_cons_w);

            if (ex_flush_valid) begin
                d1_eip <= ex_flush_eip;
            end else if (d1_redir_eip) begin
                d1_eip <= d1_redirect_eip;
            end else if (d1_cons_eip) begin
                d1_eip <= d1_seq_eip;
            end

            if (ex_br_valid && ex_br_is_cond)
                arch_ghr <= {arch_ghr[10:0], ex_br_taken};
            if (ex_flush_valid)
                spec_ghr <= arch_ghr_next;
            else if (d1_cond_br_valid)
                spec_ghr <= {spec_ghr[10:0], d1_cond_br_taken};

            if (ex_flush_valid) begin
                logic wait_dr;
                wait_dr           = ex_flush_wait_drain && !stores_drained;
                q_cnt             <= 6'd0;
                q_cnt_zero_r      <= 1'b1;
                pf_eip            <= ex_flush_eip;
                pf_lin_r          <= ex_flush_lin_c;
                pf_lim_exceeded_r <= ex_flush_lim_c;
                pf_cs_stale_r     <= cs_base_diff_w;
                fault_stopped     <= 1'b0;
                wait_smc_drain    <= wait_dr;
                rsb_sp            <= ex_flush_rsb_keep ? ex_flush_rsb_sp  : 2'd0;
                rsb_cnt           <= ex_flush_rsb_keep ? ex_flush_rsb_cnt : 3'd0;
                rsb_push_q        <= 1'b0;
                if (req_inflight && !pf_ic_done) begin
                    if (req_mmu_owned || pf_ic_accepted) begin
                        req_discard <= 1'b1;
                    end else begin
                        req_inflight  <= 1'b0;
                        req_mmu_owned <= 1'b0;
                        req_discard   <= 1'b0;
                    end
                end else if (direct_ic_ok && pf_ic_accepted) begin
                    req_discard <= 1'b1;
                end
            end else begin
                logic [5:0]  norm_cnt_c;
                norm_cnt_c   = q_cnt + eff_f_cnt;

                if (pf_cs_stale_w) begin
                    if (!req_inflight && !cs_base_diff_w) begin
                        pf_lin_r          <= cs_stale_lin_c;
                        pf_lim_exceeded_r <= cs_stale_lim_c;
                        pf_cs_stale_r     <= 1'b0;
                    end else begin
                        pf_cs_stale_r     <= 1'b1;
                    end
                end

                if (d1_redir_f) begin
                    // synthesis translate_off
                    if (d1_redirect_lane12 !== d1_redir_lin_c[11:0])
                        $fatal(1, "z486_btb_pf: d1_redirect_lane12=%0h != d1_redir_lin_c[11:0]=%0h (eip=%0h cs_base=%0h)",
                               d1_redirect_lane12, d1_redir_lin_c[11:0], d1_redirect_eip, cs_base);
                    // synthesis translate_on
                    q_cnt             <= 6'd0;
                    q_cnt_zero_r      <= 1'b1;
                    pf_eip            <= d1_redirect_eip;
                    pf_lin_r          <= d1_redir_lin_c;
                    pf_lim_exceeded_r <= d1_redir_lim_c;
                    pf_cs_stale_r     <= 1'b0;
                    fault_stopped     <= 1'b0;
                    if (req_inflight && !pf_ic_done) begin
                        if (req_mmu_owned || pf_ic_accepted) begin
                            req_discard <= 1'b1;
                        end else begin
                            req_inflight  <= 1'b0;
                            req_mmu_owned <= 1'b0;
                            req_discard   <= 1'b0;
                        end
                    end else if (direct_ic_ok && pf_ic_accepted) begin
                        req_discard <= 1'b1;
                    end
                end else begin
                    if (ic_pf_ret) begin
                        fault_kind_r  <= 2'd2;
                        fault_stopped <= 1'b1;
                    end else if (use_ic_ret) begin
                        if (eff_hit_lim) begin
                            fault_kind_r  <= 2'd1;
                            fault_stopped <= 1'b1;
                        end else begin
                            pf_eip            <= pf_eip_adv_c;
                            pf_lin_r          <= pf_lin_adv_c;
                            pf_lim_exceeded_r <= pf_lim_adv_c;
                            if (cs_changed) pf_cs_stale_r <= 1'b1;
                        end
                    end else if (lim_marker) begin
                        fault_kind_r  <= 2'd1;
                        fault_stopped <= 1'b1;
                    end else if (can_issue_ic) begin
                        req_inflight <= 1'b1;
                        req_discard  <= 1'b0;
                    end

                    q_cnt        <= norm_cnt_c - {2'b00, sh_amt};
                    q_cnt_zero_r <= (norm_cnt_c == {2'b00, sh_amt});
                end
            end

            if (!ex_flush_valid) begin
                logic rsb_pop_now;
                rsb_pop_now = d1_redir_f && !d1_rsb_push && d1_rsb_pop;
                if (rsb_push_q && !rsb_pop_now) begin
                    rsb_sp <= rsb_sp + 2'd1;
                    if (rsb_cnt < 3'd4) rsb_cnt <= rsb_cnt + 3'd1;
                end else if (!rsb_push_q && rsb_pop_now && (rsb_cnt != 3'd0)) begin
                    rsb_sp  <= rsb_sp - 2'd1;
                    rsb_cnt <= rsb_cnt - 3'd1;
                end
                rsb_push_q <= ((d1_redir_f && d1_rsb_push) || (!d1_redir_f && d1_cons_f && d1_rsb_push));
            end
        end
    end

    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (reset_n) begin
            if (d1_cons_f && q_win_reload_c)
                $fatal(1, "z486_btb_pf: d1_cons_f && q_win_reload_c overlap!");
            if (d1_cons_f && !d1_redir_f && d1_fwd_ok)
                $fatal(1, "z486_btb_pf: d1_cons_f && !d1_redir_f && d1_fwd_ok overlap!");
            if (q_cnt_zero_r !== (q_cnt == 6'd0))
                $fatal(1, "z486_btb_pf: q_cnt_zero_r=%b != (q_cnt==0) q_cnt=%0d", q_cnt_zero_r, q_cnt);
            if (q_cnt > 6'd32)
                $fatal(1, "z486_btb_pf: q_cnt overflow %0d", q_cnt);
            if (pf_ic_req && req_inflight && !req_discard && (req_lin_lat !== pf_lin_now))
                $fatal(1, "z486_btb_pf: pf_ic_req with req_lin_lat(%h) != pf_lin_now(%h)", req_lin_lat, pf_lin_now);
            if (!fault_stopped && ((d1_eip + {26'd0, q_cnt}) !== pf_eip))
                $fatal(1, "z486_btb_pf: d1_eip(%h)+q_cnt(%0d) != pf_eip(%h)", d1_eip, q_cnt, pf_eip);
            if (d1_redir_f && !d1_cons_f)
                $fatal(1, "z486_btb_pf: d1_redir_f without d1_cons_f!");
            if (rsb_valid_out && (rsb_top_r !== (rsb_push_q ? rsb_push_eip_q : rsb_stk[rsb_top_idx])))
                $fatal(1, "z486_btb_pf: rsb_top_r=%08h != ref=%08h push_q=%b sp=%0d",
                       rsb_top_r, (rsb_push_q ? rsb_push_eip_q : rsb_stk[rsb_top_idx]), rsb_push_q, rsb_sp);
            if (!fault_stopped && !pf_cs_stale_w && (q_cnt == 6'd0) && (rd_ptr !== pf_lin_now[11:0]))
                $fatal(1, "z486_btb_pf: q_cnt==0 rd_ptr=%03h != pf_lin_now=%08h", rd_ptr, pf_lin_now);
            if (!lbuf_clr_active_r && !lb_de_haz_w && (lb_even_q !== line_buf_e[rd_ptr_even_idx_w]))
                $fatal(1, "z486_btb_pf: lb_even_q mismatch idx=%02h rd=%03h", rd_ptr_even_idx_w, rd_ptr);
            if (!lbuf_clr_active_r && !lb_do_haz_w && (lb_odd_q !== line_buf_o[rd_ptr_odd_idx_w]))
                $fatal(1, "z486_btb_pf: lb_odd_q mismatch idx=%02h rd=%03h", rd_ptr_odd_idx_w, rd_ptr);
            if (!lbuf_clr_active_r && !lb_te_haz_w && (lt_even_q !== line_tag_e[rd_ptr_even_idx_w]))
                $fatal(1, "z486_btb_pf: lt_even_q mismatch idx=%02h rd=%03h", rd_ptr_even_idx_w, rd_ptr);
            if (!lbuf_clr_active_r && !lb_to_haz_w && (lt_odd_q !== line_tag_o[rd_ptr_odd_idx_w]))
                $fatal(1, "z486_btb_pf: lt_odd_q mismatch idx=%02h rd=%03h", rd_ptr_odd_idx_w, rd_ptr);
            if (ibuf_count != 6'd0) begin
                logic [5:0] valid_b_c;
                valid_b_c = fault_stopped ? (ibuf_count - 6'd1) : ibuf_count;
                for (int vk = 0; vk < 12; vk++) begin
                    if (6'(vk) < valid_b_c) begin
                        logic [11:0] vp_c;
                        logic [7:0]  exp_b_c;
                        vp_c = rd_ptr + 12'(vk);
                        exp_b_c = vp_c[4] ? line_buf_o[vp_c[11:5]][vp_c[3:0]*8 +: 8]
                                          : line_buf_e[vp_c[11:5]][vp_c[3:0]*8 +: 8];
                        if (q_win[vk] !== exp_b_c)
                            $fatal(1, "z486_btb_pf: q_win[%0d]=%02h != line_buf=%02h cnt=%0d rd=%03h dhaz=%b%b",
                                   vk, q_win[vk], exp_b_c, ibuf_count, rd_ptr, lb_data_e_haz_r, lb_data_o_haz_r);
                    end
                end
                if ((valid_b_c >= 6'd1) && (q_win_pre0_q !== predec_byte_full_fn(q_win[0])))
                    $fatal(1, "z486_btb_pf: q_win_pre0_q=%03h != ref=%03h b0=%02h",
                           q_win_pre0_q, predec_byte_full_fn(q_win[0]), q_win[0]);
                begin
                    logic [11:0] ref_pre1_c;
                    ref_pre1_c = predec_byte_full_fn(q_win[1]);
                    if ((valid_b_c >= 6'd2) && (q_win_pre1_q[8:0] !== ref_pre1_c[8:0]))
                        $fatal(1, "z486_btb_pf: q_win_pre1_q=%03h != ref=%03h b1=%02h",
                               q_win_pre1_q[8:0], ref_pre1_c[8:0], q_win[1]);
                end
            end
        end
    end
    // synthesis translate_on

endmodule
