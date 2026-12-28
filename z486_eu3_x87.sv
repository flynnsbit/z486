//
// z486x EU3 Direct x87 Coprocessor Wrapper (Clean-Room Unified 68-Bit x87_fpu)
// Preserves instance hierarchy `x87.gen_x87.control` and `cosim_x87_idle` DPI export
// for compatibility with z486_MiSTer Verilator co-simulation.
//
`include "z486_platform.svh"
`include "z486_types.svh"

module z486_eu3_x87 #(
    parameter ENABLE_X87 = 0
) (
    input  logic        clk,
    input  logic        reset_n,
    input  logic        x87_off,
    input  logic        x87_ignne,
    input  logic        intr_unmasked,   // Allows FERR#/IRQ13 interruptible wait when CR0.NE=0

    // Current architectural context
    input  logic [31:0] cr0,
    input  logic [31:0] macro_eip,
    input  logic [15:0] cs_sel,
    input  logic        osz32,
    input  logic [10:0] mar_fop,
    input  logic  [2:0] mar_fop_qkind,
    input  logic        mar_fop_nonwaiting,
    input  logic        mar_fop_updates_ptrs,
    input  logic [2:0]  eff_seg,
    input  logic [15:0] eff_seg_sel,
    input  logic [31:0] ea_off,

    // Pure-FF pre-memory-operand check flags (computed locally -> kills z486<->x87 round-trip!)
    output logic        pre_nm_fault_out,
    output logic        pre_noop_skip_out,
    output logic        pre_wait_stall_out,
    output logic        pre_wait_mf_out,
    output logic        pre_wait_irq_out,
    output logic        pre_nomem_ok_out,
    output logic        pre_mem_ok_out,

    // EU3 uop / SYS_WAIT_FPU execution port
    input  logic        start,
    input  logic        is_wait_fpu,     // 1 = SYS_WAIT_FPU (9B), 0 = OP_X87_DISPATCH
    input  logic        prep_probe_w_ok, // VIPT write-permission probe already verified in EX_RUN
    input  logic [14:0] sub_op,          // X87_CMD .. X87_ENV_LOAD
    input  logic [31:0] src_a,
    input  logic [31:0] src_b,
    input  logic [31:0] t2_in,

    // Zero-bubble 1-cycle register ESC / X87_COMMIT_POP / FST32 and 1-cycle m16/m32/m64 direct launch ports
    input  logic        fast_reg_fire,
    input  logic        fast_reg_is_pop,
    input  logic        fast_m32_fire,
    input  logic        fast_st32_fire,
    input  logic [31:0] fast_m32_data,
    input  logic [31:0] fast_m32_data_hi,
    output logic        fast_reg_ready,
    output logic        fast_pop_ready,
    output logic        fast_m32_ready,
    output logic        fast_st32_ready,
    output logic        fast_2slot_ready,
    output logic        fast_fnstsw_ready,
    output logic [15:0] fast_status_word,

    output logic        busy,
    output logic        done,
    output logic        done_ok,
    output logic        fault_valid,
    output logic [7:0]  fault_vec,
    output logic        irq_abort,       // Abort current WAIT/ESC to service unmasked FERR#/IRQ
    output logic [31:0] res_out,
    output logic [31:0] res_hi_out,
    output logic        suppress_mem_wr,
    output logic        t0_we,
    output logic [31:0] t0_out,
    output logic        t123_we,
    output logic [31:0] t1_out,
    output logic [31:0] t2_out,
    output logic [31:0] t3_out,

    // Memory client port for X87_PREP_STORE write-probe and X87_ENV_SAVE / X87_ENV_LOAD
    output logic        xmem_req,
    output logic        xmem_wr,
    output logic        xmem_probe_w,
    output logic [2:0]  xmem_seg,
    output logic [31:0] xmem_off,
    output logic [3:0]  xmem_bytes,      // 1, 2, 4, 8, 10
    output logic [31:0] xmem_wdata,
    input  logic        xmem_done,
    input  logic        xmem_fault,
    input  logic [31:0] xmem_rdata,

    output logic        x87_ferr,
    output logic [31:0] debug_state
);

    wire eff_off = !ENABLE_X87 || x87_off;

    // Unified clean-room x87_fpu interface
    logic        fpu_abort;
    logic [10:0] fpu_nx_fop;
    logic        fpu_cmd_valid;
    logic [10:0] fpu_cmd_fop;
    logic  [2:0] fpu_cmd_qkind_op;
    logic [79:0] fpu_cmd_mem;
    logic        fpu_cmd_sup_pop;
    wire         fpu_busy;
    wire         fpu_last;
    wire         fpu_q_empty;
    wire         fpu_full;
    wire         fpu_two_free;
    wire         fpu_three_free;
    wire         fpu_quick_now;
    wire         fpu_safe;
    wire         fpu_wblk;
    wire         fpu_idle;
    wire         fpu_cmd_accept;
    wire         fpu_st_valid;
    wire  [79:0] fpu_st_data;
    wire         fpu_st_suppress;
    logic        fpu_st_ack;
    logic        fpu_in_valid;
    wire         fpu_in_ack;
    wire  [15:0] control_word_out;
    wire  [15:0] status_word_out;
    wire  [15:0] tag_word_out;
    wire         fpu_cw_all_masked;
    wire         error_n;

    generate
        if (ENABLE_X87) begin : gen_x87
            x87_fpu #(
                .USE_EXT_QKIND    (1'b1)
            ) control (
                .clk              (clk),
                .reset            (!reset_n),
                .abort_op         (fpu_abort),
                .nx_valid         (1'b1),
                .nx_fop           (fpu_nx_fop),
                .cmd_valid        (fpu_cmd_valid),
                .cmd_fop          (fpu_cmd_fop),
                .cmd_qkind_op     (fpu_cmd_qkind_op),
                .cmd_mem          (fpu_cmd_mem),
                .cmd_suppress_pop (fpu_cmd_sup_pop),
                .busy             (fpu_busy),
                .last             (fpu_last),
                .q_empty          (fpu_q_empty),
                .full             (fpu_full),
                .two_free         (fpu_two_free),
                .three_free       (fpu_three_free),
                .quick_now        (fpu_quick_now),
                .safe             (fpu_safe),
                .wblk             (fpu_wblk),
                .idle             (fpu_idle),
                .cmd_accept       (fpu_cmd_accept),
                .st_valid         (fpu_st_valid),
                .st_data          (fpu_st_data),
                .st_suppress      (fpu_st_suppress),
                .st_ack           (fpu_st_ack),
                .in_valid         (fpu_in_valid),
                .in_ack           (fpu_in_ack),
                .cw_out           (control_word_out),
                .sw_out           (status_word_out),
                .tw_out           (tag_word_out),
                .cw_all_masked    (fpu_cw_all_masked),
                .error_n          (error_n),
                .debug_state      (debug_state)
            );
        end else begin : gen_no_x87
            assign fpu_busy          = 1'b0;
            assign fpu_last          = 1'b0;
            assign fpu_q_empty       = 1'b1;
            assign fpu_full          = 1'b0;
            assign fpu_two_free      = 1'b1;
            assign fpu_three_free    = 1'b1;
            assign fpu_quick_now     = 1'b0;
            assign fpu_safe          = 1'b0;
            assign fpu_wblk          = 1'b0;
            assign fpu_idle          = 1'b1;
            assign fpu_cmd_accept    = 1'b1;
            assign fpu_st_valid      = 1'b0;
            assign fpu_st_data       = 80'd0;
            assign fpu_st_suppress   = 1'b0;
            assign fpu_in_ack        = 1'b1;
            assign control_word_out  = 16'h037F;
            assign status_word_out   = 16'h0000;
            assign tag_word_out      = 16'hFFFF;
            assign fpu_cw_all_masked = 1'b1;
            assign error_n           = 1'b1;
            assign debug_state       = 32'h8000_0000;
        end
    endgenerate

    assign x87_ferr = !eff_off && !error_n && !cr0[5]; // CR0.NE == 0 drives FERR#

    // Saved 80386/486 CPU-side FPU pointers for FNSTENV/FNSAVE/FLDENV/FRSTOR
    logic [31:0] fip_r, fdp_r;
    logic [15:0] fcs_r, fds_r;
    logic [10:0] fop_r;

    wire [2:0] esc_op  = mar_fop[10:8];
    wire [7:0] esc_mrm = mar_fop[7:0];
    wire [2:0] esc_reg = mar_fop[5:3];

    wire fop_nonwaiting   = mar_fop_nonwaiting;
    wire fop_updates_ptrs = mar_fop_updates_ptrs;

    // Pure-FF pre-memory-operand check flags (eliminates combinational z486 <-> x87 round-trip!)
    (* preserve, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) logic pre_nm_fault_r, pre_noop_skip_r, pre_wait_stall_r, pre_wait_mf_r, pre_wait_irq_r;
    (* preserve, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) logic pre_nomem_ok_r, pre_mem_ok_r;
    (* preserve, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) logic done_r, done_ok_r, sup_wr_r;
    assign pre_nm_fault_out   = pre_nm_fault_r;
    assign pre_noop_skip_out  = pre_noop_skip_r;
    assign pre_wait_stall_out = pre_wait_stall_r;
    assign pre_wait_mf_out    = pre_wait_mf_r;
    assign pre_wait_irq_out   = pre_wait_irq_r;
    assign pre_nomem_ok_out   = pre_nomem_ok_r;
    assign pre_mem_ok_out     = pre_mem_ok_r;

    // Preserve 5-bit xstate enum encoding for tb_protected_mode profiling compatibility
    typedef enum logic [4:0] {
        XS_IDLE         = 5'd0,
        XS_WAIT_SETTLE  = 5'd1,
        XS_POST_CMD     = 5'd2,
        XS_WAIT_RX_DONE = 5'd4,
        XS_PREP_PROBE_W = 5'd7,
        XS_PREP_CMD     = 5'd8,
        XS_PREP_RD      = 5'd9,
        XS_ENV_PROBE_W  = 5'd11,
        XS_ENV_CMD      = 5'd12,
        XS_ENV_SV_FIFO  = 5'd13,
        XS_ENV_SV_MEM   = 5'd15,
        XS_ENV_SV_MEM_W = 5'd16,
        XS_ENV_LD_MEM   = 5'd17,
        XS_ENV_LD_MEM_W = 5'd18,
        XS_ENV_LD_FIFO  = 5'd19,
        XS_ENV_WAIT_END = 5'd20,
        XS_ST32_CMD     = 5'd21,
        XS_ST32_WAIT    = 5'd22
    } xstate_t;

    xstate_t     xstate;
    logic [3:0]  sub4_r;
    logic        wait_only_r;
    logic        fop_nonwaiting_r;
    logic        fop_updates_ptrs_r;
    logic        prep_probe_ok_r;
    logic [10:0] fop_lat;
    logic        osz32_lat;
    logic [2:0]  seg_lat;
    logic [31:0] a_lat, b_lat;
    logic [15:0] c16_lat;
    logic [31:0] res32_r;
    logic        t0_bit_r;
    // Environment save/load running counters (zero 20-dword shift buffer!)
    logic [2:0]  env_idx_r;    // 0..6 = env words, 7 = ST(0)..ST(7) register stream
    logic [2:0]  env_reg_r;    // 0..7 = ST(0)..ST(7)
    logic [1:0]  env_chunk_r;  // 0 = low 4B, 1 = mid 4B, 2 = hi 2B
    logic [6:0]  env_off_r;    // Running byte offset (0..107)
    logic        env_full_r;   // 1 = FSAVE/FRSTOR (108/94B), 0 = FSTENV/FLDENV (28/14B)

    wire  [14:0] sub_r = {11'd0, sub4_r};
    assign t0_out  = {31'd0, t0_bit_r};
    assign t1_out  = a_lat;
    assign t2_out  = b_lat;
    assign t3_out  = {16'd0, c16_lat};
    assign busy    = (xstate != XS_IDLE);

    assign fpu_nx_fop = (xstate == XS_IDLE) ? mar_fop : fop_lat;

    // Single shared 32-bit xmem_off adder for ENV probe / save / load
    wire [6:0] xmem_rel7_c = (xstate == XS_WAIT_SETTLE)
                           ? ((osz32_lat ? 7'd27 : 7'd13) + ((fop_lat[10:8] == 3'd5) ? 7'd80 : 7'd0))
                           : env_off_r;
    wire [31:0] xmem_env_off_c = a_lat + {25'd0, xmem_rel7_c};

    wire [3:0] lat_store_sb =
        (fop_lat[10:8] == 3'd7 && (fop_lat[5:3] == 3'd2 || fop_lat[5:3] == 3'd3)) ? 4'd2 :
        (fop_lat[10:8] == 3'd1 || (fop_lat[10:8] == 3'd3 && fop_lat[5:3] != 3'd7)) ? 4'd4 :
        (fop_lat[10:8] == 3'd5 || (fop_lat[10:8] == 3'd7 && fop_lat[5:3] == 3'd7)) ? 4'd8 : 4'd10;

    // Pure-FF settled, error_n, and slot-ready flags break BOTH x87_fpu -> z486 EX STA
    // AND the x87_fpu -> z486_eu3_x87 -> x87_fpu combinational round-trip!
    (* preserve, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) logic ctl_idle_r, ctl_settled_r, ctl_slot_ready_r, ctl_st32_ready_r, ctl_error_n_r;
    (* preserve, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) logic fast_m32_ready_r, fast_st32_ready_r, fast_2slot_ready_r, fast_reg_ready_r, fast_pop_ready_r, fast_fnstsw_ready_r;

    wire fpu_any_req     = fpu_cmd_valid || fpu_in_valid || fpu_abort;
    wire fpu_st_free_w   = !fpu_st_valid || (fpu_st_ack && (xstate != XS_ENV_SV_FIFO));
    wire st32_done_now_w = (xstate == XS_ST32_WAIT) && fpu_st_valid;
    wire ws_need_err_chk = wait_only_r || ((sub_r != X87_COMMIT_POP) && !fop_nonwaiting_r);
    wire ws_err_ok       = !(ws_need_err_chk && !error_n && !cr0[2]) || x87_ignne;
    // FNSTSW AX / FNSTCW / FNSTSW m16 are strictly non-waiting -> omit ws_err_ok to sever x87 cw_r/sw_flags_r -> done -> z486!
    wire ws_direct_stat  = !wait_only_r && ctl_settled_r &&
                           ((sub_r == X87_FNSTSW_AX) || (sub_r == X87_FNSTCW) || (sub_r == X87_FNSTSW_MEM));
    wire stat_done_now_w = (xstate == XS_WAIT_SETTLE) && ws_direct_stat;
    // Register idle_direct_stat_w into done_r (eliminates z486.start -> eu3.done -> z486 loop; hot FNSTSW AX uses ex_x87_fnstsw_ok_r!)
    wire idle_ok_w          = (xstate == XS_IDLE) && !fast_m32_fire && !fast_reg_fire && !fast_st32_fire &&
                              start && !is_wait_fpu && !eff_off && !(cr0[2] || cr0[3]);
    wire idle_direct_stat_w = idle_ok_w && ctl_settled_r &&
                              (((sub_op == X87_FNSTSW_AX) && (esc_mrm == 8'hE0)) ||
                               (sub_op == X87_FNSTCW) || (sub_op == X87_FNSTSW_MEM));
    wire idle_done_now_w    = 1'b0;

    // Allow X87_CMD (except FNINIT/FNCLEX) and all-masked FLDCW to push directly into the 8-entry FPU FIFO
    // as soon as 1 slot is free (ctl_slot_ready_r), instead of stalling in XS_WAIT_SETTLE for full FPU drain!
    wire ws_cmd_slot_ok_w   = ctl_slot_ready_r &&
                              (((sub_r == X87_CMD) && (fop_lat != 11'h3E3) && (fop_lat != 11'h3E2)) ||
                               ((sub_r == X87_FLDCW) && (&a_lat[5:0])));
    wire ws_direct_cmd      = !wait_only_r && !ws_direct_stat && ws_err_ok &&
                              ((ctl_st32_ready_r && ((sub_r == X87_ST32) || (sub_r == X87_PREP_STORE)) && prep_probe_ok_r) ||
                               ws_cmd_slot_ok_w ||
                               (ctl_idle_r && ((sub_r == X87_CMD) || (sub_r == X87_COMMIT_POP) || (sub_r == X87_FLDCW))));

    wire xstate_nxt_idle = ((xstate == XS_IDLE) && !fast_st32_fire) || st32_done_now_w || stat_done_now_w;
    wire fast_base_ok    = xstate_nxt_idle && !eff_off && !(cr0[2] || cr0[3]);
    wire c_idle_nxt_w    = fpu_idle && !fpu_any_req;
    wire c_settled_nxt_w = (fpu_idle || (fpu_busy && fpu_last && fpu_q_empty && !fpu_st_valid)) && !fpu_any_req;
    wire c_idle_noerr_w  = c_idle_nxt_w && error_n;
    // 1-slot ready next cycle: guaranteed !full on T+1 when two_free (q_cnt <= 2) even if cmd_valid=1,
    // OR when !full (q_cnt <= 3) and !cmd_valid. Requires masked CW + no pending unmasked error.
    wire c_slot_nxt_w    = fpu_cw_all_masked && error_n && fpu_st_free_w && !fpu_full &&
                           (fpu_two_free || !fpu_cmd_valid) && !fpu_abort;
    // 2-slot ready next cycle: >=2 free slots on T+1 (q_cnt <= 1 even if cmd_valid=1, OR q_cnt <= 2 and !cmd_valid!)
    wire c_2slot_nxt_w   = fpu_cw_all_masked && error_n && fpu_st_free_w &&
                           (fpu_three_free || (fpu_two_free && !fpu_cmd_valid)) && !fpu_abort;
    // Store-command ready: idle (any CW) OR 1-slot free when masked CW (lets FST overlap into buffer right after FMUL/FADD!)
    wire c_st32_nxt_w    = c_idle_nxt_w || c_slot_nxt_w;
    wire c_qs_nxt_w      = c_slot_nxt_w && xstate_nxt_idle;

    // 0-bubble combinational outputs off pure FFs (st_v_r / st_d_r / sw_out -> kills ALL 2x slow xs=0 dead cycles!)
    assign done            = done_r || st32_done_now_w || stat_done_now_w;
    assign done_ok         = done_ok_r || st32_done_now_w || stat_done_now_w;
    assign suppress_mem_wr = st32_done_now_w ? fpu_st_suppress : sup_wr_r;
    assign res_out         = st32_done_now_w ? fpu_st_data[31:0] :
                             stat_done_now_w
                               ? {16'd0, (sub_r == X87_FNSTCW) ? control_word_out : status_word_out} :
                               res32_r;
    assign res_hi_out      = st32_done_now_w ? fpu_st_data[63:32] : b_lat;

    wire fast_start_ok_w = !start;
    always_ff @(posedge clk) begin
        if (!reset_n) begin
            ctl_idle_r          <= 1'b0;
            ctl_settled_r       <= 1'b0;
            ctl_slot_ready_r    <= 1'b0;
            ctl_st32_ready_r    <= 1'b0;
            ctl_error_n_r       <= 1'b1;
            fast_m32_ready_r    <= 1'b0;
            fast_st32_ready_r   <= 1'b0;
            fast_2slot_ready_r  <= 1'b0;
            fast_reg_ready_r    <= 1'b0;
            fast_pop_ready_r    <= 1'b0;
            fast_fnstsw_ready_r <= 1'b0;
            pre_nm_fault_r      <= 1'b0;
            pre_noop_skip_r     <= 1'b0;
            pre_wait_stall_r    <= 1'b1;
            pre_wait_mf_r       <= 1'b0;
            pre_wait_irq_r      <= 1'b0;
            pre_nomem_ok_r      <= 1'b1;
            pre_mem_ok_r        <= 1'b0;
        end else begin
            ctl_idle_r          <= c_idle_nxt_w;
            ctl_settled_r       <= c_settled_nxt_w;
            ctl_slot_ready_r    <= c_slot_nxt_w && (xstate_nxt_idle || (xstate == XS_WAIT_SETTLE));
            ctl_st32_ready_r    <= c_st32_nxt_w;
            ctl_error_n_r       <= error_n;
            fast_m32_ready_r    <= fast_base_ok && fast_start_ok_w && c_slot_nxt_w;
            fast_st32_ready_r   <= fast_base_ok && fast_start_ok_w && c_st32_nxt_w && error_n;
            fast_2slot_ready_r  <= fast_base_ok && fast_start_ok_w && c_2slot_nxt_w;
            fast_reg_ready_r    <= fast_base_ok && fast_start_ok_w && (c_idle_noerr_w || c_slot_nxt_w);
            fast_pop_ready_r    <= fast_base_ok && fast_start_ok_w && (c_idle_nxt_w   || c_slot_nxt_w);
            fast_fnstsw_ready_r <= fast_base_ok && fast_start_ok_w && c_settled_nxt_w;
            pre_nm_fault_r      <= eff_off ? cr0[2] : (cr0[2] || cr0[3]);
            pre_noop_skip_r     <= eff_off && !cr0[2];
            pre_wait_stall_r    <= !c_qs_nxt_w && (!c_idle_nxt_w || (!error_n && !cr0[5] && !x87_ignne && !intr_unmasked));
            pre_wait_mf_r       <= !c_qs_nxt_w && c_idle_nxt_w && !error_n && cr0[5];
            pre_wait_irq_r      <= !c_qs_nxt_w && c_idle_nxt_w && !error_n && !cr0[5] && !x87_ignne && intr_unmasked;
            pre_nomem_ok_r      <= !eff_off && !(cr0[2] || cr0[3]);
            pre_mem_ok_r        <= !eff_off && !(cr0[2] || cr0[3]) &&
                                   (c_qs_nxt_w || (c_idle_nxt_w && (error_n || (!cr0[5] && x87_ignne))));
        end
    end

    assign fast_reg_ready    = fast_reg_ready_r;
    assign fast_pop_ready    = fast_pop_ready_r;
    assign fast_m32_ready    = fast_m32_ready_r;
    assign fast_st32_ready   = fast_st32_ready_r;
    assign fast_2slot_ready  = fast_2slot_ready_r;
    assign fast_fnstsw_ready = fast_fnstsw_ready_r;
    assign fast_status_word  = status_word_out;

    // Pure-FF pre-decoded Stage-A2 quick-op kind (deletes 4-LUT static_qkind_fn -> cuts -4.66ns off ex_mar.opcode->ucode_rom!)
    wire  [2:0] mar_qkind_w = mar_fop_qkind;
    logic [2:0] fop_qkind_r;

    // Pure-state 80-bit fpu_cmd_mem mux (ZERO fast_m32_fire / env_idx_r -> kills -0.974ns cmdq_mcls & -40 ALMs!)
    always_comb begin
        if (xstate == XS_IDLE)
            fpu_cmd_mem = {16'd0, fast_m32_data_hi, fast_m32_data};
        else if (xstate == XS_ENV_LD_FIFO)
            fpu_cmd_mem = {c16_lat, b_lat, res32_r};
        else
            fpu_cmd_mem = {c16_lat, b_lat, a_lat};
    end

    // Pure-state 1-LUT fpu_cmd_fop & fpu_cmd_qkind_op (severs fast_*_fire / EX_EXEC_CORE from ucode_rom / disp_rom -2.5ns!)
    assign fpu_cmd_fop      = (xstate == XS_IDLE) ? (fast_reg_is_pop ? 11'h7C0 : mar_fop) : fop_lat;
    assign fpu_cmd_qkind_op = (xstate == XS_IDLE) ? (fast_reg_is_pop ? 3'd6    : mar_qkind_w) : fop_qkind_r;

    // Combinational handshakes to x87_fpu
    always_comb begin
        fpu_cmd_valid    = 1'b0;
        fpu_cmd_sup_pop  = 1'b0;
        fpu_st_ack       = 1'b0;
        fpu_in_valid     = 1'b0;
        fpu_abort        = 1'b0;

        case (xstate)
            XS_IDLE: begin
                if (fast_m32_fire || fast_reg_fire || fast_st32_fire) begin
                    fpu_cmd_valid = 1'b1;
                end
            end
            XS_WAIT_SETTLE: begin
                if (ws_direct_cmd) begin
                    fpu_cmd_valid   = 1'b1;
                    fpu_cmd_sup_pop = (sub_r == X87_PREP_STORE);
                end
            end
            XS_POST_CMD, XS_ENV_CMD: begin
                fpu_cmd_valid = ctl_idle_r;
            end
            XS_PREP_CMD: begin
                fpu_cmd_valid   = ctl_st32_ready_r;
                fpu_cmd_sup_pop = 1'b1;
            end
            XS_ST32_CMD: begin
                fpu_cmd_valid = ctl_st32_ready_r;
            end
            XS_ST32_WAIT, XS_PREP_RD, XS_ENV_SV_FIFO: begin
                fpu_st_ack = fpu_st_valid;
            end
            XS_ENV_SV_MEM_W, XS_ENV_LD_MEM_W: begin
                fpu_abort = xmem_done && xmem_fault;
            end
            XS_ENV_LD_FIFO: begin
                fpu_in_valid = 1'b1;
            end
            default: ;
        endcase
    end

    logic cap_ip_c, cap_dp_c, cap_fop_imm_c, clr_ptrs_c;
    (* keep *) wire ptr_clr_k         = clr_ptrs_c;
    (* keep *) wire ptr_cap_ip_k      = cap_ip_c;
    (* keep *) wire ptr_cap_dp_k      = cap_dp_c;
    (* keep *) wire ptr_cap_fop_imm_k = cap_fop_imm_c;

    task automatic accept_settled_cmd_task(input logic allow_prep_store);
        begin
            if ((sub_r == X87_CMD) && fop_updates_ptrs_r) begin
                cap_ip_c = 1'b1;
                if (fop_lat[7:6] != 2'b11) cap_dp_c = 1'b1;
            end
            if ((sub_r == X87_CMD) && (fop_lat == 11'h3E3)) begin
                // FNINIT clears CPU-side pointers and waits 1c for reset to settle
                clr_ptrs_c = 1'b1;
                xstate     <= XS_WAIT_RX_DONE;
            end else if (allow_prep_store && (sub_r == X87_ST32)) begin
                cap_ip_c = 1'b1;
                cap_dp_c = 1'b1;
                xstate   <= XS_ST32_WAIT;
            end else if (allow_prep_store && (sub_r == X87_PREP_STORE)) begin
                cap_ip_c = 1'b1;
                cap_dp_c = 1'b1;
                xstate   <= XS_PREP_RD;
            end else if ((sub_r == X87_COMMIT_POP) || ((sub_r == X87_FLDCW) && !(&a_lat[5:0]))) begin
                xstate <= XS_WAIT_RX_DONE;
            end else begin
                done_r    <= 1'b1;
                done_ok_r <= 1'b1;
                xstate    <= XS_IDLE;
            end
        end
    endtask

    // Reset-free guarded datapath latches
    always_ff @(posedge clk) begin
        case (xstate)
            XS_IDLE: begin
                if (!fast_m32_fire && !fast_reg_fire && !fast_st32_fire && start) begin
                    wait_only_r        <= is_wait_fpu;
                    fop_nonwaiting_r   <= fop_nonwaiting;
                    fop_updates_ptrs_r <= fop_updates_ptrs;
                    prep_probe_ok_r    <= prep_probe_w_ok;
                    sub4_r             <= sub_op[3:0];
                    fop_lat            <= (sub_op == X87_COMMIT_POP) ? 11'h7C0 : mar_fop;
                    fop_qkind_r        <= (sub_op == X87_COMMIT_POP) ? 3'd6    : mar_qkind_w;
                    osz32_lat          <= osz32;
                    seg_lat            <= eff_seg;
                    a_lat              <= src_a;
                    b_lat              <= src_b;
                    c16_lat            <= t2_in[15:0];
                    if (!eff_off && !is_wait_fpu && !(cr0[2] || cr0[3])) begin
                        if (((sub_op == X87_FNSTSW_AX) && (esc_mrm == 8'hE0)) ||
                            (sub_op == X87_FNSTCW) || (sub_op == X87_FNSTSW_MEM)) begin
                            if (ctl_settled_r)
                                res32_r <= {16'd0, (sub_op == X87_FNSTCW) ? control_word_out : status_word_out};
                        end
                    end
                end
            end
            XS_WAIT_SETTLE: begin
                if (ws_direct_stat) begin
                    res32_r <= {16'd0, (sub_r == X87_FNSTCW) ? control_word_out : status_word_out};
                end else if (!ws_direct_cmd && !wait_only_r &&
                             (ctl_idle_r || (ctl_st32_ready_r && ((sub_r == X87_ST32) || (sub_r == X87_PREP_STORE)))) && ws_err_ok) begin
                    if (((sub_r == X87_PREP_STORE) || (sub_r == X87_ST32)) && !prep_probe_ok_r) begin
                        xmem_off <= ea_off;
                    end else if ((sub_r == X87_ENV_SAVE) || (sub_r == X87_ENV_LOAD)) begin
                        xmem_off <= xmem_env_off_c;
                    end
                end
            end
            XS_ST32_WAIT: begin
                if (fpu_st_valid) begin
                    res32_r <= fpu_st_data[31:0];
                    b_lat   <= fpu_st_data[63:32];
                end
            end
            XS_PREP_RD: begin
                if (fpu_st_valid) begin
                    a_lat   <= fpu_st_data[31:0];
                    b_lat   <= fpu_st_data[63:32];
                    c16_lat <= fpu_st_data[79:64];
                end
            end
            XS_ENV_SV_FIFO: begin
                if (fpu_st_valid) begin
                    if (env_idx_r < 3'd7) begin
                        b_lat <= fpu_st_data[31:0];
                    end else begin
                        res32_r <= fpu_st_data[31:0];
                        b_lat   <= fpu_st_data[63:32];
                        c16_lat <= fpu_st_data[79:64];
                    end
                end
            end
            XS_ENV_SV_MEM: begin
                logic [31:0] w_val;
                if (env_idx_r < 3'd7) begin
                    case (env_idx_r)
                        3'd0, 3'd1, 3'd2: w_val = osz32_lat ? {16'hFFFF, b_lat[15:0]} : {16'd0, b_lat[15:0]};
                        3'd3:             w_val = osz32_lat ? fip_r : {16'd0, fip_r[15:0]};
                        3'd4:             w_val = osz32_lat ? {5'd0, fop_r, fcs_r} : {16'd0, fcs_r};
                        3'd5:             w_val = osz32_lat ? fdp_r : {16'd0, fdp_r[15:0]};
                        default:          w_val = osz32_lat ? {16'hFFFF, fds_r} : {16'd0, fds_r};
                    endcase
                end else begin
                    case (env_chunk_r)
                        2'd0:    w_val = res32_r;
                        2'd1:    w_val = b_lat;
                        default: w_val = {16'd0, c16_lat};
                    endcase
                end
                xmem_off   <= xmem_env_off_c;
                xmem_wdata <= w_val;
            end
            XS_ENV_LD_MEM: begin
                xmem_off <= xmem_env_off_c;
            end
            XS_ENV_LD_MEM_W: begin
                if (xmem_done && !xmem_fault) begin
                    if (env_idx_r < 3'd7) begin
                        res32_r <= {16'd0, xmem_rdata[15:0]};
                    end else begin
                        case (env_chunk_r)
                            2'd0:    res32_r <= xmem_rdata;
                            2'd1:    b_lat   <= xmem_rdata;
                            default: c16_lat <= xmem_rdata[15:0];
                        endcase
                    end
                end
            end
            default: ;
        endcase
    end

    // Isolated synchronous FPU pointer bank
    wire ptr_env_ld_w = (xstate == XS_ENV_LD_MEM_W) && xmem_done && !xmem_fault;
    always_ff @(posedge clk) begin
        if (!reset_n || ptr_clr_k) begin
            fip_r <= 32'd0; fcs_r <= 16'd0; fop_r <= 11'd0;
            fdp_r <= 32'd0; fds_r <= 16'd0;
        end else begin
            if (ptr_env_ld_w && (env_idx_r == 3'd3))      fip_r <= osz32_lat ? xmem_rdata : {16'd0, xmem_rdata[15:0]};
            else if (ptr_cap_ip_k)                        fip_r <= macro_eip;

            if (ptr_env_ld_w && (env_idx_r == 3'd4)) begin
                fcs_r <= xmem_rdata[15:0];
                if (osz32_lat) fop_r <= xmem_rdata[26:16];
            end else if (ptr_cap_ip_k) begin
                fcs_r <= cs_sel;
                fop_r <= ptr_cap_fop_imm_k ? mar_fop : fop_lat;
            end

            if (ptr_env_ld_w && (env_idx_r == 3'd5))      fdp_r <= osz32_lat ? xmem_rdata : {16'd0, xmem_rdata[15:0]};
            else if (ptr_cap_dp_k)                        fdp_r <= ea_off;

            if (ptr_env_ld_w && (env_idx_r == 3'd6))      fds_r <= xmem_rdata[15:0];
            else if (ptr_cap_dp_k)                        fds_r <= eff_seg_sel;
        end
    end

    wire [3:0] env_xfer_bytes_w = (env_idx_r < 3'd7) ? (osz32_lat ? 4'd4 : 4'd2)
                                                     : ((env_chunk_r == 2'd2) ? 4'd2 : 4'd4);

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            xstate          <= XS_IDLE;
            done_r          <= 1'b0;
            done_ok_r       <= 1'b0;
            fault_valid     <= 1'b0;
            fault_vec       <= 8'd0;
            irq_abort       <= 1'b0;
            sup_wr_r        <= 1'b0;
            t0_we           <= 1'b0;
            t0_bit_r        <= 1'b0;
            t123_we         <= 1'b0;
            xmem_req        <= 1'b0;
            xmem_wr         <= 1'b0;
            xmem_probe_w    <= 1'b0;
            xmem_seg        <= 3'd0;
            xmem_bytes      <= 4'd0;
            env_idx_r       <= 3'd0;
            env_reg_r       <= 3'd0;
            env_chunk_r     <= 2'd0;
            env_off_r       <= 7'd0;
            env_full_r      <= 1'b0;
        end else begin
            done_r          <= 1'b0;
            done_ok_r       <= 1'b0;
            fault_valid     <= 1'b0;
            irq_abort       <= 1'b0;
            sup_wr_r        <= 1'b0;
            t0_we           <= 1'b0;
            t123_we         <= 1'b0;
            cap_ip_c         = 1'b0;
            cap_dp_c         = 1'b0;
            cap_fop_imm_c    = 1'b0;
            clr_ptrs_c       = 1'b0;

            case (xstate)
                XS_IDLE: begin
                    if (fast_m32_fire) begin
                        cap_ip_c      = 1'b1;
                        cap_dp_c      = 1'b1;
                        cap_fop_imm_c = 1'b1;
                    end else if (fast_reg_fire) begin
                        if (!fast_reg_is_pop && fop_updates_ptrs) begin
                            cap_ip_c      = 1'b1;
                            cap_fop_imm_c = 1'b1;
                        end
                    end else if (fast_st32_fire) begin
                        cap_ip_c      = 1'b1;
                        cap_dp_c      = 1'b1;
                        cap_fop_imm_c = 1'b1;
                        xstate        <= XS_ST32_WAIT;
                    end else if (start) begin
                        if (eff_off) begin
                            if (is_wait_fpu) begin
                                if (cr0[1] && cr0[3]) begin // MP && TS
                                    fault_valid <= 1'b1;
                                    fault_vec   <= 8'd7;
                                end else begin
                                    done_ok_r   <= 1'b1;
                                end
                                done_r <= 1'b1;
                            end else if (cr0[2]) begin // EM
                                fault_valid <= 1'b1;
                                fault_vec   <= 8'd7;
                                done_r      <= 1'b1;
                            end else begin
                                sup_wr_r <= 1'b1;
                                if (sub_op == X87_PREP_STORE) begin
                                    t0_we    <= 1'b1;
                                    t0_bit_r <= 1'b0;
                                end
                                done_r    <= 1'b1;
                                done_ok_r <= 1'b1;
                            end
                        end else if (is_wait_fpu) begin
                            if (cr0[1] && cr0[3]) begin // MP && TS -> #NM
                                fault_valid <= 1'b1;
                                fault_vec   <= 8'd7;
                                done_r      <= 1'b1;
                            end else begin
                                xstate <= XS_WAIT_SETTLE;
                            end
                        end else if (cr0[2] || cr0[3]) begin // ESC: EM || TS -> #NM
                            fault_valid <= 1'b1;
                            fault_vec   <= 8'd7;
                            done_r      <= 1'b1;
                        end else if ((sub_op == X87_FNSTSW_AX) && (esc_mrm != 8'hE0)) begin
                            fault_valid <= 1'b1;
                            fault_vec   <= 8'd6; // #UD on DF E1..EF
                            done_r      <= 1'b1;
                        end else if (idle_direct_stat_w) begin
                            // Registered 1-cycle exit (severs z486.start -> eu3.done -> z486 loop!)
                            done_r    <= 1'b1;
                            done_ok_r <= 1'b1;
                        end else begin
                            xstate <= XS_WAIT_SETTLE;
                        end
                    end
                end

                XS_WAIT_SETTLE: begin
                    if (!(ctl_idle_r || ws_cmd_slot_ok_w ||
                          (ctl_st32_ready_r && ((sub_r == X87_ST32) || (sub_r == X87_PREP_STORE))) || ws_direct_stat) ||
                                 (wait_only_r && !ctl_settled_r)) begin
                        // Stay in XS_WAIT_SETTLE
                    end else if (ws_need_err_chk && !error_n && !cr0[2]) begin
                        if (cr0[5]) begin // CR0.NE -> #MF (16)
                            fault_valid <= 1'b1;
                            fault_vec   <= 8'd16;
                            done_r      <= 1'b1;
                            xstate      <= XS_IDLE;
                        end else if (!x87_ignne) begin
                            if (intr_unmasked) begin
                                irq_abort <= 1'b1;
                                done_r    <= 1'b1;
                                xstate    <= XS_IDLE;
                            end
                        end else begin
                            // IGNNE# asserted: proceed!
                            if (wait_only_r) begin
                                done_r    <= 1'b1;
                                done_ok_r <= 1'b1;
                                xstate    <= XS_IDLE;
                            end else if (ws_direct_cmd) begin
                                accept_settled_cmd_task(1'b1);
                            end else begin
                                xstate <= XS_POST_CMD;
                            end
                        end
                    end else if (wait_only_r) begin
                        done_r    <= 1'b1;
                        done_ok_r <= 1'b1;
                        xstate    <= XS_IDLE;
                    end else if (ws_direct_stat) begin
                        // Completed combinationally via stat_done_now_w -> 0-bubble FNSTSW!
                        xstate    <= XS_IDLE;
                    end else if (ws_direct_cmd) begin
                        accept_settled_cmd_task(1'b1);
                    end else if ((sub_r == X87_PREP_STORE) || (sub_r == X87_ST32)) begin
                        if (prep_probe_ok_r) begin
                            xstate <= (sub_r == X87_ST32) ? XS_ST32_CMD : XS_PREP_CMD;
                        end else begin
                            xmem_req     <= 1'b1;
                            xmem_wr      <= 1'b0;
                            xmem_probe_w <= 1'b1;
                            xmem_seg     <= seg_lat;
                            xmem_bytes   <= lat_store_sb;
                            xstate       <= XS_PREP_PROBE_W;
                        end
                    end else if ((sub_r == X87_ENV_SAVE) || (sub_r == X87_ENV_LOAD)) begin
                        env_full_r   <= (fop_lat[10:8] == 3'd5);
                        env_idx_r    <= 3'd0;
                        env_reg_r    <= 3'd0;
                        env_chunk_r  <= 2'd0;
                        env_off_r    <= 7'd0;
                        xmem_req     <= 1'b1;
                        xmem_wr      <= 1'b0;
                        xmem_probe_w <= (sub_r == X87_ENV_SAVE);
                        xmem_seg     <= seg_lat;
                        xmem_bytes   <= 4'd1;
                        xstate       <= XS_ENV_PROBE_W;
                    end else begin
                        xstate <= XS_POST_CMD;
                    end
                end

                XS_POST_CMD: begin
                    if (ctl_idle_r) begin
                        accept_settled_cmd_task(1'b0);
                    end
                end

                XS_WAIT_RX_DONE: begin
                    if (ctl_idle_r) begin
                        done_r    <= 1'b1;
                        done_ok_r <= 1'b1;
                        xstate    <= XS_IDLE;
                    end
                end

                // --- 1-uop X87_ST32/ST64 direct store (0-bubble combinational exit via st32_done_now_w!) ---
                XS_ST32_CMD: begin
                    if (ctl_st32_ready_r) begin
                        cap_ip_c = 1'b1;
                        cap_dp_c = 1'b1;
                        xstate   <= XS_ST32_WAIT;
                    end
                end

                XS_ST32_WAIT: begin
                    if (fpu_st_valid) begin
                        xstate <= XS_IDLE;
                    end
                end

                // --- X87_PREP_STORE (full 80-bit payload delivered in 1 cycle!) ---
                XS_PREP_PROBE_W: begin
                    if (xmem_done) begin
                        xmem_req     <= 1'b0;
                        xmem_probe_w <= 1'b0;
                        if (xmem_fault) begin
                            xstate <= XS_IDLE;
                        end else begin
                            xstate <= (sub_r == X87_ST32) ? XS_ST32_CMD : XS_PREP_CMD;
                        end
                    end
                end

                XS_PREP_CMD: begin
                    if (ctl_st32_ready_r) begin
                        cap_ip_c = 1'b1;
                        cap_dp_c = 1'b1;
                        xstate   <= XS_PREP_RD;
                    end
                end

                XS_PREP_RD: begin
                    if (fpu_st_valid) begin
                        t0_we     <= 1'b1;
                        t0_bit_r  <= !fpu_st_suppress;
                        t123_we   <= !fpu_st_suppress;
                        done_r    <= 1'b1;
                        done_ok_r <= 1'b1;
                        xstate    <= XS_IDLE;
                    end
                end

                // --- X87_ENV_SAVE & X87_ENV_LOAD (direct 4B+4B+2B per ST(i) stream!) ---
                XS_ENV_PROBE_W: begin
                    if (xmem_done) begin
                        xmem_req     <= 1'b0;
                        xmem_probe_w <= 1'b0;
                        if (xmem_fault) begin
                            xstate <= XS_IDLE;
                        end else begin
                            xstate <= XS_ENV_CMD;
                        end
                    end
                end

                XS_ENV_CMD: begin
                    if (ctl_idle_r) begin
                        env_idx_r   <= 3'd0;
                        env_reg_r   <= 3'd0;
                        env_chunk_r <= 2'd0;
                        env_off_r   <= 7'd0;
                        if (sub_r == X87_ENV_SAVE) xstate <= XS_ENV_SV_FIFO;
                        else                       xstate <= XS_ENV_LD_MEM;
                    end
                end

                XS_ENV_SV_FIFO: begin
                    if (fpu_st_valid) begin
                        xstate <= XS_ENV_SV_MEM;
                    end
                end

                XS_ENV_SV_MEM: begin
                    xmem_req     <= 1'b1;
                    xmem_wr      <= 1'b1;
                    xmem_probe_w <= 1'b0;
                    xmem_seg     <= seg_lat;
                    xmem_bytes   <= env_xfer_bytes_w;
                    xstate       <= XS_ENV_SV_MEM_W;
                end

                XS_ENV_SV_MEM_W: begin
                    if (xmem_done) begin
                        xmem_req <= 1'b0;
                        xmem_wr  <= 1'b0;
                        if (xmem_fault) begin
                            xstate <= XS_IDLE;
                        end else begin
                            env_off_r <= env_off_r + {3'd0, env_xfer_bytes_w};
                            if (env_idx_r < 3'd6) begin
                                env_idx_r <= env_idx_r + 3'd1;
                                // 0,1,2 come from FPU (CW,SW,TW); 3,4,5,6 come from CPU ptrs!
                                xstate <= (env_idx_r < 3'd2) ? XS_ENV_SV_FIFO : XS_ENV_SV_MEM;
                            end else if (env_idx_r == 3'd6) begin
                                if (!env_full_r) begin
                                    xstate <= XS_ENV_WAIT_END;
                                end else begin
                                    env_idx_r   <= 3'd7;
                                    env_reg_r   <= 3'd0;
                                    env_chunk_r <= 2'd0;
                                    xstate      <= XS_ENV_SV_FIFO;
                                end
                            end else begin
                                // Register stream ST(0)..ST(7), 3 chunks (4B, 4B, 2B) each
                                if (env_chunk_r != 2'd2) begin
                                    env_chunk_r <= env_chunk_r + 2'd1;
                                    xstate      <= XS_ENV_SV_MEM;
                                end else if (env_reg_r == 3'd7) begin
                                    clr_ptrs_c = 1'b1;
                                    xstate     <= XS_ENV_WAIT_END;
                                end else begin
                                    env_reg_r   <= env_reg_r + 3'd1;
                                    env_chunk_r <= 2'd0;
                                    xstate      <= XS_ENV_SV_FIFO;
                                end
                            end
                        end
                    end
                end

                XS_ENV_LD_MEM: begin
                    xmem_req     <= 1'b1;
                    xmem_wr      <= 1'b0;
                    xmem_probe_w <= 1'b0;
                    xmem_seg     <= seg_lat;
                    xmem_bytes   <= env_xfer_bytes_w;
                    xstate       <= XS_ENV_LD_MEM_W;
                end

                XS_ENV_LD_MEM_W: begin
                    if (xmem_done) begin
                        xmem_req <= 1'b0;
                        if (xmem_fault) begin
                            xstate <= XS_IDLE;
                        end else begin
                            env_off_r <= env_off_r + {3'd0, env_xfer_bytes_w};
                            if (env_idx_r < 3'd3) begin
                                // CW, SW, TW -> push to FPU
                                xstate <= XS_ENV_LD_FIFO;
                            end else if (env_idx_r < 3'd6) begin
                                // FIP, FCS/FOP, FDP -> CPU ptrs only
                                env_idx_r <= env_idx_r + 3'd1;
                                xstate    <= XS_ENV_LD_MEM;
                            end else if (env_idx_r == 3'd6) begin
                                // FDS -> CPU ptr only
                                if (!env_full_r) begin
                                    xstate <= XS_ENV_WAIT_END;
                                end else begin
                                    env_idx_r   <= 3'd7;
                                    env_reg_r   <= 3'd0;
                                    env_chunk_r <= 2'd0;
                                    xstate      <= XS_ENV_LD_MEM;
                                end
                            end else begin
                                // FRSTOR register stream: read 3 chunks (4B, 4B, 2B), then push 80-bit reg to FPU!
                                if (env_chunk_r != 2'd2) begin
                                    env_chunk_r <= env_chunk_r + 2'd1;
                                    xstate      <= XS_ENV_LD_MEM;
                                end else begin
                                    xstate <= XS_ENV_LD_FIFO;
                                end
                            end
                        end
                    end
                end

                XS_ENV_LD_FIFO: begin
                    if (fpu_in_ack) begin
                        if (env_idx_r < 3'd7) begin
                            env_idx_r <= env_idx_r + 3'd1;
                            xstate    <= XS_ENV_LD_MEM;
                        end else if (env_reg_r == 3'd7) begin
                            xstate <= XS_ENV_WAIT_END;
                        end else begin
                            env_reg_r   <= env_reg_r + 3'd1;
                            env_chunk_r <= 2'd0;
                            xstate      <= XS_ENV_LD_MEM;
                        end
                    end
                end

                XS_ENV_WAIT_END: begin
                    if (ctl_idle_r) begin
                        done_r    <= 1'b1;
                        done_ok_r <= 1'b1;
                        xstate    <= XS_IDLE;
                    end
                end

                default: xstate <= XS_IDLE;
            endcase

            // synthesis translate_off
            if (fpu_cmd_valid && !fpu_cmd_accept)
                $fatal(1, "z486_eu3_x87: fpu_cmd_valid pulsed when fpu_cmd_accept=0 (xstate=%0d fop=%03h)", xstate, fpu_cmd_fop);
            if (done_ok !== (done && !fault_valid && !irq_abort))
                $fatal(1, "z486_eu3_x87: done_ok=%b != ref (done=%b fault=%b irq=%b)",
                       done_ok, done, fault_valid, irq_abort);
            if ((pre_nomem_ok_r !== (!pre_nm_fault_r && !pre_noop_skip_r)) ||
                (pre_mem_ok_r   !== (!pre_nm_fault_r && !pre_noop_skip_r &&
                                     !pre_wait_stall_r && !pre_wait_mf_r && !pre_wait_irq_r)))
                $fatal(1, "z486_eu3_x87: pre_nomem_ok_r=%b/pre_mem_ok_r=%b mismatch!", pre_nomem_ok_r, pre_mem_ok_r);
            // synthesis translate_on
        end
    end

`ifdef Z486_COSIM
    export "DPI-C" function cosim_x87_idle;
    function int cosim_x87_idle();
        return int'((xstate == XS_IDLE) && fpu_idle && !fpu_cmd_valid);
    endfunction
`endif

endmodule
