`include "z486_platform.svh"
`include "z486_types.svh"

module z486
#(
    parameter PROTECT_UMA_ROM = 0,
    parameter ENABLE_SHARED_MAILBOX = 0,
    parameter DCACHE_SET_BITS = 8,
    parameter DCACHE_LINE_WRAP = 0,
    parameter ICACHE_SET_BITS = 8,
    parameter ENABLE_X87 = 0,
    parameter ENABLE_DEVICE_MMIO = 0,
    parameter [31:0] DEVICE_MMIO_MASK = 32'hff00_0000,
    parameter [6:0] CLOCK_RATE_MHZ = 7'd85,
    parameter bit ENABLE_HW_DEBUG = 1'b0
)
(
    input              clk,
    input              reset_n,
    input              device_mmio_enable,
    input      [31:0]  device_mmio_base,

    // 32-bit bus interface (ready/valid handshake)
    output     [31:2]  addr,
    output      [3:0]  be,
    output      [7:0]  burstcount,
    output             line_read,
    input      [31:0]  din,
    input      [31:0]  mem_din,
    input      [127:0] line_din,
    output     [31:0]  dout,
    output             valid,
    input              ready,
    output             write,
    output             io,
    input              resp_valid,
    input              line_resp_valid,

    // Interrupts
    input              intr,
    input              nmi,
    output             inta,
    output             x87_ferr,
    input              x87_ignne,

    // External snoop invalidation
    input      [31:0]  snoop_addr,
    input              snoop_valid,

    input              a20_enable,

    // Dev menu / speed controls
    input       [2:0]  cpu_speed_sel,
    input              fast_off_req,
    input              cache_off_req,
    input              x87_off_req,

    // Debug / single-step test control & OSD pause
    input              single_step,
    input              pause_req,

    output     [15:0]  dbg_CS,
    output     [31:0]  dbg_EIP,
    output     [31:0]  dbg_CS_base,
    output             dbg_pe,
    output             dbg_vm,
    output     [31:0]  dbg_x87_state,

    // Hardware debugger tap
    input       [4:0]  hw_dbg_sel,
    output     [31:0]  hw_dbg_data,
    output             hw_dbg_issue_valid,
    output     [31:0]  hw_dbg_issue_eip,
    output     [15:0]  hw_dbg_issue_cs,
    output     [11:0]  hw_dbg_uip,
    output             hw_dbg_event_valid,
    output      [7:0]  hw_dbg_event_vector,
    output             hw_dbg_exc_valid,
    output      [7:0]  hw_dbg_exc_vector,
    output             hw_dbg_halted,
    output             hw_dbg_fetch_valid,
    output     [31:0]  hw_dbg_fetch_eip,

    output             triple_fault_reset
);

    // =========================================================================
    // Simulation Plusargs & Architectural State
    // =========================================================================
    logic cache_off_sim = 1'b0;
    logic x87_off_sim   = 1'b0;
    // synthesis translate_off
    initial begin
        if ($test$plusargs("cache_off"))     cache_off_sim = 1'b1;
        if ($test$plusargs("z486_x87_off"))  x87_off_sim   = 1'b1;
    end
    // synthesis translate_on

    logic x87_off_lat;
    logic x87_off_lat_set;
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            x87_off_lat     <= 1'b0;
            x87_off_lat_set <= 1'b0;
        end else if (!x87_off_lat_set) begin
            x87_off_lat     <= x87_off_req || x87_off_sim;
            x87_off_lat_set <= 1'b1;
        end
    end
    wire x87_off = (x87_off_lat_set ? x87_off_lat : x87_off_req) || x87_off_sim;

    reg [31:0] gpr [0:7];
    // Stage-W Architectural GPR Writeback Registers (24-bit 1-hot lane mask w0_m_r -> 1-LUT gm[] bypass, -2.0ns!)
    (* maxfan = 12 *) reg w0_v_r;
    (* preserve *) reg    w0_v_ga_r, w0_v_gb_r;
    reg  [2:0] w0_idx_r;
    reg  [2:0] w0_lanes_r;
    reg  [2:0] w0_vl_r;
    reg [23:0] w0_m_r;
    // Prevent Quartus retiming a2_ea_sp_term32_w across w0_val_r (kills -5.734ns S03 #12) + dedicated EA copy (halves fo=30 -> 15!)
    (* preserve, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) reg [31:0] w0_val_r;
    (* preserve, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) reg [31:0] w0_val_ea_r;
    reg        ex_is_sp_ld_pr_uop_r, ex_is_cmps_es_uop_r, ex_is_cmps_ds_uop_r;
    reg  [4:0] ecx_neg5_r;
    reg        ecx_lo5_z_r, ecx_lo5_1_r;
    (* preserve *) reg [1:0] ex_fsh_sz_r;
    reg [31:0] EIP;
    reg [31:0] EFLAGS;
    reg        fres_v_r;
    (* preserve *) reg fres_v_cc_r; // Dedicated fanout-1 copy for ex_mar_cc_true (kills fres_v_r -> m_valid_r S04 #6!)
    reg        fres_sf_r, fres_pf_r;
    reg  [3:0] fres_zlo_r, fres_zhi_r;
    reg        dcache_drained_q;
    reg [31:0] CR0, CR2, CR3;
    reg [31:0] DR03 [0:3];
    reg [31:0] DR6, DR7;
    reg        dr7_any_en_r;

    z486_seg_t segs [0:7];
    reg [31:0] gdtr_base, idtr_base;
    reg [15:0] gdtr_limit, idtr_limit;
    reg [1:0]  cpl;
    reg        halted;
    reg        dbg_first_done;
    reg [31:0] debug_ip;
    reg        triple_fault_r;

    assign triple_fault_reset = triple_fault_r;

    // Architectural GPR view `gm[0..7]` (pure 1-LUT 3-input Stage-W bypass off 1-hot w0_m_r -> cuts 2 LUTs / -2.0ns!)
    logic [31:0] gm [0:7];
    always_comb begin
        for (int i = 0; i < 8; i++) begin
            gm[i][7:0]   = w0_m_r[3*i + 0] ? w0_val_r[7:0]   : gpr[i][7:0];
            gm[i][15:8]  = w0_m_r[3*i + 1] ? w0_val_r[15:8]  : gpr[i][15:8];
            gm[i][31:16] = w0_m_r[3*i + 2] ? w0_val_r[31:16] : gpr[i][31:16];
        end
    end
    // Combinational gpr[1] (ECX) zero/1/2/ge4 flags from pure FFs (keep prevents w0_m_r[3/4] resyn into 8b cmp -> -2.5ns S02 #1!)
    (* keep *) wire gpr1_lo8_z_w   = (gpr[1][7:0]   == 8'd0);
    (* keep *) wire gpr1_lo8_1_w   = (gpr[1][7:0]   == 8'd1);
    (* keep *) wire gpr1_lo8_2_w   = (gpr[1][7:0]   == 8'd2);
    wire            gpr1_lo8_ge4_w = (gpr[1][7:2]   != 6'd0);
    (* keep *) wire gpr1_b1_z_w    = (gpr[1][15:8]  == 8'd0);
    (* keep *) wire gpr1_hi16_z_w  = (gpr[1][31:26] == 6'd0) && (gpr[1][25:20] == 6'd0) && (gpr[1][19:16] == 4'd0);

    (* keep *) wire w0_lo8_z_c     = (w0_val_r[7:0]   == 8'd0);
    (* keep *) wire w0_lo8_1_c     = (w0_val_r[7:0]   == 8'd1);
    (* keep *) wire w0_lo8_2_c     = (w0_val_r[7:0]   == 8'd2);
    wire            w0_lo8_ge4_c   = (w0_val_r[7:2]   != 6'd0);
    (* keep *) wire w0_b1_z_c      = (w0_val_r[15:8]  == 8'd0);
    (* keep *) wire w0_hi16_z_c    = (w0_val_r[31:26] == 6'd0) && (w0_val_r[25:20] == 6'd0) && (w0_val_r[19:16] == 4'd0);

    wire ecx_lo8_z_w   = w0_m_r[3] ? w0_lo8_z_c   : gpr1_lo8_z_w;
    wire ecx_lo8_1_w   = w0_m_r[3] ? w0_lo8_1_c   : gpr1_lo8_1_w;
    wire ecx_lo8_2_w   = w0_m_r[3] ? w0_lo8_2_c   : gpr1_lo8_2_w;
    wire ecx_lo8_ge4_w = w0_m_r[3] ? w0_lo8_ge4_c : gpr1_lo8_ge4_w;
    wire ecx_b1_z_w    = w0_m_r[4] ? w0_b1_z_c    : gpr1_b1_z_w;
    wire ecxhi_z_w     = w0_m_r[5] ? w0_hi16_z_c  : gpr1_hi16_z_w;

    wire ecx16_z_w      = ecx_lo8_z_w && ecx_b1_z_w;
    wire ecx16_1_w      = ecx_lo8_1_w && ecx_b1_z_w;
    wire ecx16_2_w      = ecx_lo8_2_w && ecx_b1_z_w;

    // Pre-registered 10-FF lazy ZF/SF/PF (4-bit nibble ZF FFs -> 1-LUT after funnel shifter, -3.3ns!)
    wire zf_lazy_w = (&fres_zlo_r) && (&fres_zhi_r);
    wire sf_lazy_w = fres_sf_r;
    wire pf_lazy_w = fres_pf_r;
    wire [31:0] eflags_arch = fres_v_r
                            ? ((EFLAGS & ~32'h0000_00C4) |
                               (zf_lazy_w ? 32'h0000_0040 : 32'd0) |
                               (sf_lazy_w ? 32'h0000_0080 : 32'd0) |
                               (pf_lazy_w ? 32'h0000_0004 : 32'd0))
                            : EFLAGS;

    // Public named aliases for testbenches / cosim / hw_dbg
    wire [31:0] EAX = gm[0];
    wire [31:0] ECX = gm[1];
    wire [31:0] EDX = gm[2];
    wire [31:0] EBX = gm[3];
    wire [31:0] ESP = gm[4];
    wire [31:0] EBP = gm[5];
    wire [31:0] ESI = gm[6];
    wire [31:0] EDI = gm[7];

    wire [15:0] ES   = segs[ZSEG_ES].sel;
    wire [15:0] CS   = segs[ZSEG_CS].sel;
    wire [15:0] SS   = segs[ZSEG_SS].sel;
    wire [15:0] DS   = segs[ZSEG_DS].sel;
    wire [15:0] FS   = segs[ZSEG_FS].sel;
    wire [15:0] GS   = segs[ZSEG_GS].sel;
    wire [15:0] TR   = segs[ZSEG_TR].sel;
    wire [15:0] LDTR = segs[ZSEG_LDTR].sel;

    wire pe = CR0[0];
    wire vm = pe && EFLAGS[EFL_BIT_VM];
    // Registered mode flags for D2 decode fault checks (any CR0.PE / EFLAGS.VM / CPL change flushes pipeline >= 1 cycle!):
    // 100% severs CR0[0] & EFLAGS[VM] from iq_non_bp_fault -> ag_to_e_fault_fire -> ex_cs_meip_blk_r / CR2 (-90 ns TNS!).
    (* preserve *) reg pe_novm_r;
    (* preserve *) reg pm_not_cpl0_r;

    assign dbg_CS      = CS;
    assign dbg_EIP     = EIP;
    assign dbg_CS_base = segs[ZSEG_CS].base;
    assign dbg_pe      = pe;
    assign dbg_vm      = vm;

    wire [31:0] cs_limit = z486_seg_byte_limit(segs[ZSEG_CS]);
    wire [31:0] eflags_fwd = eflags_arch;

    // Microarchitectural scratch & explicit rollback shadow registers
    reg [31:0] t [0:5];
    reg        t0_is_zero_r;
    reg [31:0] tmpa;
    reg [15:0] tmp_sel;
    reg [31:0] desc_lo, desc_hi, desc_lin_addr;
    reg        prot_alt, prot_alt2;
    reg        inhibit_irq, inhibit_tf;
    reg        nmi_prev, nmi_latched, nmi_blocked;
    wire       nmi_pend_now = nmi_latched || (nmi && !nmi_prev);

    reg [31:0] macro_eip;
    reg [31:0] esp0, esi0, edi0, ecx0;
    reg        rep_active;
    reg        trap_armed;
    reg        branched_this_insn;

    // Pipeline & Sequencer state
    typedef enum logic [3:0] {
        EX_IDLE       = 4'd0,
        EX_MSROM_LAT  = 4'd1,
        EX_RUN        = 4'd2,
        EX_RMW_PROBE  = 4'd3,
        EX_AUTH_RD    = 4'd4,
        EX_EXEC_CORE  = 4'd5,
        EX_AAM_DIV    = 4'd6,
        EX_PRI_WR     = 4'd7,
        EX_SEC_WR     = 4'd8,
        EX_SEC_WAIT   = 4'd9,
        EX_SIDE_WAIT  = 4'd10,
        EX_X87_WAIT   = 4'd11,
        EX_PM_WAIT    = 4'd12,
        EX_INTA_WAIT  = 4'd13,
        EX_WBINVD_DRN = 4'd14,
        EX_MSROM_ADDR = 4'd15
    } ex_state_t;

    (* maxfan = 32 *) ex_state_t ex_state;
    // synthesis translate_off
    ex_state_t ex_state_ref_r;
    // synthesis translate_on
    // Shared predecoded micro-op bundle passed identically across A2 (`cand_dec`), Stage M (`m_r.dec`), and Stage E (`ex_dec_r`)
    typedef struct packed {
        logic [1:0]  sz, wb_sz, sa_sz;
        logic        sa_gpr, sa_mem, sa_meip, sa_hi8;
        logic [2:0]  sa_sel, sa_sub;
        logic        sb_hi8;
        logic [2:0]  sb_idx, sb_sub;
        logic [1:0]  sb_sel;
        logic [3:0]  bytes;
        logic        is_x87_prep_st;
        logic        x87_is_cmd_reg, x87_is_pop, x87_is_fnstsw, x87_is_m32;
        logic        x87_is_st32, x87_nonwaiting, x87_updates_ptrs, x87_has_mem;
        logic [2:0]  x87_qkind;
        logic [7:0]  wb_non_ptr_mask;
        logic        sec_xchg_v, sec_xchg_hi8, is_mul_edx;
        logic [2:0]  sec_xchg_idx;
        logic [2:0]  dst_idx;
        logic        is_lea, is_latch_wb, is_fast_shift, is_eu2_op, eu2_run_ok, is_x87_op, is_pm_op, is_aam_op, is_wbinvd, is_multi_ex;
        logic        has_sec_wr, is_br_op, seg_or_sys_op, jcc_dec_ecx_base, sec_is_st_ea, sec_is_st_edi, is_flags_ctl, is_mov_to_dr;
        logic        ucond_is_ecx;
        logic [2:0]  ucond_ecx_mode;
        logic        br_is_rel_ok, br_is_pri_ok, br_is_jcc_rel, br_is_ret_near;
        logic        run_fast_ret_nost, run_fast_ret_st;
        logic        core_fast_ret_nost, core_fast_ret_st;
        logic        is_alu_op, fast_use_alu;
        logic [1:0]  fast_nonalu_sel;
        logic [2:0]  latch_res_sel;
        logic [3:0]  cold_sys_sel;
        logic        fsh_cnt_one, fsh_right, fsh_rot, fsh_shxd, fsh_sar, fsh_use_cl, fsh_rcl_rcr;
        logic [1:0]  lea_scale;
        logic        lea_bs_en, lea_ix_en;
        logic [4:0]  fsh_imm_rcnt;
        logic [1:0]  fsh_hi_sel, fsh_lo_sel;
        logic        fsh_lo_hi8, fsh_lo_hi16;
        logic        fast_st_is_sb, fast_st_is_call, fast_st_is_setcc;
        logic [5:0]  eff_op;
        logic        alu_is_sub, alu_use_cf, alu_is_arith, is_cmpxchg;
        logic [3:0]  alu_na_sel;
        logic [1:0]  bt_op;
        logic        seg_lin;
        logic [2:0]  eff_seg;
        logic        is_load_mem, is_store_mem, is_only_st, is_rmw, is_io_mem, is_probe_w;
        logic        is_pure_load, is_load_to_sec, dst_hi8, is_rsb_keep_br;
        logic        fsh_cf_zero;
        logic [4:0]  fsh_cf_idx;
        logic [2:0]  load_fmt;
        logic [2:0]  mv_vipt_fmt;
        logic [2:0]  mv_auth_fmt;
        logic        adv_esi, adv_edi, modifies_esp;
        logic [1:0]  esp_mode;
        logic [4:0]  sp_step5;
        logic        is_ret_imm;
    } z486_uop_dec_t;

    function automatic z486_uop_dec_t z486_uop_dec_rst_fn();
        z486_uop_dec_t d;
        begin
            d        = '0;
            d.sz     = 2'd2;
            d.wb_sz  = 2'd2;
            d.sa_sz  = 2'd2;
            d.sa_sel = 3'd2;
            d.sb_sel = 2'd1;
            d.bytes  = 4'd4;
            d.eff_op = OP_NOP;
            z486_uop_dec_rst_fn = d;
        end
    endfunction

    function automatic logic [23:0] calc_pwh0_fn(
        input z486_uop_t  u,
        input logic       dst_gpr,
        input logic [2:0] dst_idx,
        input logic       dst_hi8,
        input logic [1:0] wb_sz
    );
        logic [23:0] pwh0;
        logic [2:0]  lane_m;
        begin
            pwh0 = 24'd0;
            if ((u.dst != REG_NONE) && (u.mem_op != MEM_RMW) && dst_gpr) begin
                lane_m = dst_hi8 ? 3'b010 : ((wb_sz == 2'd0) ? 3'b001 : ((wb_sz == 2'd1) ? 3'b011 : 3'b111));
                for (int j = 0; j < 8; j++) begin
                    if (dst_idx == j[2:0]) pwh0[3*j +: 3] = lane_m;
                end
            end
            calc_pwh0_fn = pwh0;
        end
    endfunction

    function automatic logic [23:0] calc_sec_pwh1_fn(
        input logic       sec_xchg_v,
        input logic [2:0] sec_xchg_idx,
        input logic       sec_xchg_hi8,
        input logic [1:0] wb_sz
    );
        logic [23:0] pwh1;
        logic [2:0]  lane_m;
        begin
            pwh1 = 24'd0;
            if (sec_xchg_v) begin
                lane_m = sec_xchg_hi8 ? 3'b010 : ((wb_sz == 2'd0) ? 3'b001 : ((wb_sz == 2'd1) ? 3'b011 : 3'b111));
                for (int j = 0; j < 8; j++) begin
                    if (sec_xchg_idx == j[2:0]) pwh1[3*j +: 3] = lane_m;
                end
            end
            calc_sec_pwh1_fn = pwh1;
        end
    endfunction

    z486_mar_t      ex_mar;
    z486_uop_t      ex_uop;
    z486_uop_dec_t  ex_dec_r;
    (* maxfan = 16 *) reg [3:0] ex_cold_sys_sel_r;
    (* preserve, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) reg [2:0] ex_mv_vipt_fmt_r;
    reg [7:0]   ex_ms_ea_gmask_r;
    (* maxfan = 16 *) reg [2:0] ex_sa_idx_r;
    reg [31:0]  ex_next_eip_raw_r;
    reg [26:0]  ex_cs_meip_blk_r;
    reg [23:0]  ex_meip_blk256_p1_r;
    reg         cs_limit_max_r, cs_limit_ge64k_r;
    reg [31:0]  cs_limit_r;
    reg         gpr4_hi14_all1_r, gpr4_wr_prev_r;
    reg [3:0]   ex_vipt_bytes_r;
    reg [23:0]  ex_dst_pwh0_r;
    reg [23:0]  ex_sec_pwh1_r;
    reg         ex_in_msrom;
    reg         ex_first_uop;
    reg [10:0]  cur_uip = 11'd0, call_uip = 11'd0;
    reg         ex_pred_taken;
    reg [1:0]   ex_pred_ctr;
    reg [11:0]  ex_pred_pht_idx;
    reg [31:0]  ex_pred_tgt;
    reg [1:0]   ex_rsb_sp;
    reg [2:0]   ex_rsb_cnt;
    reg         ex_vipt_launched;
    reg         ex_vipt_match_r;
    reg         ex_x87_reg_ok_r, ex_x87_fnstsw_ok_r;
    reg [15:0]  ex_x87_sw_r;
    reg         ex_x87_fast_m32_ok_r, ex_x87_fast_st32_ok_r;
    reg  [1:0]  ex_side_mul_cnt_r;
    (* maxfan = 8 *) reg use_ms_cand_r;
    reg [31:0]  ex_mem_off_r;
    (* maxfan = 16, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) reg [31:0] ex_mem_lin_r;
    reg [31:0]  ex_ms_ea_off_r;
    reg [31:0]  ex_ms_ea_lin_r;
    reg [31:0]  ex_ms_def_base_r;
    (* altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) reg [31:0]  ex_ga_pref_r;
    (* altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) reg [31:0]  ex_gb_pref_r;
    (* maxfan = 16 *) reg [2:0] ex_vipt_seg_r;
    reg [13:0]  ex_vipt_ssel_hi_r;
    reg [15:0]  ex_vipt_sflags_r;
    reg [31:0]  ex_vipt_slim_eff_r;
    reg         ex_vipt_slim_pgoff_ok_r;
    (* preserve *) reg signed [5:0] ex_sp_delta_r;
    (* maxfan = 16 *) reg [2:0] ex_sb_idx_r;

    // Zero-cost combinational aliases preserving EX datapath & waveform signal names
    wire [1:0]  ex_sz_r = ex_dec_r.sz, ex_wb_sz_r = ex_dec_r.wb_sz, ex_sa_sz_r = ex_dec_r.sa_sz, ex_sb_sel_r = ex_dec_r.sb_sel;
    wire        ex_sa_gpr_r = ex_dec_r.sa_gpr, ex_sa_hi8_r = ex_dec_r.sa_hi8, ex_sa_mem_r = ex_dec_r.sa_mem, ex_sa_meip_r = ex_dec_r.sa_meip;
    wire [2:0]  ex_sa_sel_r = ex_dec_r.sa_sel, ex_sa_sub_r = ex_dec_r.sa_sub;
    wire        ex_sb_hi8_r = ex_dec_r.sb_hi8;
    wire [2:0]  ex_sb_sub_r = ex_dec_r.sb_sub, ex_eff_seg_r = ex_dec_r.eff_seg, ex_load_fmt_r = ex_dec_r.load_fmt;
    wire [3:0]  ex_bytes_r = ex_dec_r.bytes;
    wire        ex_is_x87_prep_st_r = ex_dec_r.is_x87_prep_st, ex_x87_is_cmd_reg_r = ex_dec_r.x87_is_cmd_reg;
    wire        ex_x87_is_pop_r = ex_dec_r.x87_is_pop, ex_x87_is_fnstsw_r = ex_dec_r.x87_is_fnstsw, ex_x87_is_m32_r = ex_dec_r.x87_is_m32;
    wire        ex_x87_is_st32_r = ex_dec_r.x87_is_st32;
    wire [7:0]  ex_wb_non_ptr_mask_r = ex_dec_r.wb_non_ptr_mask;
    wire [2:0]  ex_dst_idx_r         = ex_dec_r.dst_idx;
    wire        ex_is_latch_wb_r = ex_dec_r.is_latch_wb, ex_is_fast_shift_r = ex_dec_r.is_fast_shift;
    wire        ex_is_eu2_op_r = ex_dec_r.is_eu2_op, ex_is_pm_op_r = ex_dec_r.is_pm_op, ex_is_aam_op_r = ex_dec_r.is_aam_op, ex_is_multi_ex_r = ex_dec_r.is_multi_ex;
    (* maxfan = 24 *) wire ex_has_sec_wr_r = ex_dec_r.has_sec_wr;
    wire        ex_is_br_op_r = ex_dec_r.is_br_op, ex_seg_or_sys_op_r = ex_dec_r.seg_or_sys_op;
    wire        ex_fsh_cnt_one_r = ex_dec_r.fsh_cnt_one;
    wire        ex_fsh_right_r = ex_dec_r.fsh_right, ex_fsh_rot_r = ex_dec_r.fsh_rot;
    wire        ex_fsh_shxd_r = ex_dec_r.fsh_shxd, ex_fsh_sar_r = ex_dec_r.fsh_sar, ex_fsh_use_cl_r = ex_dec_r.fsh_use_cl;
    wire [1:0]  ex_fsh_hi_sel_r = ex_dec_r.fsh_hi_sel, ex_fsh_lo_sel_r = ex_dec_r.fsh_lo_sel;
    wire [5:0]  ex_eff_op_r = ex_dec_r.eff_op;
    wire        ex_alu_is_sub_r = ex_dec_r.alu_is_sub, ex_alu_use_cf_r = ex_dec_r.alu_use_cf, ex_is_cmpxchg_r = ex_dec_r.is_cmpxchg;
    wire        ex_is_load_mem_r = ex_dec_r.is_load_mem, ex_is_store_mem_r = ex_dec_r.is_store_mem, ex_is_pure_load_r = ex_dec_r.is_pure_load, ex_is_lea_r = ex_dec_r.is_lea;
    wire        ex_dst_hi8_r = ex_dec_r.dst_hi8, ex_seg_lin_r = ex_dec_r.seg_lin;
    wire        ex_adv_esi_r = ex_dec_r.adv_esi, ex_adv_edi_r = ex_dec_r.adv_edi;
    wire [31:0] ex_rel_tgt_r = ex_pred_tgt;
    // Stage-E 33-bit carry-chain CS limit check + REGISTERED 1-bit ex_rel_pred_eq_r (kills 3-LUT Equal18 -> ex_state -3.4ns!)
    wire [32:0] ex_rel_lim_sub_w = {1'b0, cs_limit_r} - {1'b0, ex_rel_tgt_r};
    wire        ex_rel_fault_r   = !cs_limit_max_r && ex_rel_lim_sub_w[32];
    reg         ex_rel_pred_eq_r;
    // synthesis translate_off
    reg [31:0]  dbg_m_pred_tgt_r, dbg_m_rel_tgt_r, dbg_ex_pred_tgt_r, dbg_ex_rel_tgt_r;
    // synthesis translate_on

    (* preserve *) reg [31:0] mem_val_r;
    reg [31:0] mem_val_hi_r;
    reg [31:0]  pri_res_r;
    reg         ex_sec_from_mem_r;
    reg         pri_sup_wb_r;
    reg         pri_br_res_r, pri_br_taken_r, pri_br_tgt_eq_r;
    reg [31:0]  pri_br_tgt_r;
    reg         pri_fault_r, pri_fherr_r, pri_abs_chk_r;
    reg [7:0]   pri_fvec_r;
    reg         cs_changed_r, cs32_now_r, tlb_inv_q;
    (* preserve *) reg [15:0] ss_base_hi_p1_r;
    reg         bp_chk_done_r, bp_chk_lin_v_r;
    (* preserve *) reg bp_chk_any_hit_r;
    reg [3:0]   bp_chk_hit_r;
    reg [31:0]  bp_chk_lin_r;

    // Dedicated Stage A1 (`A1 -> A2 -> M -> E -> W`) & Stage M pipeline registers
    typedef struct packed {
        z486_mar_t         mar;
        z486_uop_t         uop;
        logic [5:0]        disp_attr;
        logic [2:0]        rep_slot;
        logic              is_rep_str;
        logic              is_msrom;
        logic [2:0]        fast_amode;
        logic [2:0]        vseg_idx;
        logic              fast_is_edi;
        logic              fast_use_ea;
        logic              fast_use_stk;
        logic [1:0]        fast_csab_sel;
        logic [1:0]        fast_csac_sel;
        logic              fast_is_push;
        logic              fast_is_leave;
        logic              fast_is_pop_mem;
        logic              fast_uses_vipt;
        logic              fast_is_ld_or_rmw;
        logic              lea_bs_en, lea_ix_en;
        logic [2:0]        lea_bs_idx, lea_ix_idx;
        logic [1:0]        lea_scale;
        logic [7:0]        addr_gmask;
        logic [7:0]        ea_gmask;
        logic [7:0]        wb_non_ptr_mask;
        logic [7:0]        agi_gpr_mask;
        logic              modifies_esp;
        logic              blocks_a1;
        logic signed [5:0] sp_delta_raw;
        logic [31:0]       ea_off32;
        logic [18:0]       ea_sp_term19;
        logic              ea_w0_en;
        logic [1:0]        ea_fwd_sz;
        logic [1:0]        ea_w0_sc;
        logic [31:0]       def_base;
        logic [31:0]       macro_eip;
        logic [31:0]       next_eip_raw;
        logic [31:0]       rel_tgt;
        logic [1:0]        fetch_fkind;
        logic [2:0]        fetch_pfcode;
        logic              non_bp_fault;
        logic              fault_herr;
        logic [7:0]        fault_vec;
        logic [15:0]       fault_err;
        logic              pred_taken;
        logic [1:0]        pred_ctr;
        logic [11:0]       pred_pht_idx;
        logic [31:0]       pred_tgt;
        logic [1:0]        rsb_sp;
        logic [2:0]        rsb_cnt;
        logic              fused_v;
        logic [3:0]        fused_cc;
        logic [2:0]        fused_len0;
    } z486_a1_pipe_t;

    (* maxfan = 32 *) reg a1_valid_r;
    z486_a1_pipe_t a1_r;

    typedef struct packed {
        z486_mar_t         mar;
        z486_uop_t         uop;
        z486_uop_dec_t     dec;
        logic [31:0]       macro_eip;
        logic              inhibit_irq;
        logic              blocks_a2;
        logic              pred_taken;
        logic [1:0]        pred_ctr;
        logic [11:0]       pred_pht_idx;
        logic [31:0]       aux_tgt32;
        logic [1:0]        rsb_sp;
        logic [2:0]        rsb_cnt;
        logic              fused_v;
        logic [3:0]        fused_cc;
        logic [2:0]        fused_len0;
        logic [2:0]        sa_idx, dst_idx;
        logic              dst_gpr;
        logic [3:0]        vipt_bytes;
        logic [3:0]        res_be;
        logic [7:0]        agi_gpr_mask;
        logic signed [5:0] sp_delta, e_sp_delta;
        logic [31:0]       mem_off;
        logic [31:0]       def_base;
        logic [31:0]       const32;
        logic              const_is_sb;
        logic [31:0]       next_eip_raw;
        logic              rel_pred_eq;
        logic              seg_fault, seg_herr, single_dw, same_page_split;
        logic [7:0]        seg_vec;
        logic [15:0]       seg_err;
    } z486_m_pipe_t;

    (* maxfan = 24 *) reg m_valid_r;
    z486_m_pipe_t m_r;
    (* altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) reg [31:0] m_mem_lin_r;
    (* preserve, maxfan = 8, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) reg [19:0] m_tlb_vpn_r;
    (* preserve, maxfan = 8, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) reg [19:0] ex_tlb_vpn_r;

    reg           m_ld_pr_ok_r;
    reg           e_from_m_r, e_leg_probed_r, e_ld_pr_ok_r, e_m_ld_hit_r, e_m_ld_retry_r, e_m_ld_ws_fwd_r;
    reg           e_st_any_ok_r, e_rd_tlb_ok_r, e_probe_w_ok_r, e_is_vga_r;
    reg           e_st_split_r, e_st_split_hi_r;
    reg  [3:0]    e_split_hi_be_r;
    // Stage-W fast-store commit buffer (1-cycle pure-ALU RMW + W->M STLF + pure-FF l1_cache|w_data_r!)
    reg           ws_valid_r, ws_is_vga_r, ws_prot_or_mmio_r;
    reg [31:0]    ws_phys_r, ws_data_r;
    reg  [3:0]    ws_be_r;
    // M5.4 Macro-Fusion Stage-E & Stage-W branch verification FFs (0 LUTs on Stage-E ALU!)
    reg           ex_fused_v_r;
    reg  [3:0]    ex_fused_cc_r;
    reg  [2:0]    ex_fused_len0_r;
    reg           w_fused_v_r, w_fused_pred_r;
    reg  [3:0]    w_fused_cc_r;
    reg [31:0]    w_fused_alt_eip_r, w_fused_tgt_r, w_fused_br_eip_r, w_fused_jcc_eip_r;
    reg  [1:0]    w_fused_ctr_r;
    reg [11:0]    w_fused_pht_idx_r;
    reg  [1:0]    w_fused_rsb_sp_r;
    reg  [2:0]    w_fused_rsb_cnt_r;
    reg           e_seg_fault_r, e_seg_herr_r;
    reg [7:0]     e_seg_vec_r;
    reg [15:0]    e_seg_err_r;
    reg [31:0]    e_phys_r;
    reg           rep_es_valid_r, rep_es_is_vga_r, rep_es_c12_r;
    reg [19:0]    rep_es_off_hi_r, rep_es_lin_hi_r, rep_es_pfn_r;
    reg           rep_ds_valid_r, rep_ds_c12_r, rep_pipe_r, rep_pfn_diff_r;
    reg           rep_esi_dirty_r;
    (* maxfan = 8 *) reg rep_dw2_r;
    reg           rep_ecx_eq1_r, rep_ecx_eq2_r, rep_ecx_ge3_r, rep_ecx_ge4_r;
    reg           e_res_valid_r;
    (* maxfan = 6, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) reg e_needs_vipt_probe_r;
    (* maxfan = 16, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) reg [31:0] e_res_phys_r;
    (* maxfan = 4 *) reg [2:0] ex_ga_w0_match_r, ex_gb_w0_match_r, ex_ga_w0_lat_r, ex_gb_w0_lat_r;
    (* preserve, maxfan = 12 *) reg signed [4:0] ex_si_delta_r, ex_di_delta_r;
    (* altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) reg   [3:0]   e_res_be_r;
    reg [19:0]    rep_ds_off_hi_r, rep_ds_lin_hi_r, rep_ds_pfn_r;
    reg [12:0]    rep_ds_next_lin_lo_r, rep_ds_next_off_lo_r;
    reg           ss_wr_valid_r, ss_wr_is_vga_r, ss_wr_c12_r;
    reg [19:0]    ss_wr_off_hi_r, ss_wr_pfn_r;
    reg           ea_wr_valid_r, ea_wr_is_vga_r, ea_wr_c12_r;
    reg [2:0]     ea_wr_seg_r;
    reg [19:0]    ea_wr_off_hi_r, ea_wr_pfn_r;

    // BCD AAM/AAD 8-step serial unit registers (replaces Mult0 DSP for AAD!)
    reg [3:0]  aam_cnt;
    reg        aam_is_aad_r;
    reg [7:0]  aam_rem, aam_quo, aam_div;

    // Lifecycle & telemetry strobes
    logic i_issue;
    logic i_first;
    wire  stall = 1'b0;
    logic exc_notify_valid;
    logic [7:0] exc_notify_vec;
    logic [15:0] exc_notify_err;
    logic irq_notify_valid;
    logic [7:0] irq_notify_vec;

    // =========================================================================
    // CPU Throttle
    // =========================================================================
    wire throttle_hold;
    cpu_throttle #(
        .CLOCK_RATE_MHZ(CLOCK_RATE_MHZ)
    ) u_throttle (
        .clk           (clk),
        .reset_n       (reset_n),
        .speed_sel     (cpu_speed_sel),
        .pause_req     (pause_req),
        // Do not include m_valid_r: when throttle_hold stalls M->EX, m_valid_r stays high,
        // which would keep active_cycle asserted forever and prevent debt repayment (#84).
        .active_cycle  ((ex_state != EX_IDLE) && !halted),
        .hold          (throttle_hold),
        .release_cycle (),
        .full_speed    ()
    );

    // =========================================================================
    // Submodule Interconnects
    // =========================================================================
    logic         ex_flush_valid;
    logic [31:0]  ex_flush_eip;
    logic         ex_flush_wait_drain;
    logic         ex_flush_rsb_keep;
    logic [1:0]   ex_flush_rsb_sp;
    logic [2:0]   ex_flush_rsb_cnt;

    logic         ex_br_valid;
    logic [31:0]  ex_br_eip;
    logic         ex_br_taken;
    logic         ex_br_is_ind;
    logic         ex_br_is_cond;
    logic [31:0]  ex_br_tgt;
    logic [1:0]   ex_br_old_ctr;
    logic [11:0]  ex_br_pht_idx;

    logic         smc_wr_valid;
    logic [31:0]  smc_wr_lin;
    wire          smc_hit;
    wire          smc_chain_guard;
    logic         ex_store_page_valid_w;
    reg           smc_pending_r;
    reg           smc_squash_r;

    wire  [5:0]   ibuf_count;
    wire  [31:0]  d1_eip_w;
    wire  [7:0]   ibuf_bytes [0:11];
    wire          ibuf_b0_is_pfx, ibuf_b1_is_pfx, ibuf_b0_is_0f, ibuf_b0_is_66, ibuf_b0_is_67;
    wire          ibuf_b0_is_rel8, ibuf_b1_is_rel8;
    wire          ibuf_b0_mrm0, ibuf_b1_mrm0;
    wire  [2:0]   ibuf_b0_imm0, ibuf_b0_p1, ibuf_b1_imm0, ibuf_b1_p1;
    wire          ibuf_fault_valid;
    wire  [1:0]   ibuf_fault_kind;
    wire  [31:0]  ibuf_pf_lin;
    wire  [2:0]   ibuf_pf_code;
    wire          btb_hit_w, btb_take_w, btb_ind_v_w, rsb_v_w;
    wire  [1:0]   btb_ctr_w;
    wire  [1:0]   rsb_sp_w;
    wire [11:0]   btb_pht_idx_w;
    wire  [2:0]   rsb_cnt_w;
    wire  [31:0]  btb_ind_tgt_w, rsb_tgt_w;

    wire          d1_consume_valid;
    wire  [3:0]   d1_consume_len;
    wire          d1_redirect_valid;
    wire  [31:0]  d1_redirect_eip;
    wire  [11:0]  d1_redirect_lane12;
    wire          d1_cond_br_valid;
    wire          d1_cond_br_taken;
    wire          d1_back_ok;
    wire  [4:0]   d1_back_dist5;
    wire          d1_fwd_ok;
    wire  [4:0]   d1_fwd_dist5;
    wire          d1_rsb_push, d1_rsb_pop, d1_no_acc_pfx;
    wire  [31:0]  d1_rsb_push_eip;

    wire          disp_rom_ce;
    wire  [9:0]   disp_op_addr;
    wire  [8:0]   disp_grp_addr;
    wire  [79:0]  disp_op_uop, disp_grp_uop;
    wire  [5:0]   disp_op_attr, disp_grp_attr;
    wire  [2:0]   disp_op_rep;

    logic         uc_ce_a;
    logic [8:0]   uc_addr_a;
    wire  [79:0]  uc_q_a;

    wire          d2_valid;
    z486_mar_t   d2_mar;
    z486_ea_ctl_t d2_ea_ctl_in;
    wire  [2:0]   d2_fast_amode_in;
    wire          d2_fast_is_push_in;
    wire          d2_fast_is_leave_in;
    wire          d2_fast_is_pop_mem_in;
    wire          d2_fast_uses_vipt_in;
    wire          d2_fast_uses_addr_in;
    wire [7:0]    d2_addr_gmask_in;
    wire [7:0]    d2_ea_gmask_in;
    wire          d2_fast_is_br_op_in;
    wire  [31:0]  d2_macro_eip;
    wire  [1:0]   d2_fetch_fkind;
    wire  [2:0]   d2_fetch_pfcode;
    wire          d2_pred_taken;
    wire  [1:0]   d2_pred_ctr;
    wire  [11:0]  d2_pred_pht_idx;
    wire  [31:0]  d2_pred_tgt;
    wire  [1:0]   d2_rsb_sp;
    wire  [2:0]   d2_rsb_cnt;
    wire          d2_fused_v;
    wire  [3:0]   d2_fused_cc;
    wire  [31:0]  d2_fused_rel;
    wire  [2:0]   d2_fused_len0;
    logic         d2_ready;

    wire          pf_ic_req, pf_ic_accepted, pf_ic_done, pf_ic_pfault;
    wire  [31:0]  pf_ic_lin;
    wire  [2:0]   pf_ic_pfcode;
    wire  [127:0] pf_ic_line;

    // Memory & MMU Arbitrator wires
    wire          dcache_req_valid;
    wire  [31:0]  dcache_req_phys_addr_raw;
    wire  [11:0]  dcache_req_preread_offset;
    wire          dcache_req_preread_priority;
    wire          dcache_req_write;
    wire  [3:0]   dcache_req_be;
    wire  [31:0]  dcache_req_wdata, dcache_direct_wdata;
    wire          dcache_req_is_io, dcache_req_is_inta, dcache_req_is_vga_mem;
    wire          dcache_req_accepted, dcache_req_complete, dcache_read_complete;
    wire  [31:0]  dcache_rdata;

    wire          fast_store_valid, fast_store_accepted, dcache_wr_ready, dcache_fill_store_ok;
    wire  [31:0]  fast_store_phys_addr_raw, fast_store_wdata;
    wire  [3:0]   fast_store_be;

    wire          dcache_vipt_probe_valid, dcache_vipt_probe_ready, dcache_vipt_probe_accepted;
    wire  [11:0]  dcache_vipt_probe_offset;
    wire          dcache_vipt_resolve_valid, dcache_vipt_resolve_hit, dcache_vipt_resolve_retry, dcache_e_vipt_hit, dcache_e_vipt_retry;
    wire  [31:0]  dcache_vipt_resolve_phys_addr_raw, dcache_vipt_resolve_data, dcache_vipt_resolve_data_hi;
    wire  [31:0]  dcache_vipt_d01, dcache_vipt_d23, dcache_vipt_stlf_data;
    wire          dcache_vipt_stlf_hit;
    wire   [3:0]  dcache_vipt_resolve_be;

    wire          icache_req_valid, icache_req_accepted, icache_req_complete;
    wire  [31:0]  icache_req_phys_addr_raw;
    wire  [127:0] icache_rdata;
    wire          walk_biu_pending;
    wire          dcache_stores_drained;

    // =========================================================================
    // Prefetch + BTB + RSB (`z486_btb_pf`)
    // =========================================================================
    reg pf_hold_r, x87_st_commit_r;
    z486_btb_pf prefetch_inst (
        .clk                 (clk),
        .reset_n             (reset_n),
        .cs_base             (segs[ZSEG_CS].base),
        .cs_limit            (cs_limit),
        .cs_changed          (cs_changed_r),
        .pf_hold             (pf_hold_r),
        .ex_flush_valid      (ex_flush_valid),
        .ex_flush_eip        (ex_flush_eip),
        .ex_flush_wait_drain (ex_flush_wait_drain),
        .ex_flush_rsb_keep   (ex_flush_rsb_keep),
        .ex_flush_rsb_sp     (ex_flush_rsb_sp),
        .ex_flush_rsb_cnt    (ex_flush_rsb_cnt),
        .stores_drained      (dcache_drained_q),
        .ex_br_valid         (ex_br_valid),
        .ex_br_eip           (ex_br_eip),
        .ex_br_taken         (ex_br_taken),
        .ex_br_is_ind        (ex_br_is_ind),
        .ex_br_is_cond       (ex_br_is_cond),
        .ex_br_tgt           (ex_br_tgt),
        .ex_br_old_ctr       (ex_br_old_ctr),
        .ex_br_pht_idx       (ex_br_pht_idx),
        .d1_consume_valid    (d1_consume_valid),
        .d1_consume_len      (d1_consume_len),
        .d1_redirect_valid   (d1_redirect_valid),
        .d1_redirect_eip     (d1_redirect_eip),
        .d1_redirect_lane12  (d1_redirect_lane12),
        .d1_back_ok          (d1_back_ok),
        .d1_back_dist5       (d1_back_dist5),
        .d1_fwd_ok           (d1_fwd_ok),
        .d1_fwd_dist5        (d1_fwd_dist5),
        .d1_cond_br_valid    (d1_cond_br_valid),
        .d1_cond_br_taken    (d1_cond_br_taken),
        .d1_rsb_push         (d1_rsb_push),
        .d1_rsb_push_eip     (d1_rsb_push_eip),
        .d1_rsb_pop          (d1_rsb_pop),
        .d1_no_acc_pfx       (d1_no_acc_pfx),
        .smc_wr_valid        (smc_wr_valid),
        .smc_wr_lin          (smc_wr_lin),
        .ic_loop_inv         (snoop_valid || tlb_inv_q || x87_st_commit_r),
        .smc_hit_out         (smc_hit),
        .ex_store_blk_valid  (ex_store_page_valid_w),
        .ex_store_blk_in     (ex_mem_lin_r[31:6]),
        .smc_chain_guard_out (smc_chain_guard),
        .ibuf_count          (ibuf_count),
        .d1_eip_out          (d1_eip_w),
        .ibuf_bytes          (ibuf_bytes),
        .ibuf_b0_is_pfx      (ibuf_b0_is_pfx),
        .ibuf_b1_is_pfx      (ibuf_b1_is_pfx),
        .ibuf_b0_is_rel8     (ibuf_b0_is_rel8),
        .ibuf_b1_is_rel8     (ibuf_b1_is_rel8),
        .ibuf_b0_is_0f       (ibuf_b0_is_0f),
        .ibuf_b0_is_66       (ibuf_b0_is_66),
        .ibuf_b0_is_67       (ibuf_b0_is_67),
        .ibuf_b0_mrm0        (ibuf_b0_mrm0),
        .ibuf_b0_imm0        (ibuf_b0_imm0),
        .ibuf_b0_p1          (ibuf_b0_p1),
        .ibuf_b1_mrm0        (ibuf_b1_mrm0),
        .ibuf_b1_imm0        (ibuf_b1_imm0),
        .ibuf_b1_p1          (ibuf_b1_p1),
        .ibuf_fault_valid    (ibuf_fault_valid),
        .ibuf_fault_kind     (ibuf_fault_kind),
        .ibuf_pf_lin         (ibuf_pf_lin),
        .ibuf_pf_code        (ibuf_pf_code),
        .btb_hit_out         (btb_hit_w),
        .btb_take_out        (btb_take_w),
        .btb_ctr_out         (btb_ctr_w),
        .btb_pht_idx_out     (btb_pht_idx_w),
        .btb_ind_valid_out   (btb_ind_v_w),
        .btb_ind_tgt_out     (btb_ind_tgt_w),
        .rsb_valid_out       (rsb_v_w),
        .rsb_tgt_out         (rsb_tgt_w),
        .rsb_sp_out          (rsb_sp_w),
        .rsb_cnt_out         (rsb_cnt_w),
        .pf_ic_req           (pf_ic_req),
        .pf_ic_lin           (pf_ic_lin),
        .pf_ic_accepted      (pf_ic_accepted),
        .pf_ic_done          (pf_ic_done),
        .pf_ic_pfault        (pf_ic_pfault),
        .pf_ic_pfcode        (pf_ic_pfcode),
        .pf_ic_line          (pf_ic_line)
    );

    // =========================================================================
    // D1 Byte Decoder (`z486_decoder`) & Synchronous M10K ROMs (`z486_roms`)
    // =========================================================================
    z486_decoder decoder_inst (
        .clk               (clk),
        .reset_n           (reset_n),
        .pe                (pe),
        .vm                (vm),
        .cs_db             (segs[ZSEG_CS].flags[7]),
        .cs_base_lo12      (segs[ZSEG_CS].base[11:0]),
        .flush             (ex_flush_valid),
        .d2_ready          (d2_ready),
        .halt_fetch        (halted),
        .fuse_en_in        (1'b0), // A/B test macro-fusion OFF
        .ibuf_count        (ibuf_count),
        .d1_eip_in         (d1_eip_w),
        .ibuf_bytes        (ibuf_bytes),
        .ibuf_b0_is_pfx    (ibuf_b0_is_pfx),
        .ibuf_b1_is_pfx    (ibuf_b1_is_pfx),
        .ibuf_b0_is_rel8   (ibuf_b0_is_rel8),
        .ibuf_b1_is_rel8   (ibuf_b1_is_rel8),
        .ibuf_b0_is_0f     (ibuf_b0_is_0f),
        .ibuf_b0_is_66     (ibuf_b0_is_66),
        .ibuf_b0_is_67     (ibuf_b0_is_67),
        .ibuf_b0_mrm0      (ibuf_b0_mrm0),
        .ibuf_b0_imm0      (ibuf_b0_imm0),
        .ibuf_b0_p1        (ibuf_b0_p1),
        .ibuf_b1_mrm0      (ibuf_b1_mrm0),
        .ibuf_b1_imm0      (ibuf_b1_imm0),
        .ibuf_b1_p1        (ibuf_b1_p1),
        .ibuf_fault_valid  (ibuf_fault_valid),
        .ibuf_fault_kind   (ibuf_fault_kind),
        .ibuf_pf_code      (ibuf_pf_code),
        .btb_hit_in        (btb_hit_w),
        .btb_take_in       (btb_take_w),
        .btb_ctr_in        (btb_ctr_w),
        .btb_pht_idx_in    (btb_pht_idx_w),
        .btb_ind_valid_in  (btb_ind_v_w),
        .btb_ind_tgt_in    (btb_ind_tgt_w),
        .rsb_valid_in      (rsb_v_w),
        .rsb_tgt_in        (rsb_tgt_w),
        .rsb_sp_in         (rsb_sp_w),
        .rsb_cnt_in        (rsb_cnt_w),
        .d1_consume_valid  (d1_consume_valid),
        .d1_consume_len    (d1_consume_len),
        .d1_redirect_valid (d1_redirect_valid),
        .d1_redirect_eip   (d1_redirect_eip),
        .d1_redirect_lane12(d1_redirect_lane12),
        .d1_back_ok        (d1_back_ok),
        .d1_back_dist5     (d1_back_dist5),
        .d1_fwd_ok         (d1_fwd_ok),
        .d1_fwd_dist5      (d1_fwd_dist5),
        .d1_cond_br_valid  (d1_cond_br_valid),
        .d1_cond_br_taken  (d1_cond_br_taken),
        .d1_rsb_push       (d1_rsb_push),
        .d1_rsb_push_eip   (d1_rsb_push_eip),
        .d1_rsb_pop        (d1_rsb_pop),
        .d1_no_acc_pfx     (d1_no_acc_pfx),
        .disp_rom_ce       (disp_rom_ce),
        .disp_op_addr      (disp_op_addr),
        .disp_grp_addr     (disp_grp_addr),
        .d2_valid          (d2_valid),
        .d2_mar            (d2_mar),
        .d2_ea_ctl         (d2_ea_ctl_in),
        .d2_fast_amode     (d2_fast_amode_in),
        .d2_fast_is_push   (d2_fast_is_push_in),
        .d2_fast_is_leave  (d2_fast_is_leave_in),
        .d2_fast_is_pop_mem(d2_fast_is_pop_mem_in),
        .d2_fast_uses_vipt (d2_fast_uses_vipt_in),
        .d2_fast_uses_addr (d2_fast_uses_addr_in),
        .d2_addr_gmask     (d2_addr_gmask_in),
        .d2_ea_gmask       (d2_ea_gmask_in),
        .d2_fast_is_br_op  (d2_fast_is_br_op_in),
        .d2_macro_eip      (d2_macro_eip),
        .d2_fetch_fkind    (d2_fetch_fkind),
        .d2_fetch_pfcode   (d2_fetch_pfcode),
        .d2_pred_taken     (d2_pred_taken),
        .d2_pred_ctr       (d2_pred_ctr),
        .d2_pred_pht_idx   (d2_pred_pht_idx),
        .d2_pred_tgt       (d2_pred_tgt),
        .d2_rsb_sp         (d2_rsb_sp),
        .d2_rsb_cnt        (d2_rsb_cnt),
        .d2_fused_v        (d2_fused_v),
        .d2_fused_cc       (d2_fused_cc),
        .d2_fused_rel      (d2_fused_rel),
        .d2_fused_len0     (d2_fused_len0)
    );

    z486_roms roms_inst (
        .clk           (clk),
        .disp_ce       (disp_rom_ce),
        .disp_op_addr  (disp_op_addr),
        .disp_grp_addr (disp_grp_addr),
        .disp_op_uop   (disp_op_uop),
        .disp_op_attr  (disp_op_attr),
        .disp_op_rep   (disp_op_rep),
        .disp_grp_uop  (disp_grp_uop),
        .disp_grp_attr (disp_grp_attr),
        .uc_ce_a       (uc_ce_a),
        .uc_addr_a     (uc_addr_a),
        .uc_q_a        (uc_q_a)
    );

    // =========================================================================
    // Memory Subsystem (`memory.sv`) & Unified MMU Arbitrator (`z486_mmu_arb`)
    // =========================================================================
    memory #(
        .PROTECT_UMA_ROM       (PROTECT_UMA_ROM),
        .ENABLE_SHARED_MAILBOX (ENABLE_SHARED_MAILBOX),
        .DCACHE_SET_BITS       (DCACHE_SET_BITS),
        .DCACHE_LINE_WRAP      (DCACHE_LINE_WRAP),
        .ICACHE_SET_BITS       (ICACHE_SET_BITS),
        .ENABLE_X87            (ENABLE_X87),
        .ENABLE_DEVICE_MMIO    (ENABLE_DEVICE_MMIO),
        .DEVICE_MMIO_MASK      (DEVICE_MMIO_MASK)
    ) memory_inst (
        .clk                               (clk),
        .reset_n                           (reset_n),
        .a20_enable                        (a20_enable),
        .cache_enable                      (!cache_off_req && !cache_off_sim),
        .x87_off                           (x87_off),
        .device_mmio_enable                (device_mmio_enable),
        .device_mmio_base                  (device_mmio_base),
        .dcache_req_valid                  (dcache_req_valid),
        .dcache_req_phys_addr_raw          (dcache_req_phys_addr_raw),
        .dcache_req_preread_offset         (dcache_req_preread_offset),
        .dcache_req_preread_priority       (dcache_req_preread_priority),
        .dcache_req_write                  (dcache_req_write),
        .dcache_req_be                     (dcache_req_be),
        .dcache_req_wdata                  (dcache_req_wdata),
        .dcache_direct_wdata               (dcache_direct_wdata),
        .dcache_req_is_io                  (dcache_req_is_io),
        .dcache_req_is_inta                (dcache_req_is_inta),
        .dcache_req_is_x87                 (1'b0),
        .dcache_req_is_vga_mem             (dcache_req_is_vga_mem),
        .dcache_req_accepted               (dcache_req_accepted),
        .dcache_req_complete               (dcache_req_complete),
        .dcache_read_complete              (dcache_read_complete),
        .dcache_rdata                      (dcache_rdata),
        .fast_store_valid                  (fast_store_valid),
        .fast_store_phys_addr_raw          (fast_store_phys_addr_raw),
        .fast_store_be                     (fast_store_be),
        .fast_store_wdata                  (fast_store_wdata),
        .fast_store_accepted               (fast_store_accepted),
        .dcache_wr_ready                   (dcache_wr_ready),
        .dcache_fill_store_ok              (dcache_fill_store_ok),
        .dcache_stores_drained             (dcache_stores_drained),
        .dcache_vipt_probe_valid           (dcache_vipt_probe_valid),
        .dcache_vipt_probe_offset          (dcache_vipt_probe_offset),
        .dcache_vipt_probe_ready           (dcache_vipt_probe_ready),
        .dcache_vipt_probe_accepted        (dcache_vipt_probe_accepted),
        .dcache_vipt_probe_direct_accepted (),
        .dcache_vipt_resolve_valid         (dcache_vipt_resolve_valid),
        .dcache_vipt_resolve_phys_addr_raw (dcache_vipt_resolve_phys_addr_raw),
        .dcache_vipt_resolve_be            (dcache_vipt_resolve_be),
        .dcache_vipt_resolve_hit           (dcache_vipt_resolve_hit),
        .dcache_vipt_resolve_retry         (dcache_vipt_resolve_retry),
        .dcache_vipt_resolve_data          (dcache_vipt_resolve_data),
        .dcache_vipt_resolve_data_hi       (dcache_vipt_resolve_data_hi),
        .dcache_vipt_resolve_d01           (dcache_vipt_d01),
        .dcache_vipt_resolve_d23           (dcache_vipt_d23),
        .dcache_vipt_resolve_stlf_hit      (dcache_vipt_stlf_hit),
        .dcache_vipt_resolve_stlf_data     (dcache_vipt_stlf_data),
        .dcache_e_vipt_valid               (!dr7_any_data_w && e_res_valid_w),
        .dcache_e_vipt_phys_addr_raw       (e_res_phys_w),
        .dcache_e_vipt_be                  (e_res_be_w),
        .dcache_e_vipt_hit                 (dcache_e_vipt_hit),
        .dcache_e_vipt_retry               (dcache_e_vipt_retry),
        .dcache_vipt_resolve_fill          (1'b0),
        .dcache_vipt_fill_start            (),
        .dcache_vipt_fill_resp_valid       (),
        .dcache_vipt_fill_resp_data        (),
        .x87_req_selected                  (),
        .x87_req_accepted                  (1'b0),
        .x87_req_complete                  (1'b0),
        .x87_read_complete                 (1'b0),
        .x87_rdata                         (32'd0),
        .icache_req_valid                  (icache_req_valid),
        .icache_req_phys_addr_raw          (icache_req_phys_addr_raw),
        .icache_req_accepted               (icache_req_accepted),
        .icache_req_complete               (icache_req_complete),
        .icache_rdata                      (icache_rdata),
        .snoop_addr                        (snoop_addr),
        .snoop_valid                       (snoop_valid),
        .addr                              (addr),
        .be                                (be),
        .burstcount                        (burstcount),
        .line_read                         (line_read),
        .din                               (din),
        .mem_din                           (mem_din),
        .line_din                          (line_din),
        .dout                              (dout),
        .valid                             (valid),
        .ready                             (ready),
        .write                             (write),
        .io                                (io),
        .resp_valid                        (resp_valid),
        .line_resp_valid                   (line_resp_valid),
        .inta                              (inta)
    );

    logic              tlb_flush_all, tlb_invlpg_valid;
    logic [31:0]       tlb_invlpg_lin;
    logic              dbg_data_clear;
    wire  [3:0]        dbg_data_match;
    wire               dbg_data_trap_hit;

    logic              d2_vipt_preread;
    logic [11:0]       d2_vipt_lo12;
    wire               d2_vipt_ready;

    wire  a1_live_w        = a1_valid_r && !ex_flush_pipe_r;
    wire  m_live_w         = m_valid_r  && !ex_flush_pipe_r;
    logic vipt_owner_is_m;
    logic              vipt_active_w, vipt_match_in_w;
    logic              ex_vipt_load_req, ex_vipt_is_wr, ex_vipt_sup, ex_vipt_seg_lin;
    logic [2:0]        ex_vipt_seg;
    logic [13:0]       vipt_ssel_hi_in_w;
    logic [15:0]       vipt_sflags_in_w;
    logic [31:0]       vipt_slim_eff_in_w;
    logic [31:0]       ex_vipt_off, ex_vipt_lin_w;
    logic [3:0]        ex_vipt_bytes;
    wire               ex_vipt_hit, ex_vipt_split_lo_hit, vipt_probe_match_w, vipt_probe_w_ok_w, ex_vipt_seg_fault, ex_vipt_seg_herr;
    wire               vipt_rd_tlb_ok_w, vipt_ram_rd_ok_w, vipt_wr_tlb_ok_w, vipt_ram_wr_ok_w, vipt_vga_wr_ok_w, vipt_is_vga_w, vipt_single_dw_w;
    wire  [31:0]       vipt_phys_w, ex_vipt_rdata;
    wire  [7:0]        ex_vipt_seg_vec;
    wire  [15:0]       ex_vipt_seg_err;
    logic              e_pre_st_req_w, e_pre_rd_miss_req_w;
    wire               e_pre_st_hit_mmu_w, mmu_dcache_busy_w, dr7_any_data_w;
    // Local 1-LUT E-stage fast store readiness directly off pure FFs (cuts mmu_inst round-trip & 1 LUT off EFLAGS!)
    // Also allow 1 buffered non-VGA store into empty ws_valid_r during L1D S_FILL after CWF return (when storeq has room).
    wire               e_pre_st_hit_w = !dr7_any_data_w && !mmu_dcache_busy_w &&
                                        e_st_any_ok_r && (dcache_wr_ready || (!ws_valid_r && !e_is_vga_r && dcache_fill_store_ok));
    wire               ws_drain_now_w = ws_valid_r && !mmu_dcache_busy_w && dcache_wr_ready;
    // Pure-FF Stage-E legacy/REP VIPT hit (100% severed from Stage-M m_tlb_vpn_r / fast_tlb -> kills S4 #1-#18!)
    wire               e_vipt_no_ws_haz_w = !(ws_valid_r && ((e_res_be_r == 4'h0) || (e_res_phys_r[11:2] == ws_phys_r[11:2])));
    wire               e_vipt_hit_eff = dcache_e_vipt_hit && e_vipt_no_ws_haz_w;
    logic              e_res_valid_w;
    logic [31:0]       e_res_phys_w;
    logic  [3:0]       e_res_be_w;
    logic              m_res_valid_w;
    logic  [3:0]       m_res_be_w;

    logic              mmu_auth_req;
    z486_auth_kind_t  mmu_auth_kind;
    logic              mmu_auth_sup, mmu_auth_seg_lin;
    logic [2:0]        mmu_auth_seg;
    logic [31:0]       mmu_auth_off;
    logic [31:0]       mmu_auth_lin_in;
    logic [3:0]        mmu_auth_bytes;
    logic [63:0]       mmu_auth_wdata64;
    wire               mmu_auth_done, mmu_auth_fault, mmu_auth_fherr, mmu_auth_cr2_we;
    wire  [7:0]        mmu_auth_fvec;
    wire  [15:0]       mmu_auth_ferr;
    wire  [31:0]       mmu_auth_cr2_val;
    wire  [63:0]       mmu_auth_rdata64;
    wire  [31:0]       mmu_auth_lin;

    wire [7:0]         m_l0_raddr_w;
    z486_mmu_arb mmu_inst (
        .clk                               (clk),
        .reset_n                           (reset_n),
        .a20_enable                        (a20_enable),
        .pe                                (pe),
        .vm                                (vm),
        .cpl                               (cpl),
        .cr0                               ({CR0[31:20], EFLAGS[EFL_BIT_AC], CR0[18:0]}),
        .cr3                               (CR3),
        .segs                              (segs),
        .dr0                               (DR03[0]),
        .dr1                               (DR03[1]),
        .dr2                               (DR03[2]),
        .dr3                               (DR03[3]),
        .dr7                               (DR7),
        .dbg_data_clear                    (dbg_data_clear),
        .dbg_data_match_out                (dbg_data_match),
        .dbg_data_trap_hit_out             (dbg_data_trap_hit),
        .tlb_flush_all                     (tlb_flush_all),
        .tlb_invlpg_valid                  (tlb_invlpg_valid),
        .tlb_invlpg_lin                    (tlb_invlpg_lin),
        .d2_vipt_preread                   (d2_vipt_preread),
        .d2_vipt_lo12_in                   (d2_vipt_lo12),
        .d2_vipt_ready                     (d2_vipt_ready),
        .e_needs_vipt_probe_in             (e_needs_vipt_probe_r),
        .ex_vipt_active                    (vipt_active_w),
        .ex_vipt_load_req                  (ex_vipt_load_req),
        .ex_vipt_match_in                  (vipt_match_in_w),
        .ex_vipt_is_write                  (ex_vipt_is_wr),
        .ex_vipt_supervisor                (ex_vipt_sup),
        .ex_vipt_seg_linear                (ex_vipt_seg_lin),
        .ex_vipt_seg                       (ex_vipt_seg),
        .ex_vipt_ssel_hi_in                (vipt_ssel_hi_in_w),
        .ex_vipt_sflags_in                 (vipt_sflags_in_w),
        .ex_vipt_slim_eff_in               (vipt_slim_eff_in_w),
        .ex_vipt_off                       (ex_vipt_off),
        .ex_vipt_lin_in                    (ex_vipt_lin_w),
        .m_vipt_tlb_vpn_in                 (m_tlb_vpn_r),
        .m_l0_raddr_in                     (m_l0_raddr_w),
        .ex_vipt_tlb_vpn_in                (ex_tlb_vpn_r),
        .ex_vipt_bytes                     (ex_vipt_bytes),
        .rep_vipt_pfn_valid                (1'b0),
        .rep_vipt_pfn                      (rep_ds_pfn_r),
        .e_res_valid_in                    (e_res_valid_w),
        .e_res_valid_raw_in                (e_res_valid_r),
        .e_res_phys_in                     (e_res_phys_w),
        .e_res_be_in                       (e_res_be_w),
        .m_res_valid_in                    (m_res_valid_w),
        .m_res_be_in                       (m_res_be_w),
        .ex_vipt_hit                       (ex_vipt_hit),
        .ex_vipt_split_lo_hit              (ex_vipt_split_lo_hit),
        .vipt_probe_match_out              (vipt_probe_match_w),
        .vipt_probe_w_ok_out               (vipt_probe_w_ok_w),
        .vipt_rd_tlb_ok_out                (vipt_rd_tlb_ok_w),
        .vipt_ram_rd_ok_out                (vipt_ram_rd_ok_w),
        .vipt_wr_tlb_ok_out                (vipt_wr_tlb_ok_w),
        .vipt_ram_wr_ok_out                (vipt_ram_wr_ok_w),
        .vipt_vga_wr_ok_out                (vipt_vga_wr_ok_w),
        .vipt_phys_out                     (vipt_phys_w),
        .vipt_is_vga_out                   (vipt_is_vga_w),
        .vipt_single_dw_out                (vipt_single_dw_w),
        .ex_vipt_rdata                     (ex_vipt_rdata),
        .ex_vipt_seg_fault                 (ex_vipt_seg_fault),
        .ex_vipt_seg_vec                   (ex_vipt_seg_vec),
        .ex_vipt_seg_has_err               (ex_vipt_seg_herr),
        .ex_vipt_seg_err                   (ex_vipt_seg_err),
        .e_pre_st_req                      (ws_valid_r),
        .e_pre_rd_miss_req                 (e_pre_rd_miss_req_w),
        .e_pre_st_tlb_ok                   (!ws_is_vga_r),
        .e_pre_st_vga_ok                   (ws_is_vga_r),
        .e_pre_rd_tlb_ok                   (e_rd_tlb_ok_r),
        .e_pre_is_vga                      (e_is_vga_r),
        .e_pre_lin                         (cur_mem_lin),
        .e_pre_phys                        (e_phys_r),
        .e_pre_bytes                       (ex_vipt_bytes_r),
        .e_pre_st_phys                     (ws_phys_r),
        .e_pre_st_be                       (ws_be_r),
        .e_pre_wdata                       (ws_data_r),
        .e_pre_st_hit                      (e_pre_st_hit_mmu_w),
        .mmu_dcache_busy_out               (mmu_dcache_busy_w),
        .dr7_any_data_out                  (dr7_any_data_w),
        .auth_req                          (mmu_auth_req),
        .auth_kind                         (mmu_auth_kind),
        .auth_supervisor                   (mmu_auth_sup),
        .auth_seg_linear                   (mmu_auth_seg_lin),
        .auth_seg                          (mmu_auth_seg),
        .auth_off                          (mmu_auth_off),
        .auth_lin_in                       (mmu_auth_lin_in),
        .auth_bytes                        (mmu_auth_bytes),
        .auth_wdata64                      (mmu_auth_wdata64),
        .auth_done                         (mmu_auth_done),
        .auth_fault                        (mmu_auth_fault),
        .auth_fault_vec                    (mmu_auth_fvec),
        .auth_fault_has_err                (mmu_auth_fherr),
        .auth_fault_err                    (mmu_auth_ferr),
        .auth_cr2_we                       (mmu_auth_cr2_we),
        .auth_cr2_val                      (mmu_auth_cr2_val),
        .auth_rdata64                      (mmu_auth_rdata64),
        .auth_lin_out                      (mmu_auth_lin),
        .pf_ic_req                         (pf_ic_req),
        .pf_ic_lin                         (pf_ic_lin),
        .pf_ic_accepted                    (pf_ic_accepted),
        .pf_ic_done                        (pf_ic_done),
        .pf_ic_pfault                      (pf_ic_pfault),
        .pf_ic_pfcode                      (pf_ic_pfcode),
        .pf_ic_line                        (pf_ic_line),
        .walk_biu_pending                  (walk_biu_pending),
        .dcache_req_valid                  (dcache_req_valid),
        .dcache_req_phys_addr_raw          (dcache_req_phys_addr_raw),
        .dcache_req_preread_offset         (dcache_req_preread_offset),
        .dcache_req_preread_priority       (dcache_req_preread_priority),
        .dcache_req_write                  (dcache_req_write),
        .dcache_req_be                     (dcache_req_be),
        .dcache_req_wdata                  (dcache_req_wdata),
        .dcache_direct_wdata               (dcache_direct_wdata),
        .dcache_req_is_io                  (dcache_req_is_io),
        .dcache_req_is_inta                (dcache_req_is_inta),
        .dcache_req_is_vga_mem             (dcache_req_is_vga_mem),
        .dcache_req_accepted               (dcache_req_accepted),
        .dcache_req_complete               (dcache_req_complete),
        .dcache_read_complete              (dcache_read_complete),
        .dcache_rdata                      (dcache_rdata),
        .fast_store_valid                  (fast_store_valid),
        .fast_store_phys_addr_raw          (fast_store_phys_addr_raw),
        .fast_store_be                     (fast_store_be),
        .fast_store_wdata                  (fast_store_wdata),
        .dcache_wr_ready                   (dcache_wr_ready),
        .dcache_vipt_probe_valid           (dcache_vipt_probe_valid),
        .dcache_vipt_probe_offset          (dcache_vipt_probe_offset),
        .dcache_vipt_probe_ready           (dcache_vipt_probe_ready),
        .dcache_vipt_probe_accepted        (dcache_vipt_probe_accepted),
        .dcache_vipt_resolve_valid         (dcache_vipt_resolve_valid),
        .dcache_vipt_resolve_phys_addr_raw (dcache_vipt_resolve_phys_addr_raw),
        .dcache_vipt_resolve_be            (dcache_vipt_resolve_be),
        .dcache_vipt_resolve_hit           (dcache_vipt_resolve_hit),
        .dcache_vipt_resolve_data          (dcache_vipt_resolve_data),
        .icache_req_valid                  (icache_req_valid),
        .icache_req_phys_addr_raw          (icache_req_phys_addr_raw),
        .icache_req_accepted               (icache_req_accepted),
        .icache_req_complete               (icache_req_complete),
        .icache_rdata                      (icache_rdata)
    );

    // =========================================================================
    // EU2 Sidecar (`z486_eu2_sidecar`), EU3 x87 (`x87`), PM Engine (`z486_prot_pm`)
    // =========================================================================
    logic        eu2_start;
    logic [1:0]  eu2_sz_enc;
    logic [31:0] eu2_src_a, eu2_src_b, eu2_t1_in;
    wire         eu2_busy, eu2_done, eu2_div_fault, eu2_t0_we, eu2_eflags_we;
    wire  [31:0] eu2_res, eu2_res_non_mul, eu2_t0_out, eu2_eflags_out;

    z486_eu2_sidecar eu2_inst (
        .clk             (clk),
        .reset_n         (reset_n),
        .start           (eu2_start),
        .op              (ex_uop.op),
        .sz_enc          (eu2_sz_enc),
        .mar_reg         (ex_mar.reg_f),
        .flag_ctl        (ex_uop.flag_ctl),
        .imm15           (ex_uop.imm15),
        .src_a           (eu2_src_a),
        .src_b           (eu2_src_b),
        .t1_in           (eu2_t1_in),
        .eflags_in       (eflags_arch),
        .busy            (eu2_busy),
        .done            (eu2_done),
        .div_fault       (eu2_div_fault),
        .res_out         (eu2_res),
        .res_non_mul_out (eu2_res_non_mul),
        .t0_we           (eu2_t0_we),
        .t0_out          (eu2_t0_out),
        .eflags_we       (eu2_eflags_we),
        .eflags_out      (eu2_eflags_out)
    );

    wire         x87_pre_nm_fault, x87_pre_noop_skip_f;
    wire         x87_pre_wait_stall, x87_pre_wait_mf, x87_pre_wait_irq;
    wire         x87_pre_nomem_ok, x87_pre_mem_ok;
    wire         x87_pre_ready, x87_pre_fault, x87_pre_irq_abort, x87_pre_noop_skip;
    wire  [7:0]  x87_pre_vec;
    logic        x87_start, x87_is_wait_fpu;
    logic [31:0] x87_src_a, x87_src_b, x87_ea_off;
    logic [2:0]  x87_eff_seg;
    logic        x87_fast_reg_fire, x87_fast_reg_is_pop, x87_fast_m32_fire, x87_fast_st32_fire;
    wire         x87_fast_reg_ready, x87_fast_pop_ready, x87_fast_m32_ready, x87_fast_st32_ready, x87_fast_2slot_ready;
    wire         x87_fast_fnstsw_ready;
    wire  [15:0] x87_fast_status_word;
    wire         x87_busy, x87_done, x87_done_ok, x87_fault, x87_irq_abort, x87_sup_mem_wr;
    wire  [7:0]  x87_fvec;
    wire  [31:0] x87_res, x87_res_hi, x87_t0_out, x87_t1_out, x87_t2_out, x87_t3_out;
    wire         x87_t0_we, x87_t123_we;
    wire         xmem_req, xmem_wr, xmem_probe_w;
    wire  [2:0]  xmem_seg;
    wire  [31:0] xmem_off, xmem_wdata;
    wire  [3:0]  xmem_bytes;

    wire intr_unmasked_now = !single_step && !pause_req && ((nmi_pend_now && !nmi_blocked) || (intr && EFLAGS[EFL_BIT_IF] && !inhibit_irq));

    z486_eu3_x87 #(
        .ENABLE_X87(ENABLE_X87)
    ) x87 (
        .clk               (clk),
        .reset_n           (reset_n),
        .x87_off           (x87_off),
        .x87_ignne         (x87_ignne),
        .intr_unmasked     (intr_unmasked_now),
        .cr0               (CR0 | 32'h0000_0010),
        .macro_eip         (macro_eip),
        .cs_sel            (segs[ZSEG_CS].sel),
        .osz32             (ex_mar.osz32),
        .mar_fop           ((!ex_mar.pfx_0f && (ex_mar.opcode[7:3] == 5'b11011))
                            ? {ex_mar.opcode[2:0], ex_mar.mod, ex_mar.reg_f, ex_mar.rm} : 11'd0),
        .mar_fop_qkind        (ex_dec_r.x87_qkind),
        .mar_fop_nonwaiting   (ex_dec_r.x87_nonwaiting),
        .mar_fop_updates_ptrs (ex_dec_r.x87_updates_ptrs),
        .eff_seg           (x87_eff_seg),
        .eff_seg_sel       (segs[x87_eff_seg].sel),
        .ea_off            (x87_ea_off),
        .pre_nm_fault_out  (x87_pre_nm_fault),
        .pre_noop_skip_out (x87_pre_noop_skip_f),
        .pre_wait_stall_out(x87_pre_wait_stall),
        .pre_wait_mf_out   (x87_pre_wait_mf),
        .pre_wait_irq_out  (x87_pre_wait_irq),
        .pre_nomem_ok_out  (x87_pre_nomem_ok),
        .pre_mem_ok_out    (x87_pre_mem_ok),
        .start             (x87_start),
        .is_wait_fpu       (x87_is_wait_fpu),
        .prep_probe_w_ok   (x87_prep_probe_ok_r),
        .sub_op            (ex_uop.imm15),
        .src_a             (x87_src_a),
        .src_b             (x87_src_b),
        .t2_in             (t[2]),
        .fast_reg_fire     (x87_fast_reg_fire),
        .fast_reg_is_pop   (x87_fast_reg_is_pop),
        .fast_m32_fire     (x87_fast_m32_fire),
        .fast_st32_fire    (x87_fast_st32_fire),
        .fast_m32_data     (mem_val_r),
        .fast_m32_data_hi  (ex_bytes_r[3] ? mem_val_hi_r : 32'd0),
        .fast_reg_ready    (x87_fast_reg_ready),
        .fast_pop_ready    (x87_fast_pop_ready),
        .fast_m32_ready    (x87_fast_m32_ready),
        .fast_st32_ready   (x87_fast_st32_ready),
        .fast_2slot_ready  (x87_fast_2slot_ready),
        .fast_fnstsw_ready (x87_fast_fnstsw_ready),
        .fast_status_word  (x87_fast_status_word),
        .busy              (x87_busy),
        .done              (x87_done),
        .done_ok           (x87_done_ok),
        .fault_valid       (x87_fault),
        .fault_vec         (x87_fvec),
        .irq_abort         (x87_irq_abort),
        .res_out           (x87_res),
        .res_hi_out        (x87_res_hi),
        .suppress_mem_wr   (x87_sup_mem_wr),
        .t0_we             (x87_t0_we),
        .t0_out            (x87_t0_out),
        .t123_we           (x87_t123_we),
        .t1_out            (x87_t1_out),
        .t2_out            (x87_t2_out),
        .t3_out            (x87_t3_out),
        .xmem_req          (xmem_req),
        .xmem_wr           (xmem_wr),
        .xmem_probe_w      (xmem_probe_w),
        .xmem_seg          (xmem_seg),
        .xmem_off          (xmem_off),
        .xmem_bytes        (xmem_bytes),
        .xmem_wdata        (xmem_wdata),
        .xmem_done         ((ex_state == EX_X87_WAIT) && mmu_auth_done),
        .xmem_fault        (mmu_auth_fault),
        .xmem_rdata        (mmu_auth_rdata64[31:0]),
        .x87_ferr          (x87_ferr),
        .debug_state       (dbg_x87_state)
    );

    logic              pm_start_uop, pm_start_exc, pm_start_irq;
    logic [3:0]        pm_uop_bytes;
    logic [31:0]       pm_src_a, pm_src_b;
    logic [7:0]        pm_exc_vec, pm_irq_vec;
    logic              pm_exc_herr, pm_exc_is_trap;
    logic [15:0]       pm_exc_err;
    wire               pm_busy, pm_done, pm_sup_wb, pm_branched, pm_halted_set, pm_triple_fault, pm_tlb_flush;
    wire               pm_faulted, pm_exc_fire;
    wire  [7:0]        pm_exc_fire_vec;
    wire  [15:0]       pm_exc_fire_err;
    wire  [31:0]       pm_res;
    wire               pm_wb_cpl_we, pm_wb_eip_we, pm_wb_efl_we, pm_wb_cr0_ts, pm_wb_cr3_we, pm_wb_dr6_we, pm_wb_dr7_clr;
    wire               pm_wb_rollback_ptrs;
    wire  [1:0]        pm_wb_cpl;
    wire  [31:0]       pm_wb_eip, pm_wb_efl, pm_wb_cr3;
    wire               pm_wb_gpr_we;
    wire  [2:0]        pm_wb_gpr_idx;
    wire  [31:0]       pm_wb_gpr_val;
    wire               pm_wb_seg_we;
    wire  [2:0]        pm_wb_seg_idx;
    z486_seg_t        pm_wb_seg_val;
    wire  [5:0]        pm_wb_seg_null_mask;
    wire               pm_wb_tmpa_we, pm_wb_t4_we, pm_wb_prot_we, pm_wb_palt, pm_wb_palt2;
    wire  [31:0]       pm_wb_tmpa, pm_wb_t4;

    wire               pm_mem_req, pm_mem_sup, pm_mem_lin;
    z486_auth_kind_t  pm_mem_kind;
    wire  [2:0]        pm_mem_seg;
    wire  [31:0]       pm_mem_off;
    wire  [3:0]        pm_mem_bytes;
    wire  [63:0]       pm_mem_wdata;

    wire  [2:0]        pm_sys_idx;
    wire  [31:0]       a1_bs_shared_w;
    z486_seg_t         pm_sys_seg_w;
    assign             pm_sys_seg_w = segs[pm_sys_idx];
    wire  [31:0]       pm_sys_seg_lim_eff_w = pm_sys_seg_w.flags[6] ? {pm_sys_seg_w.limit_raw, 12'hFFF}
                                                                    : {12'h000, pm_sys_seg_w.limit_raw};

    z486_prot_pm prot_pm_inst (
        .clk              (clk),
        .reset_n          (reset_n),
        .pe               (pe),
        .vm               (vm),
        .cpl_in           (cpl),
        .eflags_in        (eflags_arch),
        .eip_in           (EIP),
        .macro_eip_in     (macro_eip),
        .insn_len_in      (ex_mar.insn_len),
        .osz32_in         (ex_mar.osz32),
        .mar_sreg_in      (ex_mar.sreg_idx),
        .sys_idx_out      (pm_sys_idx),
        .sys_gpr_in       (a1_bs_shared_w),
        .sys_seg_in       (pm_sys_seg_w),
        .sys_seg_lim_eff_in (pm_sys_seg_lim_eff_w),
        .gdtr_base_in     (gdtr_base),
        .gdtr_limit_in    (gdtr_limit),
        .idtr_base_in     (idtr_base),
        .idtr_limit_in    (idtr_limit),
        .desc_lo_in       (desc_lo),
        .desc_hi_in       (desc_hi),
        .desc_lin_in      (desc_lin_addr),
        .t4_in            (t[4]),
        .t5_in            (t[5]),
        .start_uop        (pm_start_uop),
        .uop_op           (ex_uop.op),
        .uop_sub          (ex_uop.imm15),
        .uop_dst          (ex_uop.dst),
        .uop_mem_bytes    (pm_uop_bytes),
        .src_a            (pm_src_a),
        .src_b            (pm_src_b),
        .sw_int_kind      ((ex_mar.opcode == 8'hCD) ? 2'd2 : 2'd3),
        .start_exc        (pm_start_exc),
        .exc_vec          (pm_exc_vec),
        .exc_has_err      (pm_exc_herr),
        .exc_err          (pm_exc_err),
        .exc_is_trap      (pm_exc_is_trap),
        .start_irq        (pm_start_irq),
        .irq_vec          (pm_irq_vec),
        .busy             (pm_busy),
        .done             (pm_done),
        .res_out          (pm_res),
        .suppress_wb_out  (pm_sup_wb),
        .branched_out     (pm_branched),
        .halted_set_out   (pm_halted_set),
        .triple_fault_out (pm_triple_fault),
        .tlb_flush_out    (pm_tlb_flush),
        .faulted_out      (pm_faulted),
        .exc_fire_out     (pm_exc_fire),
        .exc_fire_vec_out (pm_exc_fire_vec),
        .exc_fire_err_out (pm_exc_fire_err),
        .wb_cpl_we        (pm_wb_cpl_we),
        .wb_cpl           (pm_wb_cpl),
        .wb_eip_we        (pm_wb_eip_we),
        .wb_eip           (pm_wb_eip),
        .wb_eflags_we     (pm_wb_efl_we),
        .wb_eflags        (pm_wb_efl),
        .wb_cr0_ts_set    (pm_wb_cr0_ts),
        .wb_cr3_we        (pm_wb_cr3_we),
        .wb_cr3           (pm_wb_cr3),
        .wb_dr6_or_we     (pm_wb_dr6_we),
        .wb_dr7_clr_local (pm_wb_dr7_clr),
        .wb_rollback_ptrs (pm_wb_rollback_ptrs),
        .wb_gpr_we        (pm_wb_gpr_we),
        .wb_gpr_idx       (pm_wb_gpr_idx),
        .wb_gpr_val       (pm_wb_gpr_val),
        .wb_seg_we        (pm_wb_seg_we),
        .wb_seg_idx       (pm_wb_seg_idx),
        .wb_seg_val       (pm_wb_seg_val),
        .wb_seg_null_mask (pm_wb_seg_null_mask),
        .wb_tmpa_we       (pm_wb_tmpa_we),
        .wb_tmpa          (pm_wb_tmpa),
        .wb_t4_we         (pm_wb_t4_we),
        .wb_t4            (pm_wb_t4),
        .wb_prot_we       (pm_wb_prot_we),
        .wb_prot_alt      (pm_wb_palt),
        .wb_prot_alt2     (pm_wb_palt2),
        .pm_mem_req       (pm_mem_req),
        .pm_mem_kind      (pm_mem_kind),
        .pm_mem_sup       (pm_mem_sup),
        .pm_mem_linear    (pm_mem_lin),
        .pm_mem_seg       (pm_mem_seg),
        .pm_mem_off       (pm_mem_off),
        .pm_mem_bytes     (pm_mem_bytes),
        .pm_mem_wdata     (pm_mem_wdata),
        .pm_mem_done      ((ex_state == EX_PM_WAIT) && mmu_auth_done),
        .pm_mem_fault     (mmu_auth_fault),
        .pm_mem_fvec      (mmu_auth_fvec),
        .pm_mem_fherr     (mmu_auth_fherr),
        .pm_mem_ferr      (mmu_auth_ferr),
        .pm_mem_rdata     (mmu_auth_rdata64)
    );

    // =========================================================================
    // Helper Functions (Pure Combinational, Matching exec_uop.c / alu_ops.c)
    // =========================================================================
    function automatic logic [1:0] resolve_sz_fn(
        input z486_mar_t m,
        input logic       ss_db,
        input logic [2:0] sz_mode
    );
        begin
            case (sz_mode)
                SZ_8:    resolve_sz_fn = 2'd0;
                SZ_16:   resolve_sz_fn = 2'd1;
                SZ_32:   resolve_sz_fn = 2'd2;
                SZ_64:   resolve_sz_fn = 2'd3;
                SZ_ASZ:  resolve_sz_fn = m.asz32 ? 2'd2 : 2'd1;
                SZ_SASZ: resolve_sz_fn = ss_db   ? 2'd2 : 2'd1;
                SZ_MAR:  resolve_sz_fn = m.opcode[0] ? (m.osz32 ? 2'd2 : 2'd1) : 2'd0;
                default: resolve_sz_fn = m.osz32 ? 2'd2 : 2'd1;
            endcase
        end
    endfunction

    function automatic void resolve_seg_fn(
        input  z486_mar_t m,
        input  logic [2:0] seg_sel,
        output logic       is_lin,
        output logic [2:0] sidx
    );
        begin
            is_lin = 1'b0;
            case (seg_sel)
                SEG_ES:     sidx = ZSEG_ES;
                SEG_CS:     sidx = ZSEG_CS;
                SEG_SS:     sidx = ZSEG_SS;
                SEG_DS:     sidx = ZSEG_DS;
                SEG_MAR_SR: sidx = m.sreg_idx;
                SEG_TR:     sidx = ZSEG_TR;
                SEG_LINEAR: begin is_lin = 1'b1; sidx = ZSEG_DS; end
                default:    sidx = m.eff_data_seg;
            endcase
        end
    endfunction

    function automatic void decode_reg_dst_fn(
        input  logic [5:0] rcode,
        input  logic       is_b8,
        input  z486_mar_t m,
        output logic       is_gpr,
        output logic [2:0] gidx,
        output logic       is_hi8
    );
        begin
            is_gpr = 1'b0;
            gidx   = 3'd0;
            is_hi8 = 1'b0;
            case (rcode)
                REG_EAX, REG_ECX, REG_EDX, REG_EBX,
                REG_ESP, REG_EBP, REG_ESI, REG_EDI: begin
                    is_gpr = 1'b1;
                    gidx   = 3'(rcode - REG_EAX);
                end
                REG_AH, REG_CH, REG_DH, REG_BH: begin
                    is_gpr = 1'b1;
                    gidx   = {1'b0, 2'(rcode - REG_AH)};
                    is_hi8 = 1'b1;
                end
                REG_MAR_RM: begin
                    is_gpr = 1'b1;
                    gidx   = is_b8 ? {1'b0, m.rm[1:0]} : m.rm;
                    is_hi8 = is_b8 && m.rm[2];
                end
                REG_MAR_REG: begin
                    is_gpr = 1'b1;
                    gidx   = is_b8 ? {1'b0, m.reg_f[1:0]} : m.reg_f;
                    is_hi8 = is_b8 && m.reg_f[2];
                end
                REG_MAR_OP: begin
                    is_gpr = 1'b1;
                    gidx   = is_b8 ? {1'b0, m.opcode[1:0]} : m.opcode[2:0];
                    is_hi8 = is_b8 && m.opcode[2];
                end
                REG_MAR_ACC: begin
                    is_gpr = 1'b1;
                    gidx   = 3'd0;
                end
                default: ;
            endcase
        end
    endfunction

    function automatic logic [5:0] eff_src_b_code_fn(input z486_uop_t u);
        begin
            eff_src_b_code_fn = ((u.mem_op == MEM_NONE) && (u.sec_op == SEC_XCHG_REG) && (u.op == OP_MOV))
                              ? u.dst : u.src_b;
        end
    endfunction

    // synthesis translate_off
    function automatic logic [31:0] read_src_a_fn(
        input logic        is_gpr,
        input logic [2:0]  gidx,
        input logic        is_hi8,
        input logic [1:0]  sz_enc,
        input logic [5:0]  rcode,
        input logic [31:0] mem_val,
        input logic [14:0] imm15,
        input z486_mar_t  m,
        input logic [31:0] g [0:7],
        input logic [15:0] sreg_sel_v,
        input logic [31:0] tv [0:5],
        input logic [31:0] tmpa_v,
        input logic [15:0] tmp_sel_v,
        input logic [31:0] meip,
        input logic [31:0] next_eip_raw,
        input logic        cs32_now,
        input logic [31:0] cr0_v
    );
        logic [31:0] gv;
        begin
            gv   = g[gidx];
            if (is_gpr) begin
                if (is_hi8)                read_src_a_fn = {24'd0, gv[15:8]};
                else if (sz_enc == 2'd0)   read_src_a_fn = {24'd0, gv[7:0]};
                else if (sz_enc == 2'd1)   read_src_a_fn = {16'd0, gv[15:0]};
                else                       read_src_a_fn = gv;
            end else begin
                case (rcode)
                    REG_NONE, REG_ZERO: read_src_a_fn = 32'd0;
                    REG_ONES:           read_src_a_fn = 32'hFFFF_FFFF;
                    REG_MEM_VAL:        read_src_a_fn = mem_val;
                    REG_MAR_SREG,
                    REG_ES, REG_CS, REG_SS, REG_DS,
                    REG_FS, REG_GS, REG_TR, REG_LDTR:
                                        read_src_a_fn = {16'd0, sreg_sel_v};
                    REG_T0, REG_T1, REG_T2, REG_T3:
                                        read_src_a_fn = tv[2'(rcode - REG_T0)];
                    REG_TMPA:           read_src_a_fn = tmpa_v;
                    REG_TMP_SEL:        read_src_a_fn = {16'd0, tmp_sel_v};
                    REG_IMM_MAR:        read_src_a_fn = m.imm;
                    REG_IMM_MAR2:       read_src_a_fn = {16'd0, m.imm2};
                    REG_IMM_UOP:        read_src_a_fn = {{17{imm15[14]}}, imm15};
                    REG_NEXT_EIP:       read_src_a_fn = (cs32_now || sz_enc == 2'd2)
                                                      ? next_eip_raw : {16'd0, next_eip_raw[15:0]};
                    REG_MACRO_EIP:      read_src_a_fn = meip;
                    REG_OSZ_BYTES:      read_src_a_fn = m.osz32 ? 32'd4 : 32'd2;
                    REG_CR0:            read_src_a_fn = cr0_v | 32'h0000_0010;
                    default:            read_src_a_fn = 32'd0;
                endcase
            end
        end
    endfunction

    function automatic logic [31:0] read_src_b_fn(
        input logic        is_gpr,
        input logic [2:0]  gidx,
        input logic        is_hi8,
        input logic [1:0]  sz_enc,
        input logic [5:0]  rcode,
        input logic [31:0] mem_val,
        input logic [14:0] imm15,
        input z486_mar_t  m,
        input logic [31:0] g [0:7],
        input logic [31:0] tv [0:5],
        input logic [31:0] next_eip_raw,
        input logic        cs32_now,
        input logic        efl_df
    );
        logic [31:0] gv, el_b;
        begin
            gv = g[gidx];
            if (is_gpr) begin
                if (is_hi8)                read_src_b_fn = {24'd0, gv[15:8]};
                else if (sz_enc == 2'd0)   read_src_b_fn = {24'd0, gv[7:0]};
                else if (sz_enc == 2'd1)   read_src_b_fn = {16'd0, gv[15:0]};
                else                       read_src_b_fn = gv;
            end else begin
                case (rcode)
                    REG_NONE, REG_ZERO: read_src_b_fn = 32'd0;
                    REG_ONES:           read_src_b_fn = 32'hFFFF_FFFF;
                    REG_MEM_VAL:        read_src_b_fn = mem_val;
                    REG_T0:             read_src_b_fn = tv[0];
                    REG_T1:             read_src_b_fn = tv[1];
                    REG_IMM_MAR:        read_src_b_fn = m.imm;
                    REG_IMM_UOP:        read_src_b_fn = {{17{imm15[14]}}, imm15};
                    REG_NEXT_EIP:       read_src_b_fn = (cs32_now || sz_enc == 2'd2)
                                                      ? next_eip_raw : {16'd0, next_eip_raw[15:0]};
                    REG_OSZ_BYTES:      read_src_b_fn = m.osz32 ? 32'd4 : 32'd2;
                    REG_ASZ_STRIDE: begin
                        el_b          = !m.opcode[0] ? 32'd1 : (m.osz32 ? 32'd4 : 32'd2);
                        read_src_b_fn = efl_df ? (32'd0 - el_b) : el_b;
                    end
                    default:            read_src_b_fn = 32'd0;
                endcase
            end
        end
    endfunction
    // synthesis translate_on

    function automatic logic eval_cc4_fn(input logic [31:0] f, input logic [3:0] cc4);
        logic cf, pf, zf, sf, of_f;
        begin
            cf   = f[EFL_BIT_CF];
            pf   = f[EFL_BIT_PF];
            zf   = f[EFL_BIT_ZF];
            sf   = f[EFL_BIT_SF];
            of_f = f[EFL_BIT_OF];
            case (cc4)
                4'h0: eval_cc4_fn = of_f;
                4'h1: eval_cc4_fn = !of_f;
                4'h2: eval_cc4_fn = cf;
                4'h3: eval_cc4_fn = !cf;
                4'h4: eval_cc4_fn = zf;
                4'h5: eval_cc4_fn = !zf;
                4'h6: eval_cc4_fn = cf || zf;
                4'h7: eval_cc4_fn = !cf && !zf;
                4'h8: eval_cc4_fn = sf;
                4'h9: eval_cc4_fn = !sf;
                4'hA: eval_cc4_fn = pf;
                4'hB: eval_cc4_fn = !pf;
                4'hC: eval_cc4_fn = (sf != of_f);
                4'hD: eval_cc4_fn = (sf == of_f);
                4'hE: eval_cc4_fn = zf || (sf != of_f);
                4'hF: eval_cc4_fn = !zf && (sf == of_f);
            endcase
        end
    endfunction

    function automatic logic eval_ucond_fn(
        input logic [4:0]  ucond,
        input logic [31:0] f,
        input logic        pe_v,
        input logic        vm_v,
        input logic [1:0]  cpl_v,
        input z486_mar_t  m,
        input logic        ss_db,
        input logic        ecx_zero_v,
        input logic        t0_zero_v,
        input logic        t0_neg_v,
        input logic        t0_bit0_v,
        input logic        palt_v,
        input logic        palt2_v,
        input logic        irq_ev_v
    );
        logic [1:0]  iopl;
        begin
            iopl    = f[13:12];
            case (ucond)
                UCOND_MAR_CC:    eval_ucond_fn = eval_cc4_fn(f, m.opcode[3:0]);
                UCOND_Z:         eval_ucond_fn = f[EFL_BIT_ZF];
                UCOND_NZ:        eval_ucond_fn = !f[EFL_BIT_ZF];
                UCOND_C:         eval_ucond_fn = f[EFL_BIT_CF];
                UCOND_NC:        eval_ucond_fn = !f[EFL_BIT_CF];
                UCOND_S:         eval_ucond_fn = f[EFL_BIT_SF];
                UCOND_NS:        eval_ucond_fn = !f[EFL_BIT_SF];
                UCOND_O:         eval_ucond_fn = f[EFL_BIT_OF];
                UCOND_NO:        eval_ucond_fn = !f[EFL_BIT_OF];
                UCOND_PE:        eval_ucond_fn = pe_v;
                UCOND_RM:        eval_ucond_fn = !pe_v;
                UCOND_VM:        eval_ucond_fn = vm_v;
                UCOND_NVM:       eval_ucond_fn = !vm_v;
                UCOND_CPL0:      eval_ucond_fn = (cpl_v == 2'd0) && !vm_v;
                UCOND_NCPL0:     eval_ucond_fn = (cpl_v != 2'd0) || vm_v;
                UCOND_IOPL_OK:   eval_ucond_fn = vm_v ? (iopl == 2'd3) : (!pe_v || (cpl_v <= iopl));
                UCOND_OSZ32:     eval_ucond_fn = m.osz32;
                UCOND_ASZ32:     eval_ucond_fn = m.asz32;
                UCOND_SASZ32:    eval_ucond_fn = ss_db;
                UCOND_ECX_Z:     eval_ucond_fn = ecx_zero_v;
                UCOND_ECX_NZ:    eval_ucond_fn = !ecx_zero_v;
                UCOND_T0_Z:      eval_ucond_fn = t0_zero_v;
                UCOND_T0_NZ:     eval_ucond_fn = !t0_zero_v;
                UCOND_T0_NEG:    eval_ucond_fn = t0_neg_v;
                UCOND_T0_BIT0:   eval_ucond_fn = t0_bit0_v;
                UCOND_PROT_ALT:  eval_ucond_fn = palt_v;
                UCOND_PROT_ALT2: eval_ucond_fn = palt2_v;
                UCOND_REPZ_CONT: eval_ucond_fn = !ecx_zero_v && !irq_ev_v &&
                                                 ((m.rep_pfx == 2'd2) ? !f[EFL_BIT_ZF] : f[EFL_BIT_ZF]);
                UCOND_REP_CONT:  eval_ucond_fn = !ecx_zero_v && !irq_ev_v;
                UCOND_REP_STOP:  eval_ucond_fn = ecx_zero_v ||
                                                 ((m.rep_pfx == 2'd2) ? f[EFL_BIT_ZF] : !f[EFL_BIT_ZF]);
                UCOND_IRQ_PEND:  eval_ucond_fn = irq_ev_v;
                UCOND_ALWAYS:    eval_ucond_fn = 1'b1;
                default:         eval_ucond_fn = 1'b0;
            endcase
        end
    endfunction

    function automatic logic [3:0] dbg_exec_match_fn(
        input logic [31:0] fetch_lin,
        input logic [31:0] dr_a [0:3],
        input logic [31:0] dr7_v
    );
        logic [3:0] m;
        begin
            m = 4'd0;
            for (int n = 0; n < 4; n++) begin
                logic [1:0] rw, dlen;
                logic [3:0] fbe, rbe;
                rw   = dr7_v[(16 + 4*n) +: 2];
                dlen = dr7_v[(18 + 4*n) +: 2];
                if (rw == 2'd0 && (fetch_lin[31:2] == dr_a[n][31:2])) begin
                    fbe = 4'd1 << fetch_lin[1:0];
                    rbe = (dlen == 2'd0) ? (4'd1 << dr_a[n][1:0]) :
                          (dlen == 2'd1) ? (dr_a[n][1] ? 4'hC : 4'h3) : 4'hF;
                    if ((fbe & rbe) != 4'd0) m[n] = 1'b1;
                end
            end
            dbg_exec_match_fn = m;
        end
    endfunction

    // Predecode effective ALU op at D2->EX / MSROM->EX (eliminates OP_MAR_ALU fo=214 cone in EX!)
    function automatic logic [5:0] resolve_eff_op_fn(input logic [5:0] op_in, input z486_mar_t m);
        logic [2:0] alu3;
        begin
            if (op_in == OP_CMPXCHG_STEP) begin
                resolve_eff_op_fn = OP_CMP;
            end else if (op_in == OP_MAR_ALU) begin
                alu3 = (m.opcode[7] && m.has_modrm) ? m.reg_f : m.opcode[5:3];
                case (alu3)
                    3'd0: resolve_eff_op_fn = OP_ADD;
                    3'd1: resolve_eff_op_fn = OP_OR;
                    3'd2: resolve_eff_op_fn = OP_ADC;
                    3'd3: resolve_eff_op_fn = OP_SBB;
                    3'd4: resolve_eff_op_fn = OP_AND;
                    3'd5: resolve_eff_op_fn = OP_SUB;
                    3'd6: resolve_eff_op_fn = OP_XOR;
                    3'd7: resolve_eff_op_fn = OP_CMP;
                endcase
            end else begin
                resolve_eff_op_fn = op_in;
            end
        end
    endfunction

    // Single-cycle ALU/Bit/Convert Core (split arith_o vs nonarith_o -> 1-LUT mux after Add7, -1.6ns!)
    function automatic void alu_core_fn(
        input  logic [5:0]  eff_op,
        input  logic [3:0]  na_sel,
        input  logic        is_sub,
        input  logic        use_cf,
        input  logic [1:0]  sz_enc,
        input  logic [31:0] a_in,
        input  logic [31:0] b_in,
        input  logic [4:0]  bt_idx_in,
        input  logic [2:0]  fctl,
        input  logic [31:0] efl_in,
        output logic [31:0] arith_o,
        output logic [31:0] nonarith_o,
        output logic [31:0] efl_o,
        output logic        upd_szp_o
    );
        logic [31:0] wm, b_raw, a_term, b_term, r, f;
        logic [32:0] full;
        logic        is_b8, is_b16, is_neg, cin, cin_term, msb_a, msb_b, msb_a_e, msb_b_e, msb_r, c8, c16, cf_o, of_o, af_o, upd_szp;
        begin
            is_b8   = (sz_enc == 2'd0);
            is_b16  = (sz_enc == 2'd1);
            is_neg  = (eff_op == OP_NEG);
            upd_szp = 1'b0;

            wm = is_b8 ? 32'h0000_00FF : (is_b16 ? 32'h0000_FFFF : 32'hFFFF_FFFF);
            b_raw    = (eff_op == OP_INC || eff_op == OP_DEC) ? 32'd1 : b_in;
            cin      = use_cf ? efl_in[EFL_BIT_CF] : 1'b0;
            a_term   = is_neg ? ~a_in : a_in;
            b_term   = is_neg ? 32'd0 : (is_sub ? ~b_raw : b_raw);
            cin_term = is_neg ? 1'b1  : (is_sub ? ~cin : cin);
            full     = {1'b0, a_term} + {1'b0, b_term} + {32'd0, cin_term};
            arith_o  = full[31:0] & wm;
            f        = efl_in;

            // Balanced 2-half non-arith mux + shared trailing & wm (cuts 3 LUTs off ga_fmt[7] -> alu_res_c -> w0_val_r & -50 ALMs!)
            begin
                logic [31:0] r_log, r_ext;
                case (na_sel[2:0])
                    3'd1:    r_log = a_in;
                    3'd2:    r_log = a_in | b_in;
                    3'd3:    r_log = a_in ^ b_in;
                    3'd4:    r_log = a_in & b_in;
                    3'd5:    r_log = ~a_in;
                    default: r_log = 32'd0;
                endcase
                case (na_sel)
                    4'd6:    r_ext = {24'd0, a_in[7:0]};
                    4'd7:    r_ext = {{24{a_in[7]}}, a_in[7:0]};
                    4'd8:    r_ext = {16'd0, a_in[15:0]};
                    4'd9:    r_ext = {{16{a_in[15]}}, a_in[15:0]};
                    4'd10:   r_ext = is_b16 ? {16'd0, {8{a_in[7]}}, a_in[7:0]}
                                            : {{16{a_in[15]}}, a_in[15:0]};
                    4'd11:   r_ext = {a_in[7:0], a_in[15:8], a_in[23:16], a_in[31:24]};
                    4'd12:   r_ext = {32{is_b16 ? a_in[15] : a_in[31]}};
                    default: r_ext = 32'd0;
                endcase
                r = ((na_sel[3] || (na_sel[2:1] == 2'b11)) ? r_ext : r_log) & wm;
            end

            case (eff_op)
                OP_ADD, OP_ADC, OP_INC, OP_XADD_ALU,
                OP_SUB, OP_CMP, OP_SBB, OP_DEC, OP_NEG: begin
                    if (fctl != FLG_NONE) begin
                        msb_a   = is_b8 ? a_in[7]  : (is_b16 ? a_in[15]  : a_in[31]);
                        msb_b   = is_b8 ? b_raw[7] : (is_b16 ? b_raw[15] : b_raw[31]);
                        msb_a_e = is_neg ? 1'b0  : msb_a;
                        msb_b_e = is_neg ? msb_a : msb_b;
                        msb_r   = is_b8 ? full[7] : (is_b16 ? full[15] : full[31]);
                        c8      = full[8]  ^ a_term[8]  ^ b_term[8];
                        c16     = full[16] ^ a_term[16] ^ b_term[16];
                        cf_o    = is_sub ^ (is_b8 ? c8 : (is_b16 ? c16 : full[32]));
                        af_o    = a_in[4] ^ (is_neg ? 1'b0 : b_raw[4]) ^ full[4];
                        of_o    = ((msb_a_e ^ msb_b_e) == is_sub) & (msb_a_e ^ msb_r);
                        upd_szp = 1'b1;
                        f[EFL_BIT_AF] = af_o;
                        f[EFL_BIT_OF] = of_o;
                        if (fctl == FLG_ARITH || is_neg) f[EFL_BIT_CF] = cf_o;
                    end
                end

                OP_OR, OP_AND, OP_TEST, OP_XOR: begin
                    if (fctl != FLG_NONE) begin
                        upd_szp       = 1'b1;
                        f[EFL_BIT_CF] = 1'b0;
                        f[EFL_BIT_OF] = 1'b0;
                        f[EFL_BIT_AF] = 1'b0;
                    end
                end

                default: ;
            endcase

            nonarith_o = r;
            efl_o      = f;
            upd_szp_o  = upd_szp;
        end
    endfunction

    // Combinational BCD ops (DAA, DAS, AAA, AAS; 3-bit sub kills 15-bit Equal390/391 -> WideNor1 -2.15ns!)
    function automatic void bcd_comb_fn(
        input  logic [2:0]  sub,
        input  logic [31:0] ax_in,
        input  logic [31:0] efl_in,
        output logic [31:0] res_o,
        output logic [31:0] efl_o
    );
        logic [7:0]  al, ah, adj8, r8;
        logic        af, cf, lo_adj, hi_adj, lo_c, cond, of8;
        logic [15:0] sum16;
        begin
            al    = ax_in[7:0];
            ah    = ax_in[15:8];
            af    = efl_in[EFL_BIT_AF];
            cf    = efl_in[EFL_BIT_CF];
            efl_o = efl_in;
            res_o = {16'd0, ax_in[15:0]};

            case (sub)
                BCD_DAA[2:0]: begin
                    lo_adj = (al[3:0] > 4'd9) || af;
                    hi_adj = (al > 8'h99) || cf;
                    lo_c   = lo_adj && (al > 8'hF9);
                    adj8   = (lo_adj ? 8'h06 : 8'h00) | (hi_adj ? 8'h60 : 8'h00);
                    r8     = al + adj8;
                    efl_o[EFL_BIT_SF] = r8[7];
                    efl_o[EFL_BIT_ZF] = (r8 == 8'd0);
                    efl_o[EFL_BIT_PF] = ~(^r8);
                    efl_o[EFL_BIT_AF] = lo_adj;
                    efl_o[EFL_BIT_CF] = hi_adj || lo_c;
                    efl_o[EFL_BIT_OF] = 1'b0;
                    res_o             = {24'd0, r8};
                end
                BCD_DAS[2:0]: begin
                    lo_adj = (al[3:0] > 4'd9) || af;
                    hi_adj = (al > 8'h99) || cf;
                    lo_c   = lo_adj && (al < 8'h06);
                    adj8   = (lo_adj ? 8'h06 : 8'h00) | (hi_adj ? 8'h60 : 8'h00);
                    r8     = al - adj8;
                    efl_o[EFL_BIT_SF] = r8[7];
                    efl_o[EFL_BIT_ZF] = (r8 == 8'd0);
                    efl_o[EFL_BIT_PF] = ~(^r8);
                    efl_o[EFL_BIT_AF] = lo_adj;
                    efl_o[EFL_BIT_CF] = hi_adj || lo_c;
                    efl_o[EFL_BIT_OF] = 1'b0;
                    res_o             = {24'd0, r8};
                end
                BCD_AAA[2:0]: begin
                    cond  = (al[3:0] > 4'd9) || af;
                    sum16 = ax_in[15:0] + (cond ? 16'h0106 : 16'h0000);
                    adj8  = cond ? 8'h06 : 8'h00;
                    r8    = al + adj8;
                    of8   = (~(al[7] ^ adj8[7])) & (al[7] ^ r8[7]);
                    efl_o[EFL_BIT_AF] = cond;
                    efl_o[EFL_BIT_CF] = cond;
                    efl_o[EFL_BIT_OF] = of8;
                    res_o             = {16'd0, sum16 & 16'hFF0F};
                end
                BCD_AAS[2:0]: begin
                    cond  = (al[3:0] > 4'd9) || af;
                    sum16 = ax_in[15:0] - (cond ? 16'h0106 : 16'h0000);
                    adj8  = cond ? 8'h06 : 8'h00;
                    r8    = al - adj8;
                    of8   = (al[7] ^ adj8[7]) & (al[7] ^ r8[7]);
                    efl_o[EFL_BIT_AF] = cond;
                    efl_o[EFL_BIT_CF] = cond;
                    efl_o[EFL_BIT_OF] = of8;
                    res_o             = {16'd0, sum16 & 16'hFF0F};
                end
                default: ;
            endcase
        end
    endfunction

    // =========================================================================
    // D2 1-Entry Fall-Through Skid Buffer (`iq_*`) & Decode-Time Fault Priority
    // Breaks all combinational EX -> D1/ROM/PF stall paths (d2_ready = 2 FFs!)
    // =========================================================================
    wire [79:0] d2_uop_raw_in    = d2_mar.grp_valid ? disp_grp_uop  : disp_op_uop;
    wire [5:0]  d2_disp_attr_in  = d2_mar.grp_valid ? disp_grp_attr : disp_op_attr;
    wire [2:0]  d2_rep_slot_in   = d2_mar.grp_valid ? 3'd0          : disp_op_rep;
    z486_uop_t d2_uop_in;
    assign      d2_uop_in        = z486_uop_t'(d2_uop_raw_in);
    wire        d2_is_rep_str_in = (d2_mar.rep_pfx != 2'd0) && ((d2_disp_attr_in & DISP_FLAG_REP_STR) != 6'd0);
    wire        d2_is_msrom_in   = d2_uop_raw_in[79] || d2_is_rep_str_in;

    (* maxfan = 32 *) reg skid_valid;
    z486_mar_t    skid_mar;
    z486_ea_ctl_t skid_ea_ctl;
    reg  [2:0]  skid_fast_amode;
    reg         skid_fast_is_push;
    reg         skid_fast_is_leave;
    reg         skid_fast_is_pop_mem;
    reg         skid_fast_uses_vipt;
    reg  [31:0] skid_macro_eip;
    reg  [1:0]  skid_fetch_fkind;
    reg  [2:0]  skid_fetch_pfcode;
    reg         skid_pred_taken;
    reg  [1:0]  skid_pred_ctr;
    reg  [11:0] skid_pred_pht_idx;
    reg  [31:0] skid_pred_tgt;
    reg  [1:0]  skid_rsb_sp;
    reg  [2:0]  skid_rsb_cnt;
    reg         skid_fused_v;
    reg  [3:0]  skid_fused_cc;
    reg  [31:0] skid_fused_rel;
    reg  [2:0]  skid_fused_len0;
    reg  [79:0] skid_uop_raw;
    reg  [5:0]  skid_disp_attr;
    reg  [2:0]  skid_rep_slot;
    reg         skid_is_rep_str;
    reg         skid_is_msrom;
    reg  [7:0]  skid_addr_gmask;
    reg  [7:0]  skid_ea_gmask;

    assign d2_ready = !skid_valid || !d2_valid;

    wire        iq_valid        = (skid_valid || d2_valid) && !ex_flush_pipe_r;
    z486_mar_t    iq_mar;
    z486_ea_ctl_t iq_ea_ctl;
    assign      iq_mar          = skid_valid ? skid_mar          : d2_mar;
    assign      iq_ea_ctl       = skid_valid ? skid_ea_ctl       : d2_ea_ctl_in;
    wire [2:0]  iq_fast_amode   = skid_valid ? skid_fast_amode   : d2_fast_amode_in;
    wire        iq_fast_is_push    = skid_valid ? skid_fast_is_push    : d2_fast_is_push_in;
    wire        iq_fast_is_leave   = skid_valid ? skid_fast_is_leave   : d2_fast_is_leave_in;
    wire        iq_fast_is_pop_mem = skid_valid ? skid_fast_is_pop_mem : d2_fast_is_pop_mem_in;
    wire        iq_fast_uses_vipt  = skid_valid ? skid_fast_uses_vipt  : d2_fast_uses_vipt_in;
    wire [31:0] iq_macro_eip    = skid_valid ? skid_macro_eip    : d2_macro_eip;
    wire [1:0]  iq_fetch_fkind  = skid_valid ? skid_fetch_fkind  : d2_fetch_fkind;
    wire [2:0]  iq_fetch_pfcode = skid_valid ? skid_fetch_pfcode : d2_fetch_pfcode;
    wire        iq_pred_taken   = skid_valid ? skid_pred_taken   : d2_pred_taken;
    wire [1:0]  iq_pred_ctr     = skid_valid ? skid_pred_ctr     : d2_pred_ctr;
    wire [11:0] iq_pred_pht_idx = skid_valid ? skid_pred_pht_idx : d2_pred_pht_idx;
    wire [31:0] iq_pred_tgt     = skid_valid ? skid_pred_tgt     : d2_pred_tgt;
    wire [1:0]  iq_rsb_sp       = skid_valid ? skid_rsb_sp       : d2_rsb_sp;
    wire [2:0]  iq_rsb_cnt      = skid_valid ? skid_rsb_cnt      : d2_rsb_cnt;
    wire        iq_fused_v      = skid_valid ? skid_fused_v      : d2_fused_v;
    wire [3:0]  iq_fused_cc     = skid_valid ? skid_fused_cc     : d2_fused_cc;
    wire [31:0] iq_fused_rel    = skid_valid ? skid_fused_rel    : d2_fused_rel;
    wire [2:0]  iq_fused_len0   = skid_valid ? skid_fused_len0   : d2_fused_len0;
    wire [79:0] iq_uop_raw      = skid_valid ? skid_uop_raw      : d2_uop_raw_in;
    wire [5:0]  iq_disp_attr    = skid_valid ? skid_disp_attr    : d2_disp_attr_in;
    wire [2:0]  iq_rep_slot     = skid_valid ? skid_rep_slot     : d2_rep_slot_in;

    wire        iq_is_rep_str   = skid_valid ? skid_is_rep_str   : d2_is_rep_str_in;
    wire        iq_is_msrom     = skid_valid ? skid_is_msrom     : d2_is_msrom_in;
    z486_uop_t iq_uop;
    assign iq_uop = z486_uop_t'(iq_uop_raw);

    // Stage-A2 MSROM entry & Fetch/Decode/Breakpoint Fault Priority (evaluated on registered a1_r!)
    wire [79:0] a2_uop_raw = a1_r.uop;
    logic [10:0] a2_msrom_entry;
    always_comb begin
        if (a1_r.is_rep_str) begin
            case (a1_r.rep_slot)
                3'd1:    a2_msrom_entry = ENTRY_REP_INS;
                3'd2:    a2_msrom_entry = ENTRY_REP_OUTS;
                3'd3:    a2_msrom_entry = ENTRY_REP_MOVS;
                3'd4:    a2_msrom_entry = ENTRY_REP_CMPS;
                3'd5:    a2_msrom_entry = ENTRY_REP_STOS;
                3'd6:    a2_msrom_entry = ENTRY_REP_LODS;
                3'd7:    a2_msrom_entry = ENTRY_REP_SCAS;
                default: a2_msrom_entry = !pe ? a2_uop_raw[32:22] : (vm ? a2_uop_raw[10:0] : a2_uop_raw[21:11]);
            endcase
        end else begin
            a2_msrom_entry = !pe ? a2_uop_raw[32:22] : (vm ? a2_uop_raw[10:0] : a2_uop_raw[21:11]);
        end
    end

    // Hardware instruction breakpoint check (486 PRM Ch. 11):
    // When DR7[7:0]!=0, EX_IDLE checks EFLAGS.RF (skip if 1) or registers CS.base+a1_r.macro_eip then dbg_exec_match_fn.
    // Keeping EFLAGS[16] strictly inside EX_IDLE severs EFLAGS[16] from a2_to_m_fire / m_r / a1_r (0.00% IPC impact when DR7==0!).
    wire       dr7_any_en_now = dr7_any_en_r;
    wire       bp_chk_req     = dr7_any_en_now;
    wire       bp_chk_ok      = !bp_chk_req || bp_chk_done_r;
    wire [3:0] dr7_en_bits    = { |DR7[7:6], |DR7[5:4], |DR7[3:2], |DR7[1:0] };
    wire [3:0] a2_bp_hit_m    = bp_chk_done_r ? bp_chk_hit_r : 4'd0;
    wire       a2_bp_fault    = bp_chk_done_r && bp_chk_any_hit_r;

    // Pre-register non-BP Fetch & Decode Fault Priority in Stage A1 (`iq_* -> a1_r`):
    // kills a1_r.mar.lock_pfx -> a2_non_bp_fault -> a2_to_m_static -> iq_to_a1_fire -> a1_r.*|ena (-1.535ns)!
    logic        a1_in_non_bp_fault;
    logic [7:0]  a1_in_fault_vec;
    logic        a1_in_fault_herr;
    logic [15:0] a1_in_fault_err;
    always_comb begin
        a1_in_non_bp_fault = 1'b0;
        a1_in_fault_vec    = 8'd0;
        a1_in_fault_herr   = 1'b0;
        a1_in_fault_err    = 16'd0;
        if (iq_fetch_fkind == 2'd2) begin
            a1_in_non_bp_fault = 1'b1;
            a1_in_fault_vec    = 8'd14;
            a1_in_fault_herr   = 1'b1;
            a1_in_fault_err    = {13'd0, iq_fetch_pfcode};
        end else if (iq_fetch_fkind == 2'd1) begin
            a1_in_non_bp_fault = 1'b1;
            a1_in_fault_vec    = 8'd13;
            a1_in_fault_herr   = 1'b1;
        end else if ((iq_disp_attr & DISP_FLAG_UD) != 6'd0) begin
            a1_in_non_bp_fault = 1'b1;
            a1_in_fault_vec    = 8'd6;
        end else if (iq_mar.lock_pfx && ((iq_disp_attr & DISP_FLAG_LOCK_OK) == 6'd0)) begin
            a1_in_non_bp_fault = 1'b1;
            a1_in_fault_vec    = 8'd6;
        end else if (((iq_disp_attr & DISP_FLAG_PM_ONLY) != 6'd0) && !pe_novm_r) begin
            a1_in_non_bp_fault = 1'b1;
            a1_in_fault_vec    = 8'd6;
        end else if (((iq_disp_attr & DISP_FLAG_CPL0) != 6'd0) && pm_not_cpl0_r) begin
            a1_in_non_bp_fault = 1'b1;
            a1_in_fault_vec    = 8'd13;
            a1_in_fault_herr   = 1'b1;
        end
    end

    wire         a2_non_bp_fault = a1_r.non_bp_fault;
    wire         a2_any_fault    = a2_bp_fault || a2_non_bp_fault;
    wire  [7:0]  a2_fault_vec    = a2_bp_fault ? 8'd1  : a1_r.fault_vec;
    wire         a2_fault_herr   = !a2_bp_fault && a1_r.fault_herr;
    wire [15:0]  a2_fault_err    = a2_bp_fault ? 16'd0 : a1_r.fault_err;

    // =========================================================================
    // Address & Hazard Helper Functions (D2 -> EX1 Pre-Registration & 0-AGI)
    // =========================================================================
    function automatic logic uop_uses_vipt_fn(input z486_uop_t u);
        begin
            uop_uses_vipt_fn =
                (u.mem_op == MEM_LOAD)        || (u.mem_op == MEM_POP)         ||
                (u.mem_op == MEM_LOAD_ZEXT8)  || (u.mem_op == MEM_LOAD_SEXT8)  ||
                (u.mem_op == MEM_LOAD_ZEXT16) || (u.mem_op == MEM_LOAD_SEXT16) ||
                (u.mem_op == MEM_LOAD_SYS)    || (u.mem_op == MEM_STORE)       ||
                (u.mem_op == MEM_PUSH)        || (u.mem_op == MEM_STORE_SYS)   ||
                (u.mem_op == MEM_RMW)         || (u.mem_op == MEM_PROBE_W)     ||
                (u.op == OP_X87_DISPATCH && u.imm15 == X87_PREP_STORE);
        end
    endfunction

    function automatic logic uop_has_mem_addr_fn(input z486_uop_t u);
        begin
            uop_has_mem_addr_fn =
                ((u.mem_op != MEM_NONE) && (u.mem_op != MEM_IO_RD) && (u.mem_op != MEM_IO_WR)) ||
                (u.op == OP_X87_DISPATCH) || (u.op == OP_LEA) || (u.op == OP_EA_CALC) || (u.op == OP_BT_EA);
        end
    endfunction

    // synthesis translate_off
    function automatic void calc_uop_addr_fn(
        input  z486_uop_t    u,
        input  z486_mar_t    m,
        input  logic          is_ms_cand,
        input  logic [2:0]    amode_fast,
        input  logic [2:0]    seg_sel_fast,
        input  logic [2:0]    ms_seg_sel,
        input  logic          is_push_fast,
        input  logic          is_leave_fast,
        input  logic [31:0]   g [0:7],
        input  logic [31:0]   iq_ea_off_in,
        input  logic [31:0]   iq_ea_lin_in,
        input  logic [31:0]   a1_def_base_in,
        input  logic [31:0]   ms_ea_off_in,
        input  logic [31:0]   ms_ea_lin_in,
        input  logic [31:0]   fast_esi,
        input  logic [31:0]   fast_edi,
        input  z486_seg_t    s [0:7],
        input  logic [31:0]   tmpa_v,
        input  logic [31:0]   ss_base_plus_sp,
        input  logic signed [5:0] stk_d_base_in,
        output logic          slin_o,
        output logic [2:0]    sidx_o,
        output logic [31:0]   off_o,
        output logic [31:0]   lin_o,
        output logic [31:0]   ea_off_o,
        output logic          adv_esi_o,
        output logic          adv_edi_o
    );
        logic        s32, use_ea_lin, use_stk_lin, tmpa_slin, stk_lin16_c16;
        logic [2:0]  def_sidx, tmpa_sidx, ms_other_sidx;
        logic [15:0] stk_lin16_hi;
        logic [31:0] def_base, tmpa_base, ms_other_base, ea_off_sel, ea_lin_sel;
        logic [31:0] sp_raw, stk_off, stk_lin32, stk_lin_eff;
        logic [31:0] leave_off, esi_off, edi_off, bx_v, al_v, bxal_off;
        logic [31:0] other_base, other_off, other_lin, non_ea_off;
        logic signed [5:0] stk_d_m2, stk_d_m4, stk_d;
        begin
            s32               = s[ZSEG_SS].flags[7];
            def_sidx          = m.eff_data_seg;
            resolve_seg_fn(m, seg_sel_fast, slin_o, sidx_o);
            resolve_seg_fn(m, ms_seg_sel, tmpa_slin, tmpa_sidx);
            // Decouple pure-FF s[def_sidx].base from u_ucode_rom ADDR_TMPA mux (cuts -1.5ns off u_ucode_rom -> ex_mem_lin_r!)
            def_base          = is_ms_cand ? s[def_sidx].base : a1_def_base_in;
            ms_other_sidx     = tmpa_sidx;
            ms_other_base     = s[tmpa_sidx].base;
            tmpa_base         = tmpa_slin ? 32'd0 : ms_other_base;

            // MSROM ADDR_EA uops read registered ex_ms_ea_off_r / ex_ms_ea_lin_r latched at MSROM entry
            // (100% severs use_ms_cand_r from AG's ADDR_EA adder cone!).
            ea_off_sel    = is_ms_cand ? ms_ea_off_in : iq_ea_off_in;
            ea_lin_sel    = is_ms_cand ? ms_ea_lin_in : iq_ea_lin_in;
            ea_off_o      = ea_off_sel;

            // Stack PUSH / POP / LEAVE: single-adder 16b & 32b stack linear address!
            stk_d_m2      = stk_d_base_in - 6'sd2;
            stk_d_m4      = stk_d_base_in - 6'sd4;
            stk_d         = is_push_fast ? (m.osz32 ? stk_d_m4 : stk_d_m2) : stk_d_base_in;
            sp_raw        = g[4] + {{26{stk_d[5]}}, stk_d};
            stk_off       = s32 ? sp_raw : {16'd0, sp_raw[15:0]};
            stk_lin32     = ss_base_plus_sp + {{26{stk_d[5]}}, stk_d};
            stk_lin16_c16 = (stk_lin32[15:0] < s[ZSEG_SS].base[15:0]);
            stk_lin16_hi  = stk_lin16_c16 ? (s[ZSEG_SS].base[31:16] + 16'd1) : s[ZSEG_SS].base[31:16];
            stk_lin_eff   = s32 ? stk_lin32 : {stk_lin16_hi, stk_lin32[15:0]};
            leave_off     = s32 ? g[5] : {16'd0, g[5][15:0]};

            // String & XLAT offsets (all non-EA/non-STK linear adds share ONE other_base + other_off adder)
            esi_off  = m.asz32 ? fast_esi : {16'd0, fast_esi[15:0]};
            edi_off  = m.asz32 ? fast_edi : {16'd0, fast_edi[15:0]};
            bx_v     = m.asz32 ? g[3] : {16'd0, g[3][15:0]};
            al_v     = {24'd0, g[0][7:0]};
            bxal_off = m.asz32 ? (bx_v + al_v) : {16'd0, 16'(bx_v + al_v)};

            non_ea_off     = 32'd0;
            other_base     = def_base;
            other_off      = 32'd0;
            use_ea_lin     = 1'b0;
            use_stk_lin    = 1'b0;
            adv_esi_o      = 1'b0;
            adv_edi_o      = 1'b0;

            case (amode_fast)
                ADDR_EA: begin
                    other_base = 32'd0;
                    other_off  = 32'd0;
                    use_ea_lin = 1'b1;
                end
                ADDR_STACK: begin
                    slin_o     = 1'b0;
                    sidx_o     = ZSEG_SS;
                    other_base = s[ZSEG_SS].base;
                    if (is_leave_fast) begin
                        non_ea_off = leave_off;
                        other_off  = leave_off;
                    end else begin
                        non_ea_off  = stk_off;
                        other_off   = 32'd0;
                        use_stk_lin = 1'b1;
                    end
                end
                ADDR_TMPA: begin
                    non_ea_off = tmpa_v;
                    other_base = tmpa_base;
                    other_off  = tmpa_v;
                end
                ADDR_ESI: begin
                    non_ea_off = esi_off;
                    other_base = def_base;
                    other_off  = esi_off;
                    adv_esi_o  = (u.mem_op != MEM_NONE) && (u.mem_op != MEM_IO_RD) && (u.mem_op != MEM_IO_WR);
                end
                ADDR_EDI: begin
                    slin_o     = 1'b0;
                    sidx_o     = ZSEG_ES;
                    non_ea_off = edi_off;
                    other_base = s[ZSEG_ES].base;
                    other_off  = edi_off;
                    adv_edi_o  = (u.mem_op != MEM_NONE) && (u.mem_op != MEM_IO_RD) && (u.mem_op != MEM_IO_WR);
                end
                ADDR_EBX_AL: begin
                    non_ea_off = bxal_off;
                    other_base = def_base;
                    other_off  = bxal_off;
                end
                default: begin
                    non_ea_off = 32'd0;
                    other_base = 32'd0;
                    other_off  = 32'd0;
                end
            endcase
            off_o     = use_ea_lin  ? ea_off_sel  : non_ea_off;
            other_lin = other_base + other_off;
            lin_o     = use_ea_lin  ? ea_lin_sel  :
                        use_stk_lin ? stk_lin_eff :
                                      other_lin;
        end
    endfunction
    // synthesis translate_on

    function automatic logic [7:0] uop_addr_gpr_mask_core_fn(
        input z486_mar_t    m,
        input z486_ea_ctl_t ea_ctl,
        input logic [2:0]   amode_fast,
        input logic         is_leave_fast,
        input logic         is_pop_ea_fast,
        input logic         uses_addr_fast
    );
        logic [7:0] msk, ea_msk;
        begin
            msk    = 8'd0;
            ea_msk = 8'd0;
            if (!m.moffs) begin
                if (ea_ctl.bs_en) ea_msk = ea_msk | (8'd1 << ea_ctl.bs_idx);
                if (ea_ctl.ix_en) ea_msk = ea_msk | (8'd1 << ea_ctl.ix_idx);
            end
            if (uses_addr_fast) begin
                case (amode_fast)
                    ADDR_EA:     msk = ea_msk;
                    ADDR_STACK:  msk = is_leave_fast ? 8'h20 : (is_pop_ea_fast ? (8'h10 | ea_msk) : 8'h10);
                    ADDR_ESI:    msk = 8'h40;
                    ADDR_EDI:    msk = 8'h80;
                    ADDR_EBX_AL: msk = 8'h09;
                    default:     msk = 8'd0;
                endcase
            end
            uop_addr_gpr_mask_core_fn = msk;
        end
    endfunction

    function automatic logic [7:0] uop_addr_gpr_mask_fn(
        input z486_uop_t    u,
        input z486_mar_t    m,
        input z486_ea_ctl_t ea_ctl,
        input logic [2:0]   amode_fast,
        input logic         is_leave_fast
    );
        logic is_ea_op, is_pop_ea, uses_addr;
        begin
            is_ea_op  = ((u.op == OP_X87_DISPATCH) && (m.mod != 2'd3)) ||
                        (u.op == OP_LEA) || (u.op == OP_EA_CALC) || (u.op == OP_BT_EA);
            is_pop_ea = (u.mem_op == MEM_POP) && (u.sec_op == SEC_ST_EDI);
            uses_addr = ((u.mem_op != MEM_NONE) && (u.mem_op != MEM_IO_RD) && (u.mem_op != MEM_IO_WR)) || is_ea_op;
            uop_addr_gpr_mask_fn = uop_addr_gpr_mask_core_fn(m, ea_ctl, amode_fast, is_leave_fast, is_pop_ea, uses_addr);
        end
    endfunction

    function automatic logic [7:0] reg_code_gpr_mask_fn(
        input logic [5:0] rc,
        input logic       is_b8,
        input z486_mar_t m
    );
        logic [2:0] idx_rm, idx_rg, idx_op;
        begin
            idx_rm = is_b8 ? {1'b0, m.rm[1:0]}     : m.rm;
            idx_rg = is_b8 ? {1'b0, m.reg_f[1:0]}  : m.reg_f;
            idx_op = is_b8 ? {1'b0, m.opcode[1:0]} : m.opcode[2:0];
            case (rc)
                REG_EAX, REG_ECX, REG_EDX, REG_EBX,
                REG_ESP, REG_EBP, REG_ESI, REG_EDI:
                             reg_code_gpr_mask_fn = 8'd1 << 3'(rc - REG_EAX);
                REG_AH, REG_CH, REG_DH, REG_BH:
                             reg_code_gpr_mask_fn = 8'd1 << {1'b0, 2'(rc - REG_AH)};
                REG_MAR_RM:  reg_code_gpr_mask_fn = 8'd1 << idx_rm;
                REG_MAR_REG: reg_code_gpr_mask_fn = 8'd1 << idx_rg;
                REG_MAR_OP:  reg_code_gpr_mask_fn = 8'd1 << idx_op;
                REG_MAR_ACC: reg_code_gpr_mask_fn = 8'h01;
                default:     reg_code_gpr_mask_fn = 8'd0;
            endcase
        end
    endfunction

    function automatic logic [7:0] uop_wb_non_ptr_mask_fn(input z486_uop_t u, input z486_mar_t m);
        logic [7:0] msk;
        logic       is_b8;
        begin
            msk   = 8'd0;
            is_b8 = (u.sz_mode == SZ_8) || ((u.sz_mode == SZ_MAR) && !m.opcode[0]);
            if (u.mem_op != MEM_RMW && u.dst != REG_NONE) begin
                msk = msk | reg_code_gpr_mask_fn(u.dst, is_b8, m);
            end
            if (u.sec_op == SEC_XCHG_REG) begin
                msk = msk | reg_code_gpr_mask_fn(REG_MAR_REG, is_b8, m) |
                            reg_code_gpr_mask_fn(u.src_a, is_b8, m);
            end
            if (u.op == OP_CMPXCHG_STEP) begin
                msk = msk | 8'h01;
            end
            if (u.op == OP_LOOP || u.sec_op == SEC_DEC_ECX || (u.sec_op == SEC_ST_EDI && u.mem_op != MEM_POP)) begin
                msk = msk | 8'h02;
            end
            if (u.op == OP_LEAVE || u.sec_op == SEC_ESP_ADD_IMM) begin
                msk = msk | 8'h10;
            end
            if ((u.op == OP_MUL || u.op == OP_IMUL) && (u.dst == REG_EAX) && !u.imm15[0] && !is_b8) begin
                msk = msk | 8'h04; // 1-op MUL/IMUL writes EDX high product
            end
            uop_wb_non_ptr_mask_fn = msk;
        end
    endfunction

    function automatic logic uop_is_latch_wb_fn(
        input z486_uop_t u,
        input logic      cs_lim_max,
        input logic      cs_lim_ge64k,
        input logic      osz32,
        input logic      is_msrom_uop
    );
        logic is_only_st, is_rmw_fast_alu, lw_a, lw_b;
        begin
            is_only_st = (u.mem_op == MEM_STORE) || (u.mem_op == MEM_PUSH) || (u.mem_op == MEM_STORE_SYS);
            is_rmw_fast_alu = (u.mem_op == MEM_RMW) &&
                              ((u.op == OP_ADD) || (u.op == OP_OR)  || (u.op == OP_ADC) || (u.op == OP_SBB) ||
                               (u.op == OP_AND) || (u.op == OP_SUB) || (u.op == OP_XOR) || (u.op == OP_MAR_ALU) ||
                               (u.op == OP_INC) || (u.op == OP_DEC) || (u.op == OP_NOT) || (u.op == OP_NEG));
            lw_a = ((u.sec_op == SEC_XCHG_REG) && (u.mem_op == MEM_NONE)) ||
                   (u.op == OP_BCD && u.imm15 != BCD_AAM && u.imm15 != BCD_AAD) ||
                   (u.op == OP_JMP_NEAR_ABS) ||
                   (u.op == OP_CALL_NEAR_ABS) ||
                   (u.op == OP_RET_NEAR && !(cs_lim_max || (!osz32 && cs_lim_ge64k))) ||
                   (u.op == OP_LOOP) ||
                   (u.op == OP_BOUND) ||
                   (u.op == OP_BT_EA) ||
                   (u.op == OP_BT) || (u.op == OP_BTS) || (u.op == OP_BTR) || (u.op == OP_BTC);
            lw_b = (u.op == OP_FLAGS_CTL && (u.imm15 == FCTL_LAHF || u.imm15 == FCTL_PUSHF_BUILD ||
                                             u.imm15 == FCTL_CLI  || u.imm15 == FCTL_STI ||
                                             u.imm15 == FCTL_POPF_COMMIT || u.imm15 == FCTL_IRET_COMMIT)) ||
                   (u.op == OP_DTBL_OP && (u.imm15 != DTBL_LGDT) && (u.imm15 != DTBL_LIDT)) ||
                   (u.op == OP_SYS_OP) ||
                   (u.op == OP_EVENT_OP) ||
                   (u.flow_op == FLOW_JCC && u.flag_ctl != FLG_NONE && u.ucond != UCOND_REP_CONT && u.ucond != UCOND_REPZ_CONT) ||
                   ((is_only_st || (u.mem_op == MEM_RMW)) && !is_rmw_fast_alu && (u.op != OP_MOV) && (u.op != OP_CALL_REL) && (u.op != OP_SETCC)) ||
                   (is_msrom_uop && !u.eu_sel[1] && ((u.dst >= REG_T1 && u.dst <= REG_TMP_SEL) ||
                                                     (u.dst == REG_DESC_LO) || (u.dst == REG_DESC_HI)));
            uop_is_latch_wb_fn = lw_a || lw_b;
        end
    endfunction

    // =========================================================================
    // Current EX Uop Classification & Clean Registered Operand Cone
    // =========================================================================
    wire [3:0] cur_bytes     = ex_bytes_r;
    wire       cur_is_x87_st64 = ex_x87_is_st32_r && ex_bytes_r[3];
    wire [3:0] cur_rep_bytes = rep_dw2_r ? 4'd4 : cur_bytes;
    wire       cur_stack32   = segs[ZSEG_SS].flags[7];

    wire       cur_is_load_mem = ex_is_load_mem_r;
    wire       cur_is_store_mem= ex_is_store_mem_r;
    wire       cur_is_only_st  = ex_dec_r.is_only_st;
    wire       cur_is_io_mem   = ex_dec_r.is_io_mem;
    wire       cur_is_rmw      = ex_dec_r.is_rmw;
    wire       cur_is_probe_w  = ex_dec_r.is_probe_w;
    wire       cur_is_sys_mem  = (ex_uop.mem_op == MEM_LOAD_SYS) || (ex_uop.mem_op == MEM_STORE_SYS);

    wire [3:0] cur_load_bytes  = (ex_uop.mem_op == MEM_LOAD_ZEXT8  || ex_uop.mem_op == MEM_LOAD_SEXT8)  ? 4'd1 :
                                 (ex_uop.mem_op == MEM_LOAD_ZEXT16 || ex_uop.mem_op == MEM_LOAD_SEXT16) ? 4'd2 :
                                 cur_bytes;

    // Pure-FF predecoded classifications (eliminates ex_uop.op -> cur_is_pm_op/x87_op/wbinvd -> 5.5ns cone!)
    wire       cur_is_fast_shift = ex_is_fast_shift_r;
    wire       cur_is_eu2_op     = ex_is_eu2_op_r;
    wire       cur_is_x87_op     = ex_dec_r.is_x87_op;
    wire       cur_is_pm_op      = ex_is_pm_op_r;
    wire       cur_is_aam_op     = ex_is_aam_op_r;
    wire       cur_is_wbinvd     = ex_dec_r.is_wbinvd;
    wire       cur_is_latch_wb   = ex_is_latch_wb_r;
    wire       cur_is_multi_ex   = ex_is_multi_ex_r;

    // Zero-bubble direct x87 launch signals using local Stage-E pre-registered ready/status FFs
    // (100% eliminates 4.43ns cross-chip z486 <-> x87 round-trip on S2 #1 w0_val_r -2.317ns across 200+ endpoints!)
    assign x87_fast_reg_is_pop   = ex_x87_is_pop_r;
    (* keep, maxfan = 16 *) wire x87_fast_reg_fire_k = !e_squash_w && (ex_state == EX_RUN) && ex_x87_reg_ok_r;
    assign x87_fast_reg_fire     = x87_fast_reg_fire_k;
    wire   x87_fast_fnstsw_fire  = !e_squash_w && (ex_state == EX_RUN) && ex_x87_fnstsw_ok_r;
    assign x87_fast_m32_fire     = !e_squash_w && (((ex_state == EX_RUN) && e_m_ld_hit_r) || (ex_state == EX_EXEC_CORE)) &&
                                   ex_x87_fast_m32_ok_r;
    assign x87_fast_st32_fire    = !e_squash_w && (ex_state == EX_RUN) && x87_pre_pass && ex_x87_fast_st32_ok_r;
    wire       cur_is_x87_prep_st = ex_is_x87_prep_st_r;

    // 1-Cycle Pure VIPT Load Classification (pre-registered at D2->EX / MSROM->EX!)
    wire       cur_is_pure_load = ex_is_pure_load_r;

    // 2-Cycle Direct Load -> Secondary Store Fast Path (pre-registered in ex_dec_r: severs ex_uop.op -> 6.5ns!)
    wire       cur_is_load_to_sec = ex_dec_r.is_load_to_sec;

    // Pre-registered EX primary address (computed at D2->EX / MSROM->EX; zero EX1 EA/seg adder!)
    wire        cur_seg_lin = ex_seg_lin_r;
    wire [2:0]  cur_eff_seg = ex_eff_seg_r;
    wire [31:0] cur_mem_off = ex_mem_off_r;
    wire [31:0] cur_mem_lin = ex_mem_lin_r;
    wire        cur_adv_esi = ex_adv_esi_r;
    wire        cur_adv_edi = ex_adv_edi_r;

    // Pure EX_RUN / EX_AUTH_RD load formatters
    function automatic logic [31:0] fmt_load32_fn(
        input logic [31:0] raw_rd,
        input logic [2:0]  fmt_v
    );
        begin
            case (fmt_v)
                3'd1:    fmt_load32_fn = {24'd0, raw_rd[7:0]};
                3'd2:    fmt_load32_fn = {{24{raw_rd[7]}}, raw_rd[7:0]};
                3'd3:    fmt_load32_fn = {16'd0, raw_rd[15:0]};
                3'd4:    fmt_load32_fn = {{16{raw_rd[15]}}, raw_rd[15:0]};
                3'd5:    fmt_load32_fn = {16'd0, {8{raw_rd[7]}}, raw_rd[7:0]};
                default: fmt_load32_fn = raw_rd;
            endcase
        end
    endfunction

    // Format memory value AT LATCH TIME into mem_val_r (eliminates ex_uop.mem_op -> cur_mem_val -> cur_src_a 2.3ns cone!)
    function automatic logic [31:0] fmt_mem_val_fn(
        input logic [31:0] raw_rd,
        input logic [3:0]  mem_op_v,
        input logic [1:0]  sz_v
    );
        begin
            case (mem_op_v)
                MEM_LOAD_ZEXT8:  fmt_mem_val_fn = {24'd0, raw_rd[7:0]};
                MEM_LOAD_SEXT8:  fmt_mem_val_fn = (sz_v == 2'd1)
                                                ? {16'd0, {8{raw_rd[7]}}, raw_rd[7:0]}
                                                : {{24{raw_rd[7]}}, raw_rd[7:0]};
                MEM_LOAD_ZEXT16: fmt_mem_val_fn = {16'd0, raw_rd[15:0]};
                MEM_LOAD_SEXT16: fmt_mem_val_fn = {{16{raw_rd[15]}}, raw_rd[15:0]};
                MEM_POP:         fmt_mem_val_fn = (sz_v == 2'd1) ? {16'd0, raw_rd[15:0]} : raw_rd;
                default:         fmt_mem_val_fn = raw_rd;
            endcase
        end
    endfunction
    wire [31:0] cur_mem_val = mem_val_r;

    // Shared Next-EIP & Pre-Registered Relative Branch Target (pure-FF cs32_now_r severs segs[1].flags[7] from sa_other_c -> pri_res_r -1.87ns!)
    wire [31:0] cur_next_eip_raw = ex_next_eip_raw_r;
    wire        cur_cs32_now     = cs32_now_r;
    wire [31:0] cur_next_eip     = (cur_cs32_now || (ex_sz_r == 2'd2))
                                 ? cur_next_eip_raw : {16'd0, cur_next_eip_raw[15:0]};
    wire [31:0] rel_br_tgt       = ex_rel_tgt_r;
    wire        rel_br_fault     = ex_rel_fault_r;

    // Pre-read Stage-E operand latches ex_ga_pref_r / ex_gb_pref_r + sticky 1-LUT Stage-W->E lane match bypass
    // (eliminates 64-bit else ga_byp_w feedback muxes on ex_ga_pref_r/ex_gb_pref_r -> pure .ena load_pref_en_w!)
    wire  [2:0] ga_w0_use_w = ex_ga_w0_lat_r | (w0_v_ga_r ? ex_ga_w0_match_r : 3'd0);
    wire  [2:0] gb_w0_use_w = ex_gb_w0_lat_r | (w0_v_gb_r ? ex_gb_w0_match_r : 3'd0);
    wire [31:0] ga_byp_w = {
        ga_w0_use_w[2] ? w0_val_r[31:16] : ex_ga_pref_r[31:16],
        ga_w0_use_w[1] ? w0_val_r[15:8]  : ex_ga_pref_r[15:8],
        ga_w0_use_w[0] ? w0_val_r[7:0]   : ex_ga_pref_r[7:0]
    };
    wire [31:0] gb_byp_w = {
        gb_w0_use_w[2] ? w0_val_r[31:16] : ex_gb_pref_r[31:16],
        gb_w0_use_w[1] ? w0_val_r[15:8]  : ex_gb_pref_r[15:8],
        gb_w0_use_w[0] ? w0_val_r[7:0]   : ex_gb_pref_r[7:0]
    };

    // Dedicated pre-muxed ALU aux source (severs eu2_src_a merge & Equal25 from alu_src_a -> Add4 -2.0ns S04 #1/#2!)
    (* keep *) wire [31:0] sa_alu_other_k = ex_sa_sel_r[2] ? tmpa :
                                            ex_sa_sel_r[0] ? (ex_sa_sub_r[0] ? t[1] : t[0]) :
                                                             ex_ga_pref_r;
    // Flat Pre-Registered Source Operand Read:
    // - Both architectural GPRs and immediate/constant/EIP operands are pre-read into ex_ga_pref_r / ex_gb_pref_r before Stage E.
    logic [31:0] cur_src_a, alu_src_a, sa_non_gpr_w, cur_src_b;
    wire   [4:0] cur_bt_idx = gb_byp_w[4:0];
    // Pre-decoded low-fanout sa_sel enables (breaks Mux56~0 fo=32 on Stage 8.26 S04 #1 cur_src_a -> w0_val_r!)
    (* keep, maxfan = 12 *) wire sa_sel_mem_k = (ex_sa_sel_r == 3'd1);
    (* keep, maxfan = 12 *) wire sa_sel_t_k   = (ex_sa_sel_r == 3'd3);
    (* keep, maxfan = 12 *) wire sa_sel_tmp_k = (ex_sa_sel_r == 3'd5);
    always_comb begin
        logic [31:0] ga_raw, ga_fmt, sa_other_c, gb_raw, gb_fmt, el_b;
        ga_raw = ga_byp_w;
        if (ex_sa_hi8_r)              ga_fmt = {24'd0, ga_raw[15:8]};
        else if (ex_sa_sz_r == 2'd0)  ga_fmt = {24'd0, ga_raw[7:0]};
        else if (ex_sa_sz_r == 2'd1)  ga_fmt = {16'd0, ga_raw[15:0]};
        else                          ga_fmt = ga_raw;

        // Strictly 2-LUT sa_non_gpr_w (1-LUT t03/tmp pre-mux + 1-LUT 4:1 final select -> cuts 1 LUT off S2 #1 t[0][7]!)
        begin
            logic [31:0] sa_t03_c, sa_tmp_c;
            sa_t03_c = ex_sa_sub_r[1] ? (ex_sa_sub_r[0] ? t[3] : t[2]) : (ex_sa_sub_r[0] ? t[1] : t[0]);
            sa_tmp_c = ex_sa_sub_r[0] ? {16'd0, tmp_sel} : tmpa;
            sa_non_gpr_w = sa_sel_mem_k ? mem_val_r :
                           sa_sel_t_k   ? sa_t03_c  :
                           sa_sel_tmp_k ? sa_tmp_c  : ex_ga_pref_r;
        end

        cur_src_a    = ex_sa_gpr_r ? ga_fmt    : sa_non_gpr_w;
        alu_src_a    = ex_sa_gpr_r ? ga_fmt    :
                       ex_sa_mem_r ? mem_val_r :
                                     sa_alu_other_k;

        gb_raw = gb_byp_w;
        if (ex_sb_hi8_r)              gb_fmt = {24'd0, gb_raw[15:8]};
        else if (ex_sz_r == 2'd0)     gb_fmt = {24'd0, gb_raw[7:0]};
        else if (ex_sz_r == 2'd1)     gb_fmt = {16'd0, gb_raw[15:0]};
        else                          gb_fmt = gb_raw;

        el_b = !ex_mar.opcode[0] ? 32'd1 : (ex_mar.osz32 ? 32'd4 : 32'd2);
        case (ex_sb_sel_r)
            2'd0:    cur_src_b = gb_fmt;
            2'd1:    cur_src_b = ex_gb_pref_r;
            2'd2:    cur_src_b = mem_val_r;
            default: begin
                case (ex_sb_sub_r[1:0])
                    2'd0:    cur_src_b = t[0];
                    2'd1:    cur_src_b = t[1];
                    default: cur_src_b = EFLAGS[EFL_BIT_DF] ? (32'd0 - el_b) : el_b;
                endcase
            end
        endcase
    end

    wire [31:0] ecx_dec32_w   = gm[1] - (rep_dw2_r ? 32'd2 : 32'd1);
    wire [31:0] ecx_dec_asz_w = ex_mar.asz32 ? ecx_dec32_w : {gm[1][31:16], ecx_dec32_w[15:0]};
    wire [31:0] esp_sub_w     = gm[4] - {28'd0, cur_bytes};

    // Shannon-expand zf_lazy_w out of eval_cc4_fn -> ONE 5-input 1-LUT ex_mar_cc_true (cuts 3 LUTs off fres_zlo_r -> m_valid_r!)
    wire [31:0] efl_lazy_z0_w = (EFLAGS & ~32'h0000_00C4) |
                                (sf_lazy_w ? 32'h0000_0080 : 32'd0) |
                                (pf_lazy_w ? 32'h0000_0004 : 32'd0);
    wire [31:0] efl_lazy_z1_w = efl_lazy_z0_w | 32'h0000_0040;
    (* keep *) wire cc_arch_w    = eval_cc4_fn(EFLAGS,        ex_mar.opcode[3:0]);
    (* keep *) wire cc_lazy_z0_k = eval_cc4_fn(efl_lazy_z0_w, ex_mar.opcode[3:0]);
    (* keep *) wire cc_lazy_z1_k = eval_cc4_fn(efl_lazy_z1_w, ex_mar.opcode[3:0]);
    wire ex_mar_cc_true = fres_v_cc_r ? (zf_lazy_w ? cc_lazy_z1_k : cc_lazy_z0_k) : cc_arch_w;

    // Macro-fusion removed in M6: e_squash_w is pure single-FF smc_squash_r (0 EFLAGS/Stage-W flush paths, 0 keep buffer hop!)
    wire            w_fused_tk_w   = 1'b0;
    wire            w_fused_misp_w = 1'b0;
    wire            e_squash_w     = smc_squash_r;
    // Pure-FF 4-way target mux for OP_JMP_NEAR_ABS / OP_CALL_NEAR_ABS (limit checked in EX_PRI_WR via pri_abs_chk_r!)
    wire [31:0] abs_br_raw   = ex_sa_gpr_r  ? ga_byp_w  :
                               ex_sa_mem_r  ? mem_val_r :
                               ex_sa_meip_r ? macro_eip :
                                              t[0];
    wire [31:0] abs_br_tgt   = (ex_sz_r == 2'd1) ? {16'd0, abs_br_raw[15:0]} : abs_br_raw;
    // Balanced 2-LUT 32-bit target match for JMP/CALL abs (kills 4-LUT pri_br_tgt_eq_r~5..20 -3.5ns off S2 #1!)
    (* keep *) wire [5:0] abs_pred_eq6_k = {
        (abs_br_tgt[31:30] == ex_pred_tgt[31:30]),
        (abs_br_tgt[29:24] == ex_pred_tgt[29:24]),
        (abs_br_tgt[23:18] == ex_pred_tgt[23:18]),
        (abs_br_tgt[17:12] == ex_pred_tgt[17:12]),
        (abs_br_tgt[11:6]  == ex_pred_tgt[11:6]),
        (abs_br_tgt[5:0]   == ex_pred_tgt[5:0])
    };
    wire abs_pred_eq_w = &abs_pred_eq6_k;
    // pri_abs_chk_r runs a 1-cycle pure-FF check in EX_PRI_WR (0.00% IPC impact on 4GB PM / 16b RM; kills -2.29ns!)
    wire        pri_eff_fault_w = pri_fault_r;
    wire  [7:0] pri_eff_fvec_w  = pri_fvec_r;
    wire        pri_eff_fherr_w = pri_fherr_r;
    // Pure-FF RET target & limit check + 1-LUT 3-bit chunk target match (cuts 2 LUTs off mem_val_r -> m_valid_r!)
    wire [31:0] fmt_mem_val_c  = fmt_load32_fn(mem_val_r, ex_dec_r.mv_auth_fmt);
    wire [31:0] ret_br_tgt_w   = ex_mar.osz32 ? mem_val_r : {16'd0, mem_val_r[15:0]};
    wire        ret_br_fault_w = (ret_br_tgt_w > cs_limit_r);
    (* keep *) wire [5:0] ret_eq_lo6_k = {
        (mem_val_r[15]    == ex_pred_tgt[15]),
        (mem_val_r[14:12] == ex_pred_tgt[14:12]),
        (mem_val_r[11:9]  == ex_pred_tgt[11:9]),
        (mem_val_r[8:6]   == ex_pred_tgt[8:6]),
        (mem_val_r[5:3]   == ex_pred_tgt[5:3]),
        (mem_val_r[2:0]   == ex_pred_tgt[2:0])
    };
    (* keep *) wire [5:0] ret_eq_hi6_k = {
        (mem_val_r[31]    == ex_pred_tgt[31]),
        (mem_val_r[30:28] == ex_pred_tgt[30:28]),
        (mem_val_r[27:25] == ex_pred_tgt[27:25]),
        (mem_val_r[24:22] == ex_pred_tgt[24:22]),
        (mem_val_r[21:19] == ex_pred_tgt[21:19]),
        (mem_val_r[18:16] == ex_pred_tgt[18:16])
    };
    wire ret_pred_hi_z_w = (ex_pred_tgt[31:16] == 16'd0);
    wire ret_pred_eq_w   = (&ret_eq_lo6_k) && (ex_mar.osz32 ? (&ret_eq_hi6_k) : ret_pred_hi_z_w);

    // Single shared 64->32 funnel shifter for 1-cycle single-op SHL/SHR/SAR/ROL/ROR and 1-cycle 32-bit SHLD/SHRD:
    // - CF & OF are 100% barrel-shifter-free (fast_sh_efl_c is ga_byp_w/gb_byp_w[0]-only -> kills -1.375ns & -0.986ns S03!)
    logic [31:0] fast_sh_res_c, fast_sh_res_raw_c, fast_sh_efl_c;
    logic        fast_sh_upd_szp_c, fsh_cnt_zero_c;
    // synthesis translate_off
    logic        dbg_fast_sh_cf_ref;
    // synthesis translate_on
    // Pure 5-input 1-LUT two's complement of w0_val_r[4:0] (ZERO carry chain & 0 LUTs added to lw0_next_c -> kills -0.961ns!)
    (* keep *) wire [4:0] w0_neg5_k   = 5'd0 - w0_val_r[4:0];
    wire                  w0_lo5_z_w  = (w0_val_r[4:0] == 5'd0);
    wire                  w0_lo5_1_w  = (w0_val_r[4:0] == 5'd1);
    always_comb begin
        logic [31:0] fsh_hi, fsh_lo, res, ga_rep;
        logic [4:0]  cl_cnt, cl_rcnt_c, rcnt, cf_idx_cl, cf_idx_eff;
        logic [5:0]  fsh_w6;
        logic [64:0] funnel_in;
        logic [48:0] sh_s16;
        logic [36:0] sh_s1;
        logic [33:0] sh34;
        logic        is_right, is_sar, is_rot, is_rcl_rcr, sbit, cnt_one, cnt_zero, cf_zero_eff, cf, of_f;

        sbit       = (ex_fsh_sz_r == 2'd0) ? ga_byp_w[7] : ((ex_fsh_sz_r == 2'd1) ? ga_byp_w[15] : ga_byp_w[31]);
        ga_rep     = (ex_fsh_sz_r == 2'd0) ? {4{ga_byp_w[7:0]}} :
                     (ex_fsh_sz_r == 2'd1) ? {2{ga_byp_w[15:0]}} : ga_byp_w;

        is_right   = ex_fsh_right_r;
        is_sar     = ex_fsh_sar_r;
        is_rot     = ex_fsh_rot_r;
        is_rcl_rcr = ex_dec_r.fsh_rcl_rcr;
        // Pure-FF ecx_neg5_r + 1-LUT 5-input w0_neg5_k (deletes Add4 before barrel shifter & keeps lw0_next_c clean!)
        cl_cnt     = w0_m_r[3] ? w0_val_r[4:0] : gpr[1][4:0];
        cl_rcnt_c  = w0_m_r[3] ? (is_right ? w0_val_r[4:0] : w0_neg5_k)
                               : (is_right ? gpr[1][4:0]   : ecx_neg5_r);
        cnt_zero   = ex_fsh_use_cl_r && (w0_m_r[3] ? w0_lo5_z_w : ecx_lo5_z_r);
        cnt_one    = ex_fsh_use_cl_r ? (w0_m_r[3] ? w0_lo5_1_w : ecx_lo5_1_r) : ex_fsh_cnt_one_r;
        fsh_cnt_zero_c = cnt_zero;

        case (ex_fsh_hi_sel_r)
            2'd1:    fsh_hi = is_rot && !is_rcl_rcr ? ga_rep :
                              (ex_fsh_sz_r == 2'd0) ? {24'd0, ga_byp_w[7:0]} :
                              (ex_fsh_sz_r == 2'd1) ? {16'd0, ga_byp_w[15:0]} : ga_byp_w;
            2'd2:    fsh_hi = {32{sbit}};
            2'd3:    fsh_hi = gb_byp_w;
            default: fsh_hi = (is_rcl_rcr && is_right) ? {31'd0, EFLAGS[EFL_BIT_CF]} : 32'd0;
        endcase
        if (is_rot && !is_rcl_rcr) begin
            fsh_lo = ga_rep;
        end else if (is_rcl_rcr && !is_right) begin
            fsh_lo = {EFLAGS[EFL_BIT_CF], 31'd0};
        end else begin
            fsh_lo[7:0]   = ex_fsh_lo_sel_r[1]   ? gb_byp_w[7:0]   :
                            ex_fsh_lo_sel_r[0]   ? ga_byp_w[7:0]   : 8'd0;
            // fsh_lo_hi8==1 for all 16b/32b SAR -> only 8b SAR uses ga_byp_w[7]; fsh_lo_hi16==1 for 32b SAR -> severs ga_byp_w[31] & sbit (-2 LUTs!)
            fsh_lo[15:8]  = ex_fsh_lo_sel_r[1]   ? gb_byp_w[15:8]  :
                            ex_dec_r.fsh_lo_hi8  ? ga_byp_w[15:8]  :
                            is_sar               ? {8{ga_byp_w[7]}} :
                            (is_rcl_rcr && is_right && (ex_fsh_sz_r == 2'd0)) ? {7'd0, EFLAGS[EFL_BIT_CF]} : 8'd0;
            fsh_lo[31:16] = ex_fsh_lo_sel_r[1]   ? gb_byp_w[31:16] :
                            ex_dec_r.fsh_lo_hi16 ? ga_byp_w[31:16] :
                            is_sar               ? {16{(ex_fsh_sz_r == 2'd0) ? ga_byp_w[7] : ga_byp_w[15]}} :
                            (is_rcl_rcr && is_right && (ex_fsh_sz_r == 2'd1)) ? {15'd0, EFLAGS[EFL_BIT_CF]} : 16'd0;
        end
        funnel_in = {fsh_hi, fsh_lo, 1'b0};
        rcnt      = ex_fsh_use_cl_r ? cl_rcnt_c : ex_dec_r.fsh_imm_rcnt;
        sh_s16    = rcnt[4] ? funnel_in[64:16] : funnel_in[48:0];
        case (rcnt[3:2])
            2'd0:    sh_s1 = sh_s16[36:0];
            2'd1:    sh_s1 = sh_s16[40:4];
            2'd2:    sh_s1 = sh_s16[44:8];
            default: sh_s1 = sh_s16[48:12];
        endcase
        case (rcnt[1:0])
            2'd0:    sh34 = sh_s1[33:0];
            2'd1:    sh34 = sh_s1[34:1];
            2'd2:    sh34 = sh_s1[35:2];
            default: sh34 = sh_s1[36:3];
        endcase

        res = cnt_zero ? ga_byp_w : sh34[32:1];
        // Direct barrel-shifter-free CF from ga_byp_w[cf_idx_eff] (parallel with funnel for both imm & CL!)
        fsh_w6      = (ex_fsh_sz_r == 2'd0) ? 6'd8 : ((ex_fsh_sz_r == 2'd1) ? 6'd16 : 6'd32);
        cf_zero_eff = ex_fsh_use_cl_r ? (!is_sar && ({1'b0, cl_cnt} > fsh_w6)) : ex_dec_r.fsh_cf_zero;
        cf_idx_cl   = (is_sar && ({1'b0, cl_cnt} > fsh_w6))
                    ? ((ex_fsh_sz_r == 2'd0) ? 5'd7 : 5'd15)
                    : (is_right ? 5'(cl_cnt - 5'd1) : 5'(fsh_w6[4:0] - cl_cnt));
        cf_idx_eff  = ex_fsh_use_cl_r ? cf_idx_cl : ex_dec_r.fsh_cf_idx;
        cf          = !cf_zero_eff && ga_byp_w[cf_idx_eff];
        // synthesis translate_off
        if (!is_right)
            dbg_fast_sh_cf_ref = (ex_fsh_sz_r == 2'd0) ? sh34[9] : ((ex_fsh_sz_r == 2'd1) ? sh34[17] : sh34[33]);
        else
            dbg_fast_sh_cf_ref = sh34[0];
        // synthesis translate_on

        // Direct barrel-shifter-free cnt==1 OF from ga_byp_w (and gb_byp_w[0] for SHRD)
        if (cnt_one) begin
            logic sbit_m1;
            sbit_m1 = (ex_fsh_sz_r == 2'd0) ? ga_byp_w[6] : ((ex_fsh_sz_r == 2'd1) ? ga_byp_w[14] : ga_byp_w[30]);
            if (!is_right)              of_f = sbit ^ sbit_m1;
            else if (ex_dec_r.fsh_shxd) of_f = sbit ^ gb_byp_w[0];
            else if (is_rcl_rcr)        of_f = EFLAGS[EFL_BIT_CF] ^ sbit;
            else if (is_rot)            of_f = ga_byp_w[0] ^ sbit;
            else                        of_f = is_sar ? 1'b0 : sbit;
        end else begin
            of_f = EFLAGS[EFL_BIT_OF];
        end

        fast_sh_res_c     = res;
        fast_sh_res_raw_c = sh34[32:1];
        fast_sh_upd_szp_c = !is_rot && !cnt_zero;
        fast_sh_efl_c     = cnt_zero ? eflags_arch
                          : ((eflags_arch & ((is_rot || ex_dec_r.fsh_shxd) ? ~32'h0000_0801 : ~32'h0000_0811)) |
                             (cf   ? 32'h001 : 32'd0) |
                             (of_f ? 32'h800 : 32'd0));
    end

    // Single Shared Combinational Core Datapath (BSF/BSR/BCD/CMPXCHG split to 2-cycle latch_* -> EX_PRI_WR!)
    logic [31:0] alu_arith_c, alu_nonarith_c, alu_efl_c;
    wire [31:0] alu_res_c = ex_dec_r.alu_is_arith ? alu_arith_c : alu_nonarith_c;
    logic        alu_upd_szp_c;
    logic [31:0] bcd_res_c, bcd_efl_c;
    logic [31:0] latch_res_c, latch_efl_c;
    logic        latch_sup_wb_c, latch_cmpxchg_eax_c, latch_upd_szp_c;

    logic [31:0] core_efl_c, core_br_tgt_c;
    logic        core_sup_wb_c, core_upd_szp_c, core_br_res_c, core_br_tk_c, core_br_ind_c;
    logic        core_force_fl_c, core_hlt_next_c, core_do_fault_c;
    logic [7:0]  core_fvec_c;
    logic        core_fherr_c;
    logic        core_sti_inhibit_c;

    // Flat pure-FF 4-bit ex_dec_r.cold_sys_sel mux (pre-registered t0_is_zero_r severs t[0] -> pri_res_r -0.485ns!)
    logic [31:0] cold_sys_res_c;
    always_comb begin
        logic [31:0] pushf_v;
        logic [31:0] cpuid_v;
        logic        cpuid_l0;
        pushf_v  = (eflags_arch & 32'h0024_7FD5) | EFL_FIXED;
        cpuid_l0 = t0_is_zero_r;
        case (ex_uop.imm15[1:0])
            2'd0:    cpuid_v = cpuid_l0 ? 32'h0000_0001 : ((ENABLE_X87 && !x87_off) ? 32'h0000_0410 : 32'h0000_0420);
            2'd1:    cpuid_v = cpuid_l0 ? 32'h756E_6547 : 32'h0000_0000;
            2'd2:    cpuid_v = cpuid_l0 ? 32'h6C65_746E : 32'h0000_0000;
            default: cpuid_v = cpuid_l0 ? 32'h4965_6E69 : ((ENABLE_X87 && !x87_off) ? 32'h0000_0001 : 32'h0000_0000);
        endcase
        case (ex_cold_sys_sel_r)
            4'd0:    cold_sys_res_c = DR03[0];
            4'd1:    cold_sys_res_c = DR03[1];
            4'd2:    cold_sys_res_c = DR03[2];
            4'd3:    cold_sys_res_c = DR03[3];
            4'd4:    cold_sys_res_c = DR6;
            4'd5:    cold_sys_res_c = DR7;
            4'd6:    cold_sys_res_c = CR0 | 32'h0000_0010;
            4'd7:    cold_sys_res_c = CR2;
            4'd8:    cold_sys_res_c = CR3;
            4'd9:    cold_sys_res_c = gdtr_base;
            4'd10:   cold_sys_res_c = {16'd0, gdtr_limit};
            4'd11:   cold_sys_res_c = idtr_base;
            4'd12:   cold_sys_res_c = {16'd0, idtr_limit};
            4'd13:   cold_sys_res_c = {16'd0, (eflags_arch[7:0] & 8'hD5) | 8'h02, cur_src_a[7:0]};
            4'd14:   cold_sys_res_c = (ex_sz_r == 2'd1) ? {16'd0, pushf_v[15:0]} : pushf_v;
            default: cold_sys_res_c = cpuid_v;
        endcase
    end

    logic [31:0] bt_ea_res_c, call_eip_res_c, bt_res_c, bt_efl_c;
    always_comb begin
        logic [4:0]  bt_idx_v;
        logic [31:0] bt_wm_v, bt_ua_v, bt_mask_v;
        bt_wm_v   = (ex_sz_r == 2'd0) ? 32'h0000_00FF : ((ex_sz_r == 2'd1) ? 32'h0000_FFFF : 32'hFFFF_FFFF);
        bt_ua_v   = alu_src_a & bt_wm_v;
        bt_idx_v  = (ex_sz_r == 2'd1) ? {1'b0, cur_bt_idx[3:0]} : cur_bt_idx;
        bt_mask_v = 32'd1 << bt_idx_v;
        bt_efl_c  = eflags_arch;
        bt_efl_c[EFL_BIT_CF] = bt_ua_v[bt_idx_v];
        // Compact 2-bit pre-decoded bt_op (replaces 64:1 x 24b Selector40 -> ~-450 ALMs!)
        case (ex_dec_r.bt_op)
            2'd1:    bt_res_c = (bt_ua_v | bt_mask_v) & bt_wm_v;
            2'd2:    bt_res_c = (bt_ua_v & ~bt_mask_v) & bt_wm_v;
            2'd3:    bt_res_c = (bt_ua_v ^ bt_mask_v) & bt_wm_v;
            default: bt_res_c = bt_ua_v;
        endcase
    end

    always_comb begin
        logic [31:0] ea_v, bit_adj, wmask_v, acc_v;
        logic [1:0]  iopl_v;
        logic [2:0]  cidx, sidx_rm;
        logic signed [31:0] idx_s, lo_s, hi_s;
        logic        loop_nz_c;
        bit_adj   = 32'd0;
        wmask_v   = 32'd0;
        iopl_v    = 2'd0;
        cidx      = 3'd0;
        sidx_rm   = 3'd0;
        idx_s     = 32'sd0;
        lo_s      = 32'sd0;
        hi_s      = 32'sd0;
        loop_nz_c = 1'b0;

        acc_v = (ex_sz_r == 2'd0) ? {24'd0, gm[0][7:0]} :
                (ex_sz_r == 2'd1) ? {16'd0, gm[0][15:0]} : gm[0];
        // Single unified alu_core_fn instance driven by narrow alu_src_a (OP_CMPXCHG_STEP uses dedicated parallel cmp!)
        alu_core_fn(
            ex_eff_op_r, ex_dec_r.alu_na_sel, ex_alu_is_sub_r, ex_alu_use_cf_r, ex_sz_r,
            alu_src_a, cur_src_b,
            cur_bt_idx,
            ex_uop.flag_ctl,
            eflags_arch, alu_arith_c, alu_nonarith_c, alu_efl_c, alu_upd_szp_c
        );
        bcd_comb_fn(ex_uop.imm15[2:0], {16'd0, gm[0][15:0]}, eflags_arch, bcd_res_c, bcd_efl_c);

        // Pre-registered EA from D2->EX / MSROM->EX; OP_BT_EA ALWAYS takes GPR ga_byp_w (cuts 5 LUTs off sa_sel -> Add15 -> pri_res_r!)
        ea_v           = cur_mem_off;
        bit_adj        = (ex_sz_r == 2'd1)
                       ? ({{20{ga_byp_w[15]}}, ga_byp_w[15:4]} << 1)
                       : ({{5{ga_byp_w[31]}},  ga_byp_w[31:5]} << 2);
        bt_ea_res_c    = ex_mar.asz32 ? (ea_v + bit_adj) : {16'd0, 16'(ea_v + bit_adj)};
        call_eip_res_c = (ex_sz_r == 2'd1) ? {16'd0, cur_next_eip[15:0]} : cur_next_eip;

        core_efl_c            = eflags_arch;
        core_sup_wb_c         = 1'b0;
        core_upd_szp_c        = 1'b0;
        core_br_res_c         = 1'b0;
        core_br_tk_c          = 1'b0;
        core_br_ind_c         = 1'b0;
        // Default to rel_br_tgt so core_br_tgt_c is a 1-LUT 3:1 mux (deletes 6-LUT pri_br_tgt_r|sclr -> -18.5ns TNS, -40 ALMs!)
        core_br_tgt_c         = rel_br_tgt;
        core_force_fl_c       = 1'b0;
        core_hlt_next_c       = halted;
        core_do_fault_c       = 1'b0;
        core_fvec_c           = 8'd0;
        core_fherr_c          = 1'b0;
        core_sti_inhibit_c    = 1'b0;

        case (ex_uop.op)
            OP_NOP: begin
            end
            OP_MOV: begin
            end
            OP_ADD, OP_OR, OP_ADC, OP_SBB,
            OP_AND, OP_SUB, OP_XOR, OP_CMP, OP_MAR_ALU, OP_TEST,
            OP_INC, OP_DEC, OP_NOT, OP_NEG,
            OP_MOVZX8, OP_MOVSX8, OP_MOVZX16, OP_MOVSX16,
            OP_CBW_CWDE, OP_BSWAP, OP_XADD_ALU: begin
                core_efl_c       = alu_efl_c;
                core_upd_szp_c   = alu_upd_szp_c;
            end
            OP_BT, OP_BTS, OP_BTR, OP_BTC: begin
                core_efl_c       = bt_efl_c;
                core_upd_szp_c   = 1'b0;
            end

            OP_CWD_CDQ: begin
            end

            OP_LEA, OP_EA_CALC: begin
            end

            OP_BT_EA: begin
            end

            OP_SETCC: begin
            end

            OP_BOUND: begin
                // BOUND index (ga_byp_w -> pri_res_r) & signed bounds check run in EX_PRI_WR via pri_abs_chk_r
                // (severs ex_ga_w0_match_r -> ga_byp_w -> LessThan5/6 -> pri_fault_r -0.721ns S03 #3!).
                core_sup_wb_c = 1'b1;
                core_fvec_c   = 8'd5;
                core_fherr_c  = 1'b0;
            end

            OP_JCC_REL: begin
                core_br_res_c = 1'b1;
                core_br_tk_c  = ex_mar_cc_true;
                core_sup_wb_c = 1'b1;
                if (core_br_tk_c && rel_br_fault) begin
                    core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                end
            end

            OP_JMP_REL: begin
                core_br_res_c = 1'b1;
                core_br_tk_c  = 1'b1;
                core_sup_wb_c = 1'b1;
                if (rel_br_fault) begin
                    core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                end
            end

            OP_JMP_NEAR_ABS: begin
                core_br_res_c = 1'b1;
                core_br_tk_c  = 1'b1;
                core_br_ind_c = 1'b1;
                core_sup_wb_c = 1'b1;
                core_br_tgt_c = abs_br_tgt;
            end

            OP_CALL_REL: begin
                core_br_res_c = 1'b1;
                core_br_tk_c  = 1'b1;
                if (rel_br_fault) begin
                    core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                end
            end

            OP_CALL_NEAR_ABS: begin
                core_br_res_c = 1'b1;
                core_br_tk_c  = 1'b1;
                core_br_ind_c = 1'b1;
                core_br_tgt_c = abs_br_tgt;
            end

            OP_RET_NEAR: begin
                core_br_res_c = 1'b1;
                core_br_tk_c  = 1'b1;
                core_br_ind_c = 1'b1;
                core_sup_wb_c = 1'b1;
                core_br_tgt_c = ret_br_tgt_w;
                if (ret_br_fault_w) begin
                    core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                end
            end

            OP_LEAVE: begin
            end

            OP_LOOP: begin
                core_br_res_c = 1'b1;
                core_sup_wb_c = 1'b1;
                loop_nz_c     = !(ecx16_1_w && (!ex_mar.asz32 || ecxhi_z_w));
                if (ex_uop.imm15[1:0] == LOOP_JCXZ[1:0]) begin
                    core_br_tk_c = ecx16_z_w && (!ex_mar.asz32 || ecxhi_z_w);
                end else begin
                    if (ex_uop.imm15[1:0] == LOOP_PLAIN[1:0])  core_br_tk_c = loop_nz_c;
                    else if (ex_uop.imm15[1:0] == LOOP_Z[1:0]) core_br_tk_c = loop_nz_c && eflags_arch[EFL_BIT_ZF];
                    else                                       core_br_tk_c = loop_nz_c && !eflags_arch[EFL_BIT_ZF];
                end
                if (core_br_tk_c && rel_br_fault) begin
                    core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                end
            end

            OP_FLAGS_CTL: begin
                iopl_v        = EFLAGS[13:12];
                core_sup_wb_c = 1'b1;
                case (ex_uop.imm15[3:0])
                    FCTL_CLC[3:0]: core_efl_c[EFL_BIT_CF] = 1'b0;
                    FCTL_STC[3:0]: core_efl_c[EFL_BIT_CF] = 1'b1;
                    FCTL_CMC[3:0]: core_efl_c[EFL_BIT_CF] = ~EFLAGS[EFL_BIT_CF];
                    FCTL_CLD[3:0]: core_efl_c[EFL_BIT_DF] = 1'b0;
                    FCTL_STD[3:0]: core_efl_c[EFL_BIT_DF] = 1'b1;
                    FCTL_CLI[3:0]: begin
                        if (pe && (vm ? (iopl_v < 2'd3) : (cpl > iopl_v))) begin
                            core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                        end else begin
                            core_efl_c[EFL_BIT_IF] = 1'b0;
                        end
                    end
                    FCTL_STI[3:0]: begin
                        if (pe && (vm ? (iopl_v < 2'd3) : (cpl > iopl_v))) begin
                            core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                        end else begin
                            if (!EFLAGS[EFL_BIT_IF]) core_sti_inhibit_c = 1'b1;
                            core_efl_c[EFL_BIT_IF] = 1'b1;
                        end
                    end
                    FCTL_SAHF[3:0]: begin
                        core_efl_c = (eflags_arch & ~32'h0000_00D5) | ({24'd0, gm[0][15:8]} & 32'h0000_00D5) | EFL_FIXED;
                    end
                    FCTL_LAHF[3:0]: begin
                        core_sup_wb_c = 1'b0;
                    end
                    FCTL_PUSHF_BUILD[3:0]: begin
                        if (vm && iopl_v < 2'd3) begin
                            core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                        end else begin
                            core_sup_wb_c = 1'b0;
                        end
                    end
                    FCTL_POPF_COMMIT[3:0]: begin
                        if (vm && iopl_v < 2'd3) begin
                            core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                        end else begin
                            wmask_v = 32'h0000_4DD5;
                            if (ex_sz_r == 2'd2) wmask_v = wmask_v | 32'h0025_0000;
                            if (!pe || (cpl == 2'd0 && !vm)) wmask_v = wmask_v | 32'h0000_3000;
                            if (!pe || (vm ? (iopl_v == 2'd3) : (cpl <= iopl_v))) wmask_v = wmask_v | 32'h0000_0200;
                            if (ex_sz_r == 2'd1) wmask_v = wmask_v & 32'h0000_FFFF;
                            // POPF/IRET always source flags from MEM_VAL/T0 (never GPR -> severs gpr[0..7]->ga_byp_w->pri_efl_r -0.65ns!)
                            core_efl_c = (eflags_arch & ~wmask_v) | (sa_non_gpr_w & wmask_v) | EFL_FIXED;
                        end
                    end
                    FCTL_IRET_COMMIT[3:0]: begin
                        wmask_v    = (ex_sz_r == 2'd2) ? (EFL_486_MASK & ~32'h0002_0000) : 32'h0000_7FD5;
                        if (vm) wmask_v = wmask_v & ~32'h0000_3000;
                        core_efl_c = (eflags_arch & ~wmask_v) | (sa_non_gpr_w & wmask_v) | EFL_FIXED;
                    end
                    default: ;
                endcase
            end

            OP_SEG_LOAD_RM: begin
                core_sup_wb_c = 1'b1;
                sidx_rm       = (ex_uop.dst >= REG_ES && ex_uop.dst <= REG_GS)
                              ? 3'(ex_uop.dst - REG_ES) : ex_mar.sreg_idx;
                if (!vm && sidx_rm == ZSEG_CS) core_force_fl_c = 1'b1;
            end

            OP_DTBL_OP: begin
                if ((ex_uop.imm15[2:0] == DTBL_LGDT[2:0]) || (ex_uop.imm15[2:0] == DTBL_LIDT[2:0]))
                    core_sup_wb_c = 1'b1;
            end

            OP_SYS_OP: begin
                cidx       = ex_mar.reg_f;
                case (ex_uop.imm15[4:0])
                    SYS_MOV_FROM_CR[4:0]: begin
                        if ((cidx != 3'd0) && (cidx != 3'd2) && (cidx != 3'd3)) begin
                            core_do_fault_c = 1'b1; core_fvec_c = 8'd6;
                        end
                    end
                    SYS_MOV_TO_CR[4:0]: begin
                        core_sup_wb_c = 1'b1;
                        if (cidx == 3'd0) begin
                            if (cur_src_a[31] && !cur_src_a[0]) begin
                                core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                            end else begin
                                core_force_fl_c = 1'b1;
                            end
                        end else if (cidx == 3'd2) begin
                            // CR2 write
                        end else if (cidx == 3'd3) begin
                            core_force_fl_c = 1'b1;
                        end else begin
                            core_do_fault_c = 1'b1; core_fvec_c = 8'd6;
                        end
                    end
                    SYS_MOV_FROM_DR[4:0]: ;
                    SYS_MOV_TO_DR[4:0]: core_sup_wb_c = 1'b1;
                    SYS_MOV_FROM_TR[4:0]: begin
                        if (cidx < 3'd3) begin core_do_fault_c = 1'b1; core_fvec_c = 8'd6; end
                    end
                    SYS_MOV_TO_TR[4:0]: begin
                        core_sup_wb_c = 1'b1;
                        if (cidx < 3'd3) begin core_do_fault_c = 1'b1; core_fvec_c = 8'd6; end
                    end
                    SYS_LMSW[4:0]:   begin core_sup_wb_c = 1'b1; core_force_fl_c = 1'b1; end
                    SYS_CLTS[4:0]:   core_sup_wb_c = 1'b1;
                    SYS_INVLPG[4:0]: begin core_sup_wb_c = 1'b1; core_force_fl_c = 1'b1; end
                    SYS_INVD[4:0]:   begin core_sup_wb_c = 1'b1; core_force_fl_c = 1'b1; end
                    SYS_HLT[4:0]:    begin core_sup_wb_c = 1'b1; core_hlt_next_c = 1'b1; end
                    SYS_CPUID_EAX[4:0], SYS_CPUID_EBX[4:0], SYS_CPUID_ECX[4:0], SYS_CPUID_EDX[4:0]: ;
                    default:    core_sup_wb_c = 1'b1;
                endcase
            end

            OP_EVENT_OP: begin
                core_sup_wb_c = 1'b1;
                if (ex_uop.imm15[3:0] == EVT_RAISE_UD[3:0]) begin
                    core_do_fault_c = 1'b1; core_fvec_c = 8'd6;
                end else if (ex_uop.imm15[3:0] == EVT_RAISE_GP0[3:0]) begin
                    core_do_fault_c = 1'b1; core_fvec_c = 8'd13; core_fherr_c = 1'b1;
                end
            end

            default: ;
        endcase
    end

    wire [31:0] cur_mov_val_c = (ex_sz_r == 2'd0) ? {24'd0, cur_src_a[7:0]} :
                                (ex_sz_r == 2'd1) ? {16'd0, cur_src_a[15:0]} :
                                                    cur_src_a;
    // Pure-FF predecoded fast-result mux (OP_MOV bypasses Add4 completely; 0 ex_uop.op LUTs on pri_res_r/w0_val_r!)
    wire        core_fast_use_alu_c = ex_dec_r.fast_use_alu;
    logic [31:0] core_fast_non_alu_c;
    always_comb begin
        case (ex_dec_r.fast_nonalu_sel)
            2'd0:    core_fast_non_alu_c = fmt_mem_val_c;
            2'd1:    core_fast_non_alu_c = cur_mov_val_c;
            2'd2:    core_fast_non_alu_c = cur_mem_off;
            default: core_fast_non_alu_c = {31'd0, ex_mar_cc_true};
        endcase
    end
    wire [31:0] core_fast_res_c = core_fast_use_alu_c ? alu_res_c : core_fast_non_alu_c;

    // ALU-free fast-store data directly off ga_byp_w/gb_byp_w + pre-encoded ex_dec_r.fast_st_is_*
    // (bypasses cur_src_b/Mux297 & collapses .e_pre_wdata into a flat 4:1 mux -> -3.0ns off S2 #7/#12!)
    wire [31:0] fast_st_sa_w = (ex_sa_sel_r == 3'd0)
                             ? (ex_sa_hi8_r ? {24'd0, ga_byp_w[15:8]} : ga_byp_w)
                             : sa_non_gpr_w;
    wire [31:0] fast_st_sb_w = ex_sb_hi8_r ? {24'd0, gb_byp_w[15:8]} : gb_byp_w;
    wire [31:0] fast_non_alu_wdata_c =
        (rep_dw2_r && (ex_uop.mem_op == MEM_STORE)) ? {fast_st_sa_w[15:0], fast_st_sa_w[15:0]} :
        ex_dec_r.fast_st_is_call                    ? call_eip_res_c :
        ex_dec_r.fast_st_is_setcc                   ? {31'd0, ex_mar_cc_true} :
        ex_dec_r.fast_st_is_sb                      ? fast_st_sb_w :
                                                      fast_st_sa_w;
    // Pre-mux non-GPR store sources BEFORE selecting against fast_st_sa_w / fast_st_sb_w!
    wire        e_pre_st_is_sec_mem = (ex_state == EX_SEC_WR) && ex_sec_from_mem_r;
    wire        e_pre_st_is_pri_sec = (ex_state == EX_PRI_WR) || (ex_state == EX_SEC_WR);
    wire [31:0] e_pre_st_other_w = e_pre_st_is_sec_mem     ? mem_val_r :
                                   e_pre_st_is_pri_sec     ? pri_store_w :
                                   ex_dec_r.fast_st_is_call ? call_eip_res_c :
                                                             {31'd0, ex_mar_cc_true};
    wire [1:0]  e_pre_st_mux_sel    = (e_pre_st_is_pri_sec || ex_dec_r.fast_st_is_call || ex_dec_r.fast_st_is_setcc) ? 2'd3 :
                                      rep_dw2_r                                                                      ? 2'd2 :
                                      ex_dec_r.fast_st_is_sb                                                         ? 2'd1 : 2'd0;
    logic [31:0] e_pre_st_wdata_w;
    always_comb begin
        case (e_pre_st_mux_sel)
            2'd1:    e_pre_st_wdata_w = fast_st_sb_w;
            2'd2:    e_pre_st_wdata_w = {fast_st_sa_w[15:0], fast_st_sa_w[15:0]};
            2'd3:    e_pre_st_wdata_w = e_pre_st_other_w;
            default: e_pre_st_wdata_w = fast_st_sa_w;
        endcase
    end
    wire        e_st_rmw_alu_w  = ((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE)) && cur_is_rmw && ex_dec_r.is_alu_op;
    wire [31:0] e_ws_wdata_w    = e_st_rmw_alu_w ? alu_res_c : e_pre_st_wdata_w;
    (* keep *) wire        e_auth_use_alu_k = (ex_uop.mem_op != MEM_IO_WR) && e_st_rmw_alu_w;
    (* keep *) wire [31:0] e_auth_nonalu_k  = (ex_uop.mem_op == MEM_IO_WR) ? cur_src_b : e_pre_st_wdata_w;

    // Pure-FF 3-bit cold_latch_res_c (separated from core_fast_non_alu_c so cur_mov_val_c bypasses Mux470 -> -4.5ns S2 #9!)
    logic        latch_use_alu_c;
    logic [31:0] cold_latch_res_c;
    always_comb begin
        latch_upd_szp_c     = (ex_uop.op == OP_BCD) ? 1'b0 : core_upd_szp_c;
        latch_use_alu_c     = ex_dec_r.is_alu_op;
        latch_cmpxchg_eax_c = 1'b0;
        latch_efl_c         = (ex_uop.op == OP_BCD) ? bcd_efl_c : core_efl_c;
        latch_sup_wb_c      = (ex_uop.op == OP_BCD) ? 1'b0      : core_sup_wb_c;
        case (ex_dec_r.latch_res_sel)
            3'd1:    cold_latch_res_c = cold_sys_res_c;
            3'd2:    cold_latch_res_c = bcd_res_c;
            3'd3:    cold_latch_res_c = bt_ea_res_c;
            3'd5:    cold_latch_res_c = call_eip_res_c;
            default: cold_latch_res_c = bt_res_c;
        endcase
        latch_res_c = (ex_dec_r.latch_res_sel == 3'd0) ? core_fast_non_alu_c : cold_latch_res_c;
    end

    // Fast 1-cycle EFLAGS for EX_RUN/EX_EXEC_CORE (ONLY ALU + CLC/STC/CMC/CLD/STD/SAHF off gm[0][15:8];
    // ZERO cur_src_a / sa_non_gpr_w / POPF / IRET -> severs ex_dec_r.sa_sub -> EFLAGS -3.5ns!)
    logic [31:0] core_fast_efl_c;
    always_comb begin
        if (ex_dec_r.is_alu_op) begin
            core_fast_efl_c = alu_efl_c;
        end else if (ex_dec_r.is_flags_ctl) begin
            core_fast_efl_c = eflags_arch;
            case (ex_uop.imm15[3:0])
                FCTL_CLC[3:0]:  core_fast_efl_c[EFL_BIT_CF] = 1'b0;
                FCTL_STC[3:0]:  core_fast_efl_c[EFL_BIT_CF] = 1'b1;
                FCTL_CMC[3:0]:  core_fast_efl_c[EFL_BIT_CF] = ~EFLAGS[EFL_BIT_CF];
                FCTL_CLD[3:0]:  core_fast_efl_c[EFL_BIT_DF] = 1'b0;
                FCTL_STD[3:0]:  core_fast_efl_c[EFL_BIT_DF] = 1'b1;
                FCTL_SAHF[3:0]: core_fast_efl_c = (eflags_arch & ~32'h0000_00D5) | ({24'd0, gm[0][15:8]} & 32'h0000_00D5) | EFL_FIXED;
                default: ;
            endcase
        end else begin
            core_fast_efl_c = eflags_arch;
        end
    end

    // Pure-FF pri_store_w (CMPXCHG now latches eq_l ? cur_src_b : cx_src_w into pri_res_r -> kills all 24 z486->memory paths!)
    wire [31:0] pri_store_w = pri_res_r;

    // =========================================================================
    // EX-Owned Authoritative MMU Request Registers & VIPT/Auth Muxing
    // =========================================================================
    reg               ex_auth_req_r;
    z486_auth_kind_t  ex_auth_kind_r;
    reg               ex_auth_sup_r;
    reg               ex_auth_seglin_r;
    reg  [2:0]        ex_auth_seg_r;
    reg  [31:0]       ex_auth_off_r;
    reg  [31:0]       ex_auth_lin_r;
    reg  [3:0]        ex_auth_bytes_r;
    reg  [31:0]       ex_auth_wdata_r;
    reg               ex_sec_is_second_r;
    reg  [1:0]        pm_wait_mode_r;
    reg               ex_need_cs_flush_r;

    // Secondary store linear address (SEC_PUSH / SEC_ST_EA [for MEM_POP+SEC_ST_EDI] / SEC_ST_EDI):
    // Pure-FF ex_ms_def_base_r severs EX_X87_WAIT/EX_PM_WAIT & 8:1 seg mux completely from sec_lin -> ex_mem_lin_r / e_phys_r!
    (* keep, maxfan = 16 *) wire [2:0] ex_aux_sidx = pm_busy ? (pm_mem_req ? pm_mem_seg : pm_sys_idx) :
                                                     (ex_state == EX_X87_WAIT) ? xmem_seg             :
                                                                                 ex_mar.eff_data_seg;
    wire [31:0] ex_aux_sbase    = segs[ex_aux_sidx].base;
    wire        sec_is_st_ea_w  = ex_dec_r.sec_is_st_ea;
    wire        sec_is_st_edi_w = ex_dec_r.sec_is_st_edi;
    wire [31:0] sec_push_off = cur_stack32 ? esp_sub_w : {16'd0, esp_sub_w[15:0]};
    wire [31:0] sec_edi_off  = ex_mar.asz32 ? gm[7] : {16'd0, gm[7][15:0]};
    wire [31:0] sec_ea_off   = ex_pred_tgt; // Unified with ex_pred_tgt (mutually exclusive with branches -> -128 FFs!)
    wire [2:0]  sec_seg      = (ex_uop.sec_op == SEC_PUSH) ? ZSEG_SS :
                               sec_is_st_ea_w              ? ex_mar.eff_data_seg : ZSEG_ES;
    wire [31:0] sec_off      = (ex_uop.sec_op == SEC_PUSH) ? sec_push_off :
                               sec_is_st_ea_w              ? sec_ea_off   : sec_edi_off;
    wire [31:0] sec_base     = (ex_uop.sec_op == SEC_PUSH) ? segs[ZSEG_SS].base :
                               sec_is_st_ea_w              ? ex_ms_def_base_r   : segs[ZSEG_ES].base;
    // Dedicated 12-bit base for sec_lo13_c (pure-FF ex_ms_def_base_r severs 8:1 segs[] mux!)
    wire [11:0] sec_base_lo12_w = sec_is_st_ea_w ? ex_ms_def_base_r[11:0] : segs[ZSEG_ES].base[11:0];
    // Single-adder 3:2 CSA for SEC_PUSH linear address (0-LUT sp_d32 & shared 16b wrap -> deletes Add26 & sp_lin16, -3.5ns!)
    logic [31:0] sec_lin;
    always_comb begin
        logic [31:0] sp_d32, sp_csa_s, sp_csa_cy, sp_lin32, non_push_lin;
        logic [15:0] ss_hi_p1, sp_lin16_hi;
        logic        sp_c15_csa, sp_c_lo16, sp_c_sub16, sp_c16;
        sp_d32       = {30'h3FFF_FFFF, !ex_dec_r.bytes[2], 1'b0}; // -2 or -4
        sp_csa_s     = segs[ZSEG_SS].base ^ gm[4] ^ sp_d32;
        sp_csa_cy    = ((segs[ZSEG_SS].base & gm[4]) | ((segs[ZSEG_SS].base | gm[4]) & sp_d32)) << 1;
        sp_lin32     = sp_csa_s + sp_csa_cy;
        ss_hi_p1     = ss_base_hi_p1_r;
        sp_c15_csa   = segs[ZSEG_SS].base[15] | gm[4][15];
        sp_c_lo16    = sp_lin32[16] ^ sp_csa_s[16] ^ sp_csa_cy[16];
        sp_c_sub16   = esp_sub_w[16] ^ gm[4][16] ^ 1'b1;
        sp_c16       = sp_c_lo16 ^ sp_c15_csa ^ sp_c_sub16;
        sp_lin16_hi  = sp_c16 ? ss_hi_p1 : segs[ZSEG_SS].base[31:16];
        non_push_lin = (sec_is_st_ea_w ? ex_ms_def_base_r : segs[ZSEG_ES].base) +
                       (sec_is_st_ea_w ? sec_ea_off       : sec_edi_off);
        sec_lin      = (ex_uop.sec_op == SEC_PUSH)
                     ? {cur_stack32 ? sp_lin32[31:16] : sp_lin16_hi, sp_lin32[15:0]}
                     : non_push_lin;
    end
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (reset_n && (ex_uop.sec_op == SEC_PUSH) && (ex_state != EX_IDLE)) begin
            if ((cur_bytes != 4'd2) && (cur_bytes != 4'd4))
                $fatal(1, "z486: SEC_PUSH unexpected cur_bytes=%0d!", cur_bytes);
            if (!cur_stack32 && (sec_lin !== (segs[ZSEG_SS].base + {16'd0, esp_sub_w[15:0]})))
                $fatal(1, "z486: SEC_PUSH 16b sec_lin=%08h != ref=%08h", sec_lin, segs[ZSEG_SS].base + {16'd0, esp_sub_w[15:0]});
        end
        if (reset_n && sec_is_st_ea_w && (ex_state != EX_IDLE) && (ex_ms_def_base_r !== segs[ex_mar.eff_data_seg].base))
            $fatal(1, "z486: sec_is_st_ea_w ex_ms_def_base_r=%08h != segs[%0d].base=%08h",
                   ex_ms_def_base_r, ex_mar.eff_data_seg, segs[ex_mar.eff_data_seg].base);
    end
    // synthesis translate_on

    // X87 pre-memory check wiring
    wire x87_need_pre      = (ex_state == EX_RUN) && (ex_uop.eu_sel == EU_X87);
    // Local 1-LUT pre-check from pure-FF z486_eu3_x87 flags + predecoded x87_has_mem (kills 3.7ns z486<->x87 round-trip!)
    wire x87_pre_mem_wait  = ex_dec_r.x87_has_mem && !ex_dec_r.x87_nonwaiting &&
                             !x87_pre_nm_fault && !x87_pre_noop_skip_f;
    assign x87_pre_noop_skip = x87_need_pre && x87_pre_noop_skip_f;
    assign x87_pre_fault     = x87_need_pre && (x87_pre_nm_fault || (x87_pre_mem_wait && x87_pre_wait_mf));
    assign x87_pre_vec       = x87_pre_nm_fault ? 8'd7 : 8'd16;
    assign x87_pre_irq_abort = x87_need_pre && x87_pre_mem_wait && x87_pre_wait_irq;
    assign x87_pre_ready     = !(x87_need_pre && x87_pre_mem_wait && x87_pre_wait_stall);
    assign x87_eff_seg     = cur_eff_seg;
    assign x87_ea_off      = cur_mem_off;
    // 1-LUT pre-merged x87_pre_pass directly from registered z486_eu3_x87|pre_nomem_ok_r/pre_mem_ok_r (-1.13ns off EX_X87_WAIT!)
    wire x87_pre_pass      = !x87_need_pre ||
                             ((ex_dec_r.x87_has_mem && !ex_dec_r.x87_nonwaiting) ? x87_pre_mem_ok : x87_pre_nomem_ok);

    // Direct 1-cycle fast-store & fast-branch signals using predecoded ex_dec_r.br_is_* FFs (-1.5ns off ex_uop.op -> EIP!)
    wire ex_run_st_fault = ex_dec_r.fast_st_is_call && rel_br_fault;
    wire fast_br_res_c   = ex_dec_r.br_is_rel_ok || ex_dec_r.br_is_ret_near;
    wire fast_br_tk_c    = ex_dec_r.br_is_jcc_rel ? ex_mar_cc_true :
                           (ex_dec_r.br_is_rel_ok || ex_dec_r.br_is_ret_near);
    wire fast_br_ind_c   = ex_dec_r.br_is_ret_near;
    wire [31:0] fast_br_tgt_c = ex_dec_r.br_is_ret_near ? ret_br_tgt_w : rel_br_tgt;
    wire [2:0] fast_rm_sidx_c = (ex_uop.dst >= REG_ES && ex_uop.dst <= REG_GS)
                              ? 3'(ex_uop.dst - REG_ES) : ex_mar.sreg_idx;
    wire fast_force_fl_c = (ex_uop.op == OP_SEG_LOAD_RM) && !vm && (fast_rm_sidx_c == ZSEG_CS);
    // OP_JCC_REL with rel_br_fault routes via EX_PRI_WR (is_latch_wb) -> severs fres_v_r/eflags_arch from fast_gp_fault_c!
    wire fast_gp_fault_c = ex_dec_r.br_is_rel_ok && !ex_dec_r.br_is_jcc_rel && rel_br_fault;
    wire ex_run_needs_ld_w = (cur_is_load_mem || cur_is_rmw) && !e_m_ld_hit_r;
    wire ex_run_fast_st    = (ex_state == EX_RUN) && (cur_is_only_st || (cur_is_rmw && e_m_ld_hit_r)) &&
                             !cur_is_multi_ex && !cur_is_latch_wb && !ex_run_st_fault;
    wire ex_core_fast_st   = (ex_state == EX_EXEC_CORE) && cur_is_store_mem && !cur_is_multi_ex && !cur_is_latch_wb;

    wire m_is_rmw_w      = (m_r.uop.mem_op == MEM_RMW);
    wire m_is_store_w    = (m_r.uop.mem_op == MEM_STORE) || m_is_rmw_w ||
                           (m_r.uop.mem_op == MEM_PUSH)  || (m_r.uop.mem_op == MEM_STORE_SYS);
    wire m_is_sys_mem_w  = (m_r.uop.mem_op == MEM_LOAD_SYS) || (m_r.uop.mem_op == MEM_STORE_SYS);
    wire m_uses_vipt_w   = m_r.dec.is_load_mem || m_is_store_w || m_r.dec.is_x87_prep_st;

    wire cur_uses_vipt      = cur_is_load_mem || cur_is_store_mem || cur_is_probe_w || ex_is_x87_prep_st_r;
    wire e_vipt_ok          = e_from_m_r || e_leg_probed_r;
    wire e_probe_w_fast_ok_w = cur_is_probe_w && e_vipt_ok && !e_seg_fault_r && e_probe_w_ok_r && !dr7_any_en_r;
    wire ex_pri_fast_st     = (ex_state == EX_PRI_WR) && cur_is_store_mem && !pri_abs_chk_r && !pri_fault_r;
    wire ex_sec_fast_st     = (ex_state == EX_SEC_WR);
    wire e_needs_vipt_probe = !e_vipt_ok &&
                              ((ex_state == EX_SEC_WR) ||
                               (cur_uses_vipt && (ex_state == EX_RUN)) ||
                               (cur_is_store_mem && ((ex_state == EX_EXEC_CORE) || (ex_state == EX_PRI_WR))));
    // Pipelined 1.0c/iter REP MOVS: while EX_SEC_WR commits ES:[EDI_k] on Write Port B,
    // the idle VIPT Read Port 0 resolves DS:[ESI_{k+1}] using pre-translated rep_ds_pfn_r (zero u_tlb / rep_no_overlap on VIPT mux!).
    wire        rep_pipe_active   = rep_pipe_r;
    wire [31:0] rep_ds_next_lin   = {rep_ds_lin_hi_r, rep_ds_next_lin_lo_r[11:0]};
    wire        rep_ds_same_page  = rep_ds_valid_r && !dr7_any_en_r &&
                                    !rep_ds_next_off_lo_r[12] && !rep_ds_next_lin_lo_r[12] &&
                                    (rep_ds_next_off_lo_r[11:3] != 9'h1FF);
    wire [7:0]  rep_ds_blk        = rep_ds_next_lin_lo_r[11:4];
    wire [7:0]  rep_es_blk        = ex_mem_lin_r[11:4];
    wire        rep_no_overlap    = rep_pfn_diff_r ||
                                    ((rep_ds_blk != rep_es_blk) &&
                                     (rep_ds_blk != (rep_es_blk + 8'd1)) &&
                                     (rep_es_blk != (rep_ds_blk + 8'd1)));
    // Dword-coalesced 16-bit forward REP MOVSW / REP STOSW predicates (uses parallel pre-muxed ecx_*_w -> -2.5ns!)
    wire        ecx_hi_nz_w        = ex_mar.asz32 && !ecxhi_z_w;
    wire        ecx_ge4_w          = ecx_hi_nz_w || !ecx_b1_z_w || ecx_lo8_ge4_w;
    wire        ecx_ge3_w          = ecx_ge4_w   || (gm[1][1:0] == 2'b11);
    wire        ecx_nxt_ge2_w      = rep_dw2_r ? ecx_ge4_w : ecx_ge3_w;
    wire        rp_ecx_nxt_ge2_w   = rep_dw2_r ? rep_ecx_ge4_r : rep_ecx_ge3_r;
    wire        rep_w16_fwd_ok     = rep_active && !ex_mar.osz32 && ex_mar.opcode[0] && !EFLAGS[EFL_BIT_DF] &&
                                     !dr7_any_en_r && !single_step && !EFLAGS[EFL_BIT_TF];
    // For 16-bit forward REP MOVSW, rep_pipe_r already guarantees rep_active && !EFLAGS[DF] && !dr7_any_en_r
    // (severs dr7_any_en_r 100% from movs_dw2_nxt_w -> rep_pipe_addr_nold_dw -> e_res_phys_r -0.940ns!)
    wire        movs_dw2_nxt_w     = rep_pipe_r && !ex_mar.osz32 && ex_mar.opcode[0] &&
                                     !single_step && !EFLAGS[EFL_BIT_TF] && rp_ecx_nxt_ge2_w &&
                                     (ex_mem_lin_r[1:0] == (rep_dw2_r ? 2'b00 : 2'b10)) &&
                                     (ex_mem_off_r[1:0] == (rep_dw2_r ? 2'b00 : 2'b10)) &&
                                     (rep_ds_next_lin_lo_r[1:0] == 2'b00) && (rep_ds_next_off_lo_r[1:0] == 2'b00) &&
                                     !rep_ds_next_lin_lo_r[12] && (rep_ds_next_lin_lo_r[11:0] <= 12'hFFC) &&
                                     !rep_ds_next_off_lo_r[12] && (rep_ds_next_off_lo_r[11:0] <= 12'hFFC);
    wire [3:0]  movs_nxt_bytes_w   = movs_dw2_nxt_w ? 4'd4 : cur_bytes;
    wire        rep_pipe_vipt_en  = rep_pipe_active && rep_ds_same_page && rep_no_overlap;
    assign vipt_owner_is_m     = m_live_w && !e_needs_vipt_probe_r;
    assign vipt_active_w       = vipt_owner_is_m ? m_uses_vipt_w : e_needs_vipt_probe_r;
    wire e_st_hold_ok_w = e_vipt_ok && !e_seg_fault_r && e_st_any_ok_r && !dr7_any_en_r;
    assign e_pre_st_req_w      = !e_squash_w && e_vipt_ok && !e_seg_fault_r &&
                                 (ex_run_fast_st || ex_core_fast_st || ex_pri_fast_st || ex_sec_fast_st);
    // Pure-FF direct L1D miss / VGA read launch from EX_RUN when fast_tlb already passed (-3 cycles/miss!)
    assign e_pre_rd_miss_req_w = !e_squash_w && (ex_state == EX_RUN) && x87_pre_pass &&
                                 (cur_is_load_mem || cur_is_rmw) && !e_seg_fault_r && e_rd_tlb_ok_r &&
                                 ((e_from_m_r && !e_m_ld_hit_r && !e_m_ld_retry_r) ||
                                  (!e_from_m_r && e_leg_probed_r && e_is_vga_r));

    function automatic logic [3:0] calc_res_be_fn(input logic [1:0] lo2, input logic [3:0] nbytes);
        if (nbytes[3] || (({1'b0, lo2} + {1'b0, nbytes[2:0]}) > 4'd4))
            calc_res_be_fn = 4'h0;
        else case (nbytes[2:0])
            3'd1:    calc_res_be_fn = 4'h1 << lo2;
            3'd2:    calc_res_be_fn = 4'h3 << lo2;
            default: calc_res_be_fn = 4'hF << lo2;
        endcase
    endfunction

    // Stage-E legacy/REP VIPT load resolve + Stage-M macro VIPT load resolve
    wire        e_res_valid_ref = (ex_state == EX_SEC_WR) ? (rep_pipe_r && ex_vipt_match_r) :
                                  ((ex_state == EX_RUN) && (cur_is_load_mem || cur_is_rmw) &&
                                   !e_from_m_r && e_leg_probed_r && !e_seg_fault_r && e_rd_tlb_ok_r && !e_is_vga_r && e_ld_pr_ok_r);
    wire [31:0] e_res_phys_ref  = (ex_state == EX_SEC_WR) ? {rep_ds_pfn_r, rep_ds_next_lin_lo_r[11:0]} :
                                                            e_phys_r;
    wire  [3:0] e_res_bytes_ref = (ex_state == EX_SEC_WR) ? ((rep_ds_next_lin_lo_r[1:0] == 2'b00) ? 4'd4 : cur_bytes) :
                                                            ex_vipt_bytes_r;
    wire  [3:0] e_res_be_ref    = calc_res_be_fn(e_res_phys_ref[1:0], e_res_bytes_ref);
    assign e_res_valid_w = !e_squash_w && e_res_valid_r;
    assign e_res_phys_w  = e_res_phys_r;
    assign e_res_be_w    = e_res_be_r;
    assign m_res_valid_w = !e_squash_w && !e_res_valid_r && !e_needs_vipt_probe_r &&
                           m_valid_r && m_is_ld_or_rmw && m_ld_pr_ok_r && !m_r.seg_fault && m_r.single_dw;
    assign m_res_be_w    = m_r.res_be;

    // Stage-E legacy segment check + Stage-M/E TLB check mux (Stage-M segment check is precomputed in A2->M -> deletes 120b mux!)
    always_comb begin
        ex_vipt_load_req   = 1'b0;
        vipt_match_in_w    = 1'b0;
        vipt_ssel_hi_in_w  = ex_vipt_ssel_hi_r;
        vipt_sflags_in_w   = ex_vipt_sflags_r;
        vipt_slim_eff_in_w = ex_vipt_slim_eff_r;
        ex_vipt_seg_lin    = (ex_state == EX_SEC_WR) ? 1'b0 : cur_seg_lin;
        ex_vipt_seg        = ex_vipt_seg_r;
        ex_vipt_off        = cur_mem_off;
        ex_vipt_bytes      = ex_vipt_bytes_r;

        if (!e_needs_vipt_probe_r) begin
            ex_vipt_load_req = m_r.dec.is_load_mem || m_is_rmw_w;
            ex_vipt_is_wr    = m_is_store_w || m_r.dec.is_x87_prep_st;
            ex_vipt_sup      = m_is_sys_mem_w;
            ex_vipt_lin_w    = m_mem_lin_r;
        end else begin
            ex_vipt_is_wr   = (ex_state == EX_SEC_WR) || cur_is_store_mem ||
                              ((ex_state == EX_RUN) && (cur_is_probe_w || ex_is_x87_prep_st_r));
            ex_vipt_sup     = (ex_state == EX_SEC_WR) ? 1'b0 : cur_is_sys_mem;
            ex_vipt_lin_w   = cur_mem_lin;

            if (!e_vipt_ok && (ex_state == EX_RUN) && (cur_is_load_mem || cur_is_rmw)) begin
                ex_vipt_load_req = 1'b1;
            end
        end
    end

    // Single shared authoritative linear adder for EX_PM_WAIT & EX_X87_WAIT, pipelined 1 cycle
    // (100% cold paths; severs pm_mem_req/xmem_off -> Add21 -> mmu_arb acur_lin_r / tlb_lin_addr_r -310ns TNS!)
    wire [31:0] side_auth_base_c = ((ex_state == EX_PM_WAIT) && pm_mem_lin) ? 32'd0 : ex_aux_sbase;
    wire [31:0] side_auth_off_c  = (ex_state == EX_PM_WAIT) ? pm_mem_off : xmem_off;
    wire [31:0] side_auth_lin_c  = side_auth_base_c + side_auth_off_c;
    wire        side_auth_pend_w = ((ex_state == EX_PM_WAIT) && pm_mem_req) ||
                                   ((ex_state == EX_X87_WAIT) && xmem_req);
    reg         side_auth_req_r;
    reg  [31:0] side_auth_lin_r;
    reg  [2:0]  side_auth_seg_r;
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            side_auth_req_r <= 1'b0;
        end else if (mmu_auth_done || !side_auth_pend_w) begin
            side_auth_req_r <= 1'b0;
        end else begin
            side_auth_req_r <= 1'b1;
        end
    end
    always_ff @(posedge clk) begin
        if (!side_auth_req_r && side_auth_pend_w) begin
            side_auth_lin_r <= side_auth_lin_c;
            side_auth_seg_r <= (ex_state == EX_PM_WAIT) ? pm_mem_seg : xmem_seg;
        end
    end

    // Shared Authoritative MMU Port Mux (PM > X87 > EX)
    // Pure-FF side_auth_req_r select on mmu_auth_seg (severs EX_PM_WAIT +5.9ns IC -> aseg_lim_eff_r -6.074ns S03 #2!)
    always_comb begin
        mmu_auth_seg = side_auth_req_r ? side_auth_seg_r : ex_auth_seg_r;
        if (ex_state == EX_PM_WAIT) begin
            mmu_auth_req     = side_auth_req_r;
            mmu_auth_kind    = pm_mem_kind;
            mmu_auth_sup     = pm_mem_sup;
            mmu_auth_seg_lin = pm_mem_lin;
            mmu_auth_off     = pm_mem_off;
            mmu_auth_lin_in  = side_auth_lin_r;
            mmu_auth_bytes   = pm_mem_bytes;
            mmu_auth_wdata64 = pm_mem_wdata;
        end else if (ex_state == EX_X87_WAIT) begin
            mmu_auth_req     = side_auth_req_r;
            mmu_auth_kind    = xmem_probe_w ? AUTH_PROBE_W : (xmem_wr ? AUTH_WR : AUTH_RD);
            mmu_auth_sup     = 1'b0;
            mmu_auth_seg_lin = 1'b0;
            mmu_auth_off     = xmem_off;
            mmu_auth_lin_in  = side_auth_lin_r;
            mmu_auth_bytes   = xmem_bytes;
            mmu_auth_wdata64 = {32'd0, xmem_wdata};
        end else begin
            mmu_auth_req     = ex_auth_req_r;
            mmu_auth_kind    = ex_auth_kind_r;
            mmu_auth_sup     = ex_auth_sup_r;
            mmu_auth_seg_lin = ex_auth_seglin_r;
            mmu_auth_off     = ex_auth_off_r;
            mmu_auth_lin_in  = ex_auth_lin_r;
            mmu_auth_bytes   = ex_auth_bytes_r;
            mmu_auth_wdata64 = {x87_res_hi, ex_auth_wdata_r};
        end
    end

    // EU2 Sidecar (drop redundant 1-input (* keep *) buffers to save 64 LCELLs!)
    wire eu2_disp_now = !e_squash_w && !eu2_busy &&
                        (((ex_state == EX_RUN) && (ex_dec_r.eu2_run_ok || (cur_is_eu2_op && e_m_ld_hit_r))) ||
                         ((ex_state == EX_EXEC_CORE) && cur_is_eu2_op));
    assign eu2_start  = eu2_disp_now;
    assign eu2_sz_enc = (ex_sz_r == 2'd0) ? 2'd0 : ((ex_sz_r == 2'd1) ? 2'd1 : 2'd2);
    assign eu2_src_a  = alu_src_a;
    assign eu2_src_b  = cur_src_b;
    assign eu2_t1_in  = (ex_uop.op == OP_CMPXCHG_STEP) ? gm[0] :
                        (ex_uop.op == OP_SHLD || ex_uop.op == OP_SHRD)
                      ? (ex_mar.opcode[0] ? gm[1] : {24'd0, ex_mar.imm[7:0]}) : t[1];

    reg        x87_start_r, x87_wait_r, x87_prep_probe_ok_r;
    reg [31:0] side_sa_r, side_sb_r;
    assign x87_start       = x87_start_r;
    assign x87_is_wait_fpu = x87_wait_r;
    assign x87_src_a       = side_sa_r;
    assign x87_src_b       = side_sb_r;

    reg        pm_suop_r, pm_sexc_r, pm_sirq_r, pm_eherr_r, pm_ezero_r, pm_etrap_r;
    reg [3:0]  pm_ubytes_r;
    reg [7:0]  pm_evec_r, pm_ivec_r;
    reg [15:0] pm_eerr_r;
    assign pm_start_uop   = pm_suop_r;
    assign pm_uop_bytes   = pm_ubytes_r;
    assign pm_src_a       = side_sa_r;
    assign pm_src_b       = side_sb_r;
    assign pm_start_exc   = pm_sexc_r;
    assign pm_exc_vec     = pm_evec_r;
    assign pm_exc_herr    = pm_eherr_r;
    assign pm_exc_err     = pm_ezero_r ? 16'd0 : pm_eerr_r;
    assign pm_exc_is_trap = pm_etrap_r;
    assign pm_start_irq   = pm_sirq_r;
    assign pm_irq_vec     = pm_ivec_r;

    // Frontend Flush, BTB Update, SMC Snoop, TLB & Debug Clear Registers
    (* preserve, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) reg ex_flush_v_r;
    (* preserve, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) reg ex_flush_pipe_r;
    reg        ex_flush_wd_r, ex_flush_rsb_keep_r;
    reg [1:0]  ex_flush_rsb_sp_r;
    reg [2:0]  ex_flush_rsb_cnt_r;
    reg [31:0] ex_flush_eip_r;
    reg        ex_br_v_r, ex_br_tk_r, ex_br_ind_r, ex_br_cond_r;
    reg [1:0]  ex_br_ctr_r;
    reg [11:0] ex_br_pht_idx_r;
    reg [31:0] ex_br_eip_r, ex_br_tgt_r;
    reg        tlb_fa_r, tlb_ip_r;
    reg [31:0] tlb_ip_lin_r;
    reg        dbg_dclr_r;

    wire e_pre_st_commit_now = e_pre_st_req_w && e_pre_st_hit_w;
    wire fast_st_commit_now  = e_pre_st_commit_now;
    // Simulation/cosim tap at Stage-E architectural store commit (guaranteed program order before next i_issue!)
    wire        cosim_enq_st_acc   = e_pre_st_commit_now;
    wire [31:0] cosim_enq_st_addr  = e_phys_r;
    wire  [3:0] cosim_enq_st_be    = e_st_be_w;
    logic [31:0] cosim_enq_st_wdata;
    always_comb begin
        case (e_phys_r[1:0])
            2'd0:    cosim_enq_st_wdata = e_ws_wdata_w;
            2'd1:    cosim_enq_st_wdata = {e_ws_wdata_w[23:0], 8'd0};
            2'd2:    cosim_enq_st_wdata = {e_ws_wdata_w[15:0], 16'd0};
            default: cosim_enq_st_wdata = {e_ws_wdata_w[7:0],  24'd0};
        endcase
    end
    wire auth_st_commit_now  = (ex_state == EX_SEC_WAIT) && mmu_auth_done && !mmu_auth_fault;
    wire x87_st_commit_now   = (ex_state == EX_X87_WAIT) && xmem_req && !xmem_probe_w && xmem_wr &&
                               mmu_auth_done && !mmu_auth_fault;

    assign ex_flush_valid      = ex_flush_v_r;
    assign ex_flush_eip        = ex_flush_eip_r;
    assign ex_flush_wait_drain = ex_flush_wd_r;
    assign ex_flush_rsb_keep   = ex_flush_rsb_keep_r;
    assign ex_flush_rsb_sp     = ex_flush_rsb_sp_r;
    assign ex_flush_rsb_cnt    = ex_flush_rsb_cnt_r;
    assign ex_br_valid         = ex_br_v_r;
    assign ex_br_eip           = ex_br_eip_r;
    assign ex_br_taken         = ex_br_tk_r;
    assign ex_br_is_ind        = ex_br_ind_r;
    assign ex_br_is_cond       = ex_br_cond_r;
    assign ex_br_tgt           = ex_br_tgt_r;
    assign ex_br_old_ctr       = ex_br_ctr_r;
    assign ex_br_pht_idx       = ex_br_pht_idx_r;
    assign smc_wr_valid        = fast_st_commit_now || auth_st_commit_now;
    // Pure-FF cur_mem_lin (EX_X87_WAIT FNSTENV/FNSAVE sets smc_pending_r >=2 cycles before retire -> severs EX_X87_WAIT from smc_squash_r -0.997ns!)
    assign smc_wr_lin          = cur_mem_lin;
    assign ex_store_page_valid_w = ((ex_state != EX_IDLE) && (ex_state != EX_MSROM_LAT) && (ex_state != EX_MSROM_ADDR) && cur_is_store_mem) ||
                                   (ex_state == EX_SEC_WR) || (ex_state == EX_SEC_WAIT);
    // Tight 32B-block MEIP SMC check (covers E..D2 sequential 60B span; conservative fallback if >=2 taken branches in flight)
    wire [26:0] ex_meip_blk32_p1_w = ex_cs_meip_blk_r + 27'd1;
    wire [26:0] smc_wr_end_blk32_w = (smc_wr_lin + 32'd7) >> 5;
    wire [2:0]  br_inflight_cnt_w  = {2'd0, (m_valid_r && m_r.pred_taken)} +
                                     {2'd0, (a1_valid_r && a1_r.pred_taken)} +
                                     {2'd0, (iq_valid && iq_pred_taken)} +
                                     {2'd0, (d2_valid && d2_pred_taken)};
    wire        smc_meip_hit_w   = (smc_wr_lin[31:5] == ex_cs_meip_blk_r) ||
                                   (smc_wr_lin[31:5] == ex_meip_blk32_p1_w) ||
                                   (smc_wr_end_blk32_w == ex_cs_meip_blk_r) ||
                                   (smc_wr_end_blk32_w == ex_meip_blk32_p1_w) ||
                                   ((br_inflight_cnt_w >= 3'd2) &&
                                    ((smc_wr_lin[31:8] == ex_cs_meip_blk_r[26:3]) ||
                                     (smc_wr_lin[31:8] == ex_meip_blk256_p1_r)));
    wire        smc_hit_all      = smc_hit || (smc_wr_valid && smc_meip_hit_w);
    wire        smc_active_now   = smc_pending_r || smc_hit_all;
    assign tlb_flush_all       = tlb_fa_r || pm_tlb_flush;
    assign tlb_invlpg_valid    = tlb_ip_r;
    assign tlb_invlpg_lin      = tlb_ip_lin_r;
    assign dbg_data_clear      = dbg_dclr_r;

    // DPI-C Lockstep & Telemetry Pulses
    reg        dpi_uop_valid;
    reg [10:0] dpi_uop_uip;
    reg        dpi_uop_end;
    reg        dpi_uop_faulted;
    reg [7:0]  dpi_uop_fvec;
    reg        dpi_insn_valid;

    // =========================================================================
    // Single-Cone Retire Arbitrator, Dual-Port MSROM Lookahead & 0-AGI D2 Handoff
    // =========================================================================
    reg [31:0] pri_efl_r;
    reg        pri_upd_szp_r;
    reg        pri_br_ind_r;
    reg        pri_force_flush_r;
    reg        pri_halted_next_r;
    reg        pri_cmpxchg_eax_r;

    wire        pri_zf_w    = (ex_sz_r == 2'd0) ? (pri_res_r[7:0]  == 8'd0)  :
                              (ex_sz_r == 2'd1) ? (pri_res_r[15:0] == 16'd0) :
                                                  (pri_res_r       == 32'd0);
    wire        pri_sf_w    = (ex_sz_r == 2'd0) ? pri_res_r[7]  :
                              (ex_sz_r == 2'd1) ? pri_res_r[15] : pri_res_r[31];
    wire        pri_pf_w    = ~(^pri_res_r[7:0]);
    wire [31:0] pri_efl_eff = pri_upd_szp_r
                            ? ((pri_efl_r & ~32'h0000_00C4) |
                               (pri_zf_w ? 32'h0000_0040 : 32'd0) |
                               (pri_sf_w ? 32'h0000_0080 : 32'd0) |
                               (pri_pf_w ? 32'h0000_0004 : 32'd0))
                            : pri_efl_r;

    // Fast EU0 pointer preview: keep RET imm16 (`SEC_ESP_ADD_IMM`) off `cand_ptr_gpr[4]` (RET never chains!)
    (* keep, maxfan = 16 *) wire use_raw_gpr = (ex_state == EX_IDLE) || (ex_state == EX_MSROM_LAT) || (ex_state == EX_MSROM_ADDR);
    // Stage-M resolves macro loads before E (registered into e_m_ld_hit_r / mem_val_r -> 0 M10K on Stage-E/W!):
    wire e_ld_hit_gate     = 1'b1;
    wire e_ld_hit_gate_b   = 1'b1;
    wire e_ld_hit_gate_gpr = 1'b1;
    wire w0_hit_ok_c       = 1'b1;
    wire e_run_ld_hit_c    = !e_from_m_r && e_leg_probed_r && !e_seg_fault_r && e_rd_tlb_ok_r && !e_is_vga_r && e_ld_pr_ok_r && e_vipt_hit_eff;

    // Predecoded pure-FF esp_mode / is_ret_imm + ONE shared 32b gm[4] add/sub chain (kills ex_uop.op -> ex_gb_pref_r -0.488ns!)
    logic [31:0] fast_ptr_esp_raw, fast_ptr_esi, fast_ptr_edi;
    wire [31:0] fast_ptr_esp_k = fast_ptr_esp_raw;
    wire [31:0]  fast_ptr_esp             = fast_ptr_esp_k;
    // synthesis translate_off
    wire  [31:0] ss_base_plus_sp_w = segs[ZSEG_SS].base + gm[4];
    // synthesis translate_on
    logic signed [5:0] e_sp_delta_w;
    // Pure m_valid_r (not m_live_w) severs ex_flush_pipe_r from Add54 -> Add22 -> m_r.mem_lin (-2.5ns S4 #2!)
    wire  signed [5:0] m_sp_delta_w = (!use_ms_cand_r && m_valid_r) ? m_r.sp_delta : 6'sd0;
    // Pre-registered ex_si_delta_r / ex_di_delta_r sever EFLAGS[DF] / ex_dec_r.bytes / rep_dw2_r from A2 m_r.mem_lin (-2.0ns!)
    wire [3:0]  fp_str_bytes_w = (use_ms_cand_r && rep_dw2_r) ? 4'd4 : cur_bytes;
    (* keep *) wire [4:0] st_d_esi_c = EFLAGS[EFL_BIT_DF] ? (5'd0 - {1'b0, fp_str_bytes_w}) : {1'b0, fp_str_bytes_w};
    (* keep *) wire [4:0] st_d_edi_c = EFLAGS[EFL_BIT_DF] ? (5'd0 - {1'b0, fp_str_bytes_w}) : {1'b0, fp_str_bytes_w};
    always_comb begin
        logic  [4:0] sp_step5_c;
        logic [31:0] esp_base_c, sp_step_c, sp_retimm_c, sp_csa_s, sp_csa_c, sp_n;
        fast_ptr_esi  = ex_mar.asz32 ? (gm[6] + {{27{ex_si_delta_r[4]}}, ex_si_delta_r})
                                     : {gm[6][31:16], gm[6][15:0] + {{11{ex_si_delta_r[4]}}, ex_si_delta_r}};
        fast_ptr_edi  = ex_mar.asz32 ? (gm[7] + {{27{ex_di_delta_r[4]}}, ex_di_delta_r})
                                     : {gm[7][31:16], gm[7][15:0] + {{11{ex_di_delta_r[4]}}, ex_di_delta_r}};
        e_sp_delta_w  = ex_sp_delta_r;

        // Pure-FF pre-sum of sp_step5 + retimm (deletes 3:2 CSA off w0_val_r -> gm[4] -> Add26 -> ex_gb_pref_r -1.386ns & -40 ALMs!)
        esp_base_c  = (ex_dec_r.esp_mode == 2'd3) ? (cur_stack32 ? gm[5] : {16'd0, gm[5][15:0]}) : gm[4];
        sp_step5_c  = ex_dec_r.sp_step5;
        sp_step_c   = {{27{sp_step5_c[4]}}, sp_step5_c};
        sp_retimm_c = ((ex_dec_r.esp_mode == 2'd2) && ex_dec_r.is_ret_imm) ? {16'd0, ex_mar.imm[15:0]} : 32'd0;
        sp_csa_s    = sp_step_c + sp_retimm_c;
        sp_csa_c    = 32'd0;
        sp_n        = esp_base_c + sp_csa_s;
        fast_ptr_esp_raw = (use_raw_gpr || (ex_dec_r.esp_mode == 2'd0))
                         ? gm[4]
                         : (cur_stack32 ? sp_n : {gm[4][31:16], sp_n[15:0]});
    end

    // AAM & AAD result/flags helper (serial 8-cycle shift-add for AAD deletes Mult0 DSP!)
    logic [31:0] aam_res_c;
    logic [31:0] aam_efl_c;
    always_comb begin
        logic [8:0] aad_add9;
        logic [7:0] aad_r8;
        logic [4:0] aad_nib5;
        logic       aad_of8;
        aad_add9 = {1'b0, gm[0][7:0]} + {1'b0, aam_rem};
        aad_r8   = aad_add9[7:0];
        aad_nib5 = {1'b0, gm[0][3:0]} + {1'b0, aam_rem[3:0]};
        aad_of8  = (~(gm[0][7] ^ aam_rem[7])) & (gm[0][7] ^ aad_r8[7]);
        aam_res_c = aam_is_aad_r ? {24'd0, aad_r8} : {16'd0, aam_quo, aam_rem};
        aam_efl_c = eflags_arch & ~32'h0000_08D5;
        if (aam_is_aad_r) begin
            if (aad_r8[7])      aam_efl_c[EFL_BIT_SF] = 1'b1;
            if (aad_r8 == 8'd0) aam_efl_c[EFL_BIT_ZF] = 1'b1;
            if (~(^aad_r8))     aam_efl_c[EFL_BIT_PF] = 1'b1;
            if (aad_add9[8])    aam_efl_c[EFL_BIT_CF] = 1'b1;
            if (aad_nib5[4])    aam_efl_c[EFL_BIT_AF] = 1'b1;
            if (aad_of8)        aam_efl_c[EFL_BIT_OF] = 1'b1;
        end else begin
            if (aam_rem[7])      aam_efl_c[EFL_BIT_SF] = 1'b1;
            if (aam_rem == 8'd0) aam_efl_c[EFL_BIT_ZF] = 1'b1;
            if (~(^aam_rem))     aam_efl_c[EFL_BIT_PF] = 1'b1;
        end
    end

    logic        ret_fire_nost_c;
    // Split EX_X87_WAIT out BEFORE (* keep *) ret_fire_nox87_k -> 100% severs x87 st_v_r/ctl_settled_r/sub4_r from ret_fire_gpr_k -> gpr[*]/ecx_*_r!
    wire         ret_fire_x87_w     = !e_squash_w && (ex_state == EX_X87_WAIT) &&
                                      x87_done_ok && !(cur_is_store_mem && !x87_sup_mem_wr);
    wire         ret_fire_st_flat_w = e_pre_st_req_w && !e_st_split_r &&
                                      ((ex_state == EX_SEC_WR) || !(ex_has_sec_wr_r || cur_is_x87_st64));
    wire         split_st_go_w      = !e_squash_w && e_st_split_r && e_pre_st_commit_now;
    wire         ret_fire_wbinvd_w  = !e_squash_w && (ex_state == EX_WBINVD_DRN) && dcache_drained_q;
    (* keep *) wire ret_fire_nox87_k = ret_fire_nost_c;
    (* keep *) wire ret_fire_st_k   = ret_fire_st_flat_w && e_pre_st_hit_w;
    (* keep, maxfan = 32 *) wire ret_fire_nold_k  = ret_fire_nox87_k || ret_fire_x87_w || ret_fire_wbinvd_w || ret_fire_st_k;
    (* keep, maxfan = 32 *) wire ret_fire_gpr_k   = ret_fire_nox87_k || ret_fire_st_k;
    (* keep, maxfan = 32 *) wire ret_fire_state_k = ret_fire_nox87_k || ret_fire_x87_w || ret_fire_wbinvd_w || ret_fire_st_k;
    wire                         ret_fire_mem_k   = ret_fire_nold_k;
    wire         ret_fire_nold_c = ret_fire_nold_k;
    wire         ret_fire = ret_fire_nold_k && e_ld_hit_gate;
    logic        ret_upd_szp;
    logic [31:0] ret_res;
    logic        ret_sup_wb;
    logic [31:0] ret_efl;
    logic        ret_br_res;
    logic        ret_br_tk;
    logic [31:0] ret_br_tgt;
    logic        ret_br_ind;
    logic        ret_sec_push;
    logic        ret_sec_edi;
    logic        ret_force_fl;
    logic        ret_hlt_next;
    // Pure-FF ret_cmpxchg_eax (pri_cmpxchg_eax_r cleared on retire/fault/squash -> deletes Selector224 -> WideOr35 off S02 #1 -0.147ns!)
    wire         ret_cmpxchg_eax = pri_cmpxchg_eax_r;

    always_comb begin
        ret_fire_nost_c = 1'b0;
        ret_upd_szp     = 1'b0;
        ret_res           = core_fast_res_c;
        ret_sup_wb        = core_sup_wb_c;
        ret_efl           = core_fast_efl_c;
        ret_br_res        = fast_br_res_c;
        ret_br_tk         = fast_br_tk_c;
        ret_br_tgt        = fast_br_tgt_c;
        ret_br_ind        = fast_br_ind_c;
        ret_sec_push      = 1'b0;
        ret_sec_edi       = 1'b0;
        ret_force_fl      = fast_force_fl_c;
        ret_hlt_next      = halted;

        case (ex_state)
            EX_RUN: begin
                if (x87_fast_reg_fire || x87_fast_m32_fire) begin
                    ret_fire_nost_c = 1'b1;
                    ret_sup_wb   = 1'b1;
                    ret_efl      = eflags_arch;
                    ret_br_res   = 1'b0;
                    ret_br_tk    = 1'b0;
                    ret_br_tgt   = 32'd0;
                    ret_br_ind   = 1'b0;
                    ret_force_fl = 1'b0;
                    ret_hlt_next = halted;
                end else if (x87_fast_fnstsw_fire) begin
                    ret_fire_nost_c = 1'b1;
                    ret_sup_wb   = 1'b0;
                    ret_res      = {16'd0, ex_x87_sw_r};
                    ret_efl      = eflags_arch;
                    ret_br_res   = 1'b0;
                    ret_br_tk    = 1'b0;
                    ret_br_tgt   = 32'd0;
                    ret_br_ind   = 1'b0;
                    ret_force_fl = 1'b0;
                    ret_hlt_next = halted;
                end else if (cur_is_fast_shift) begin
                    ret_fire_nost_c = 1'b1;
                    ret_sup_wb   = 1'b0;
                    ret_efl      = fast_sh_efl_c;
                    ret_upd_szp  = fast_sh_upd_szp_c;
                    ret_br_res   = 1'b0;
                    ret_br_tk    = 1'b0;
                    ret_br_tgt   = 32'd0;
                    ret_br_ind   = 1'b0;
                    ret_force_fl = 1'b0;
                    ret_hlt_next = halted;
                end else if (cur_is_pure_load && e_m_ld_hit_r) begin
                    ret_fire_nost_c = 1'b1;
                    ret_res      = mem_val_r;
                    ret_sup_wb   = 1'b0;
                    ret_efl      = eflags_arch;
                    ret_br_res   = 1'b0;
                    ret_br_tk    = 1'b0;
                    ret_br_tgt   = 32'd0;
                    ret_br_ind   = 1'b0;
                    ret_force_fl = 1'b0;
                    ret_hlt_next = halted;
                end else if (!x87_need_pre) begin
                    if (e_probe_w_fast_ok_w) begin
                        ret_fire_nost_c = 1'b1;
                        ret_sup_wb      = 1'b1;
                        ret_efl         = eflags_arch;
                    end else if (!ex_run_needs_ld_w && !cur_is_probe_w && !cur_is_io_mem &&
                        !cur_is_multi_ex && !cur_is_latch_wb && !fast_gp_fault_c) begin
                        if (cur_is_store_mem) begin
                            if (e_vipt_ok && !e_seg_fault_r && !ex_has_sec_wr_r) begin
                                ret_upd_szp   = core_upd_szp_c;
                            end
                        end else if (!ex_has_sec_wr_r) begin
                            ret_fire_nost_c = 1'b1;
                            ret_upd_szp     = core_upd_szp_c;
                        end
                    end
                end
            end

            EX_AUTH_RD: begin
                ret_res      = mmu_auth_rdata64[31:0];
                ret_sup_wb   = 1'b0;
                ret_efl      = eflags_arch;
                ret_br_res   = 1'b0;
                ret_br_tk    = 1'b0;
                ret_br_tgt   = 32'd0;
                ret_br_ind   = 1'b0;
                ret_force_fl = 1'b0;
                ret_hlt_next = halted;
                if (mmu_auth_done && !mmu_auth_fault && cur_is_pure_load && (ex_load_fmt_r == 3'd0) && ex_uop.uop_end)
                    ret_fire_nost_c = 1'b1;
            end

            EX_EXEC_CORE: begin
                if (x87_fast_m32_fire) begin
                    ret_fire_nost_c = 1'b1;
                    ret_sup_wb   = 1'b1;
                    ret_efl      = eflags_arch;
                    ret_br_res   = 1'b0;
                    ret_br_tk    = 1'b0;
                    ret_br_tgt   = 32'd0;
                    ret_br_ind   = 1'b0;
                    ret_force_fl = 1'b0;
                    ret_hlt_next = halted;
                end else if (cur_is_pure_load) begin
                    ret_fire_nost_c = 1'b1;
                    ret_sup_wb   = 1'b0;
                    ret_efl      = eflags_arch;
                    ret_br_res   = 1'b0;
                    ret_br_tk    = 1'b0;
                    ret_br_tgt   = 32'd0;
                    ret_br_ind   = 1'b0;
                    ret_force_fl = 1'b0;
                    ret_hlt_next = halted;
                end else if (!cur_is_multi_ex && !cur_is_latch_wb && !fast_gp_fault_c) begin
                    if (cur_is_store_mem) begin
                        if (e_vipt_ok && !e_seg_fault_r && !ex_has_sec_wr_r) begin
                            ret_upd_szp   = core_upd_szp_c;
                        end
                    end else if (!ex_has_sec_wr_r) begin
                        ret_fire_nost_c = 1'b1;
                        ret_upd_szp     = core_upd_szp_c;
                    end
                end
            end

            EX_AAM_DIV: begin
                ret_res      = aam_res_c;
                ret_sup_wb   = 1'b0;
                ret_efl      = aam_efl_c;
                ret_br_res   = 1'b0;
                ret_br_tk    = 1'b0;
                ret_br_tgt   = 32'd0;
                ret_br_ind   = 1'b0;
                ret_force_fl = 1'b0;
                ret_hlt_next = halted;
                if (aam_cnt == 4'd0) ret_fire_nost_c = 1'b1;
            end

            EX_SIDE_WAIT: begin
                ret_res      = eu2_res;
                ret_sup_wb   = (ex_uop.op == OP_BSF || ex_uop.op == OP_BSR) && eu2_eflags_out[EFL_BIT_ZF];
                // eu2_inst latches eflags_in on start and preserves efl_r whenever !eu2_eflags_we (kills eu2_inst|eflags_we_r -> EFLAGS -0.179ns S04!)
                ret_efl      = eu2_eflags_out;
                ret_br_res   = 1'b0;
                ret_br_tk    = 1'b0;
                ret_br_tgt   = 32'd0;
                ret_br_ind   = 1'b0;
                ret_force_fl = 1'b0;
                ret_hlt_next = halted;
                if (eu2_done && !eu2_div_fault && !cur_is_store_mem && (ex_uop.op != OP_CMPXCHG_STEP)) ret_fire_nost_c = 1'b1;
            end

            EX_X87_WAIT: begin
                ret_res      = x87_res;
                ret_sup_wb   = (ex_uop.op == OP_SYS_OP);
                ret_efl      = eflags_arch;
                ret_br_res   = 1'b0;
                ret_br_tk    = 1'b0;
                ret_br_tgt   = 32'd0;
                ret_br_ind   = 1'b0;
                ret_force_fl = 1'b0;
                ret_hlt_next = halted;
                // Retire trigger split into ret_fire_x87_w outside ret_fire_nox87_k!
            end

            EX_PRI_WR, EX_SEC_WR, EX_SEC_WAIT: begin
                ret_res         = pri_res_r;
                ret_sup_wb      = pri_sup_wb_r;
                ret_efl         = ((ex_state == EX_SEC_WR) || ((ex_state == EX_SEC_WAIT) && ex_sec_is_second_r))
                                ? eflags_arch : pri_efl_eff;
                ret_br_res      = pri_br_res_r;
                ret_br_tk       = pri_br_taken_r;
                ret_br_tgt      = pri_br_tgt_r;
                ret_br_ind      = pri_br_ind_r;
                ret_force_fl    = pri_force_flush_r;
                ret_hlt_next    = pri_halted_next_r;
                if (ex_state == EX_PRI_WR) begin
                    if (!pri_abs_chk_r && !pri_fault_r && !ex_has_sec_wr_r) begin
                        if (!cur_is_store_mem)
                            ret_fire_nost_c = 1'b1;
                    end
                end else if (ex_state == EX_SEC_WR) begin
                    ret_sec_push = (ex_uop.sec_op == SEC_PUSH);
                    ret_sec_edi  = sec_is_st_edi_w;
                end else begin
                    ret_sec_push = (ex_sec_is_second_r && ex_uop.sec_op == SEC_PUSH);
                    ret_sec_edi  = (ex_sec_is_second_r && sec_is_st_edi_w);
                    if (mmu_auth_done && !mmu_auth_fault &&
                        !(!ex_sec_is_second_r && ex_has_sec_wr_r)) begin
                        ret_fire_nost_c = 1'b1;
                    end
                end
            end

            EX_PM_WAIT: begin
                ret_res      = pm_res;
                ret_sup_wb   = pm_sup_wb;
                ret_efl      = pm_wb_efl_we ? pm_wb_efl : eflags_arch;
                ret_br_res   = pm_branched;
                ret_br_tk    = pm_branched;
                ret_br_tgt   = pm_wb_eip_we ? pm_wb_eip : EIP;
                ret_br_ind   = 1'b1;
                ret_force_fl = pm_branched;
                ret_hlt_next = pm_halted_set ? 1'b1 : halted;
                if (pm_done && !(pm_wait_mode_r != 2'd0 || pm_faulted) && !cur_is_store_mem) begin
                    ret_fire_nost_c = 1'b1;
                end
            end

            EX_WBINVD_DRN: begin
                ret_res      = 32'd0;
                ret_sup_wb   = 1'b1;
                ret_efl      = eflags_arch;
                ret_br_res   = 1'b0;
                ret_br_tk    = 1'b0;
                ret_br_tgt   = 32'd0;
                ret_br_ind   = 1'b0;
                ret_force_fl = 1'b1;
                ret_hlt_next = halted;
            end

            default: ;
        endcase
        if (e_squash_w) begin
            ret_fire_nost_c = 1'b0;
        end
    end

    // Fast, Timing-Decoupled FLOW_JCC Evaluator:
    // FLOW_JCC exists exclusively in MSROM (entered via EX_MSROM_ADDR->EX_MSROM_LAT where w0_m_r is 0, and no MSROM ECX write precedes ucond_is_ecx),
    // so architectural gpr[1] flags are 100% exact here and sever w0_val_r[31:0] completely from ms_can_stream -> ex_state (-0.848ns S05 #2..#20!)
    wire        jcc_dec_ecx      = ex_dec_r.jcc_dec_ecx_base || (ex_dec_r.sec_is_st_edi && rep_active);
    wire        jcc_gpr1_16_z_w  = gpr1_lo8_z_w && gpr1_b1_z_w;
    wire        jcc_gpr1_16_1_w  = gpr1_lo8_1_w && gpr1_b1_z_w;
    wire        jcc_gpr1_16_2_w  = gpr1_lo8_2_w && gpr1_b1_z_w;
    (* keep *) wire jcc_ecx_hi_ok_k = !ex_mar.asz32 || gpr1_hi16_z_w;
    wire        jcc_ecx_zero = (jcc_dec_ecx ? (rep_dw2_r ? jcc_gpr1_16_2_w : jcc_gpr1_16_1_w) : jcc_gpr1_16_z_w) && jcc_ecx_hi_ok_k;
    wire        jcc_t0_is0_w = (t[0] == 32'd0);
    wire        jcc_t0_is1_w = (t[0] == 32'd1);
    wire        jcc_t0_sub_w = (ex_uop.op == OP_SUB) && (ex_uop.dst == REG_T0);
    wire        jcc_t0_zero  = (ex_state == EX_X87_WAIT) ? (x87_t0_we ? (x87_t0_out == 32'd0) : jcc_t0_is0_w) :
                               jcc_t0_sub_w              ? jcc_t0_is1_w : jcc_t0_is0_w;
    wire        jcc_t0_neg   = (ex_state == EX_X87_WAIT) ? (x87_t0_we ? x87_t0_out[31] : t[0][31]) :
                               jcc_t0_sub_w              ? (t[0][31] ? (t[0][30:0] != 31'd0) : jcc_t0_is0_w) : t[0][31];
    wire        jcc_t0_bit0  = (ex_state == EX_X87_WAIT) ? (x87_t0_we ? x87_t0_out[0] : t[0][0]) :
                               jcc_t0_sub_w              ? ~t[0][0] : t[0][0];
    wire [31:0] jcc_efl      = (ex_state == EX_PM_WAIT) ? (pm_wb_efl_we ? pm_wb_efl : eflags_arch) :
                               ((ex_state == EX_PRI_WR) || ((ex_state == EX_SEC_WAIT) && !ex_sec_is_second_r)) ? pri_efl_eff :
                               ((ex_state == EX_EXEC_CORE) && (ex_uop.op == OP_CMP) && (ex_uop.flag_ctl != FLG_NONE)) ? {eflags_arch[31:7], cmp_eq_live_w, eflags_arch[5:0]} :
                               eflags_arch;
    // Non-ECX MSROM FLOW_JCC never modifies flags in EX_PRI_WR/EX_SEC_WAIT (proven across all ucode.hex rows) ->
    // severs pri_res_r -> pri_efl_eff -> Mux487 -> Mux488 -> cur_uip (-0.604ns S02 #2!)
    wire [31:0] ucond_efl_w  = ((ex_state == EX_PM_WAIT) && pm_wb_efl_we) ? pm_wb_efl : eflags_arch;
    wire        jcc_palt     = (ex_state == EX_PM_WAIT && pm_wb_prot_we) ? pm_wb_palt  : prot_alt;
    wire        jcc_palt2    = (ex_state == EX_PM_WAIT && pm_wb_prot_we) ? pm_wb_palt2 : prot_alt2;
    wire        jcc_irq_ev   = (!single_step && ((intr && jcc_efl[EFL_BIT_IF]) || (nmi_pend_now && !nmi_blocked))) ||
                               dbg_data_trap_hit;
    // Pure-FF live ZF for REPZ/REPNZ SCAS/CMPS OP_CMP in EX_EXEC_CORE (ex_uop.src_a is pruned to 0; ex_sa_gpr_r=1 for SCAS EAX, 0 for CMPS T0!)
    wire [31:0] cmp_live_a_w       = ex_sa_gpr_r ? gpr[0] : t[0];
    wire        cmp_eq_live_w      = (ex_sz_r == 2'd0) ? (cmp_live_a_w[7:0]  == mem_val_r[7:0])  :
                                     (ex_sz_r == 2'd1) ? (cmp_live_a_w[15:0] == mem_val_r[15:0]) :
                                                         (cmp_live_a_w       == mem_val_r);
    wire        rep_zf_live_w      = ((ex_state == EX_EXEC_CORE) && (ex_uop.op == OP_CMP)) ? cmp_eq_live_w :
                                     jcc_efl[EFL_BIT_ZF];
    wire        rep_zf_stop_w      = (ex_mar.rep_pfx == 2'd2) ? rep_zf_live_w : !rep_zf_live_w;
    wire        rep_zf_stop_fast_w = rep_zf_stop_w;
    wire        fast_ucond_ecx_taken = (ex_dec_r.ucond_ecx_mode == 3'd0) ? jcc_ecx_zero :
                                       (ex_dec_r.ucond_ecx_mode == 3'd1) ? !jcc_ecx_zero :
                                       (ex_dec_r.ucond_ecx_mode == 3'd2) ? (!jcc_ecx_zero && !jcc_irq_ev) :
                                       (ex_dec_r.ucond_ecx_mode == 3'd4) ? (!jcc_ecx_zero && !jcc_irq_ev && !rep_zf_stop_w) :
                                                                           (jcc_ecx_zero || rep_zf_stop_w);
    wire        ret_jcc_taken = ex_dec_r.ucond_is_ecx
                              ? fast_ucond_ecx_taken
                              : eval_ucond_fn(ex_uop.ucond, ucond_efl_w, pe, pe && ucond_efl_w[EFL_BIT_VM], cpl,
                                              ex_mar, segs[ZSEG_SS].flags[7], 1'b0,
                                              jcc_t0_zero, jcc_t0_neg, jcc_t0_bit0,
                                              jcc_palt, jcc_palt2, jcc_irq_ev);

    // Non-memory core retire strobe (includes EX_PRI_WR for latched OP_SYS_OP / FCTL_STI; decoupled from VIPT/fast_gp!)
    wire ret_fire_nomem =
        ((ex_state == EX_RUN && !x87_need_pre && e_probe_w_fast_ok_w) ||
         (((ex_state == EX_RUN && !x87_need_pre && !ex_run_needs_ld_w &&
            !cur_is_probe_w && !cur_is_io_mem && !cur_is_store_mem) ||
           (ex_state == EX_EXEC_CORE && !cur_is_store_mem)) &&
          !cur_is_multi_ex && !cur_is_latch_wb && !fast_gp_fault_c) ||
         ((ex_state == EX_PRI_WR) && !pri_abs_chk_r && !pri_fault_r && !cur_is_store_mem)) &&
        !ex_has_sec_wr_r;

    // Pure-FF ret_fire_no_ld_c (ZERO ex_vipt_hit -> severs l1_cache from pwh1_next_c, gpr[0..3,5], ex_state, use_ms_cand_r!)
    wire ret_fire_no_ld_c = ret_fire_nold_k;

    // Unified Stage-E writeback mux (100% L1D-M10K-free: pure loads read pure-FF mem_val_r!)
    wire        core_use_alu_c  = ex_dec_r.fast_use_alu;
    wire [31:0] core_cold_c     = core_fast_non_alu_c;
    wire        lw0_in_core_c   = ((ex_state == EX_RUN) && !x87_fast_fnstsw_fire) || (ex_state == EX_EXEC_CORE);
    wire        lw0_sel_sh_c    = (ex_state == EX_RUN) && cur_is_fast_shift;
    wire        lw0_sel_alu_c   = lw0_in_core_c && core_use_alu_c;
    // Pre-mux ALL early non-MOV cold writeback sources in parallel with late cur_mov_val_c
    // (cuts 2-3 LUTs off Stage 8.26 S04 #1 cur_src_a[11] -> lw0_cold_c -> w0_val_r[11] -0.333ns!)
    wire        lw0_sel_mov_c = lw0_in_core_c && !core_use_alu_c &&
                                (ex_dec_r.fast_nonalu_sel == 2'd1) &&
                                !((ex_state == EX_RUN) && ex_x87_fnstsw_ok_r);
    // Stage-E 3-input CSA LEA executor (uses existing ga_byp_w/gb_byp_w + disp in cur_mem_off -> 0 A1 AGI, 0 A1 bypasses!)
    wire [31:0] lea_a_w     = ex_dec_r.lea_bs_en ? ga_byp_w : 32'd0;
    wire [31:0] lea_b_w     = ex_dec_r.lea_ix_en ? (gb_byp_w << ex_dec_r.lea_scale) : 32'd0;
    wire [31:0] lea_c_w     = cur_mem_off;
    wire [31:0] lea_s_w     = lea_a_w ^ lea_b_w ^ lea_c_w;
    wire [31:0] lea_y_w     = ((lea_a_w & lea_b_w) | ((lea_a_w | lea_b_w) & lea_c_w)) << 1;
    wire [31:0] lea_sum_w   = lea_s_w + lea_y_w;
    wire [31:0] lea_e_res_c = ex_mar.asz32 ? lea_sum_w : {16'd0, lea_sum_w[15:0]};

    // Balanced 2-half lw0_cold_early_c; LEA bypasses lw0_cold_early_k/lw0_cold_c/lw0_nonsh_w directly into lw0_next_c!
    wire [31:0] lw0_run_nonalu_w = ((ex_state == EX_RUN) && ex_x87_fnstsw_ok_r) ? {16'd0, ex_x87_sw_r} :
                                   (ex_dec_r.fast_nonalu_sel == 2'd0)           ? fmt_mem_val_c :
                                   (ex_dec_r.fast_nonalu_sel == 2'd2)           ? cur_mem_off :
                                                                                  {31'd0, ex_mar_cc_true};
    logic [31:0] lw0_wait_res_w;
    always_comb begin
        case (ex_state)
            EX_AUTH_RD:   lw0_wait_res_w = mmu_auth_rdata64[31:0];
            EX_AAM_DIV:   lw0_wait_res_w = aam_res_c;
            EX_SIDE_WAIT: lw0_wait_res_w = eu2_res;
            EX_X87_WAIT:  lw0_wait_res_w = x87_res;
            EX_PM_WAIT:   lw0_wait_res_w = pm_wb_gpr_we ? pm_wb_gpr_val : pm_res;
            default:      lw0_wait_res_w = pri_res_r;
        endcase
    end
    (* keep *) wire [31:0] lw0_cold_early_k = ((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE)) ? lw0_run_nonalu_w : lw0_wait_res_w;
    wire [31:0] lw0_cold_c = lw0_sel_mov_c ? cur_mov_val_c : lw0_cold_early_k;
    wire        lw0_cold_hi8_sel = ex_dst_hi8_r && !((ex_state == EX_PM_WAIT) && pm_wb_gpr_we);
    wire [7:0]  lw0_cold_early_hi8 = lw0_cold_hi8_sel ? lw0_cold_early_k[7:0] : lw0_cold_early_k[15:8];
    wire [7:0]  lw0_mov_hi8        = ex_dst_hi8_r     ? cur_src_a[7:0]        : ((ex_sz_r == 2'd0) ? 8'd0 : cur_src_a[15:8]);
    wire [7:0]  lw0_cold_hi8       = lw0_sel_mov_c    ? lw0_mov_hi8           : lw0_cold_early_hi8;
    wire [7:0]  lw0_alu_hi8   = ex_dst_hi8_r     ? alu_res_c[7:0]      : alu_res_c[15:8];
    // Direct 1-LUT fast_sh_res_raw_c merge at w0_val_r (bypasses cnt_zero mux -> kills -1.077ns w0_val_r->w0_val_r!)
    wire [31:0] lw0_nonsh_w   = lw0_sel_sh_c  ? ga_byp_w :
                                lw0_sel_alu_c ? {alu_res_c[31:16],  lw0_alu_hi8,  alu_res_c[7:0]} :
                                                {lw0_cold_c[31:16], lw0_cold_hi8, lw0_cold_c[7:0]};
    wire        lw0_sel_lea_c = (ex_state == EX_RUN) && ex_is_lea_r;
    wire [31:0] lw0_next_c    = (lw0_sel_sh_c && !fsh_cnt_zero_c) ? fast_sh_res_raw_c :
                                lw0_sel_lea_c                     ? lea_e_res_c       :
                                                                    lw0_nonsh_w;
    // Dedicated barrel-shifter-free AND L1D-M10K-free writeback mux for t[0]
    // (cand_is_pure_load only targets architectural GPRs -> severs l1_cache M10K -2.386ns skew from all 240 t/tmpa/desc FFs!)
    // Parallel 1-bit sign, 1-LUT nibble zero & parity directly from fast_sh_res_raw_c (sh34[32:1], bypasses cnt_zero mux!)
    wire        fres_pri_sf_c = (ex_sz_r == 2'd0) ? pri_res_r[7]         : ((ex_sz_r == 2'd1) ? pri_res_r[15]         : pri_res_r[31]);
    wire        fres_sh_sf_c  = (ex_sz_r == 2'd0) ? fast_sh_res_raw_c[7] : ((ex_sz_r == 2'd1) ? fast_sh_res_raw_c[15] : fast_sh_res_raw_c[31]);
    wire        fres_alu_sf_c = (ex_sz_r == 2'd0) ? alu_res_c[7]         : ((ex_sz_r == 2'd1) ? alu_res_c[15]         : alu_res_c[31]);
    wire        fres_sf_next_c = (ex_state == EX_PRI_WR) ? fres_pri_sf_c :
                                 (lw0_sel_sh_c ? fres_sh_sf_c : fres_alu_sf_c);
    wire        fres_use_alu_c  = (ex_state != EX_PRI_WR) && !lw0_sel_sh_c;
    (* keep *) wire        fres_sh_en0_k = lw0_sel_sh_c;
    (* keep *) wire        fres_sh_en1_k = lw0_sel_sh_c && (ex_sz_r != 2'd0);
    (* keep *) wire        fres_sh_en2_k = lw0_sel_sh_c && ex_sz_r[1];
    (* keep *) wire [3:0]  fres_nonsh_zlo_k = {
        !ex_sz_r[1]       || ((ex_state == EX_PRI_WR) ? (pri_res_r[27:24] == 4'd0) : (alu_res_c[27:24] == 4'd0)),
        !ex_sz_r[1]       || ((ex_state == EX_PRI_WR) ? (pri_res_r[19:16] == 4'd0) : (alu_res_c[19:16] == 4'd0)),
        (ex_sz_r == 2'd0) || ((ex_state == EX_PRI_WR) ? (pri_res_r[11:8]  == 4'd0) : (alu_res_c[11:8]  == 4'd0)),
                             ((ex_state == EX_PRI_WR) ? (pri_res_r[3:0]   == 4'd0) : (alu_res_c[3:0]   == 4'd0))
    };
    (* keep *) wire [3:0]  fres_nonsh_zhi_k = {
        !ex_sz_r[1]       || ((ex_state == EX_PRI_WR) ? (pri_res_r[31:28] == 4'd0) : (alu_res_c[31:28] == 4'd0)),
        !ex_sz_r[1]       || ((ex_state == EX_PRI_WR) ? (pri_res_r[23:20] == 4'd0) : (alu_res_c[23:20] == 4'd0)),
        (ex_sz_r == 2'd0) || ((ex_state == EX_PRI_WR) ? (pri_res_r[15:12] == 4'd0) : (alu_res_c[15:12] == 4'd0)),
                             ((ex_state == EX_PRI_WR) ? (pri_res_r[7:4]   == 4'd0) : (alu_res_c[7:4]   == 4'd0))
    };
    // Direct 1-LUT nibble parity into fres_pf_r (cuts comb~126->comb~127->fres_pf_next_c -> -1 LUT off S2 #1!)
    (* keep *) wire fres_pri_pf_k = ~(^pri_res_r[7:0]);
    (* keep *) wire fres_alu_pf_k = ~(^alu_res_c[7:0]);
    (* keep *) wire fsh_p_lo_w    = ^fast_sh_res_raw_c[3:0];
    (* keep *) wire fsh_p_hi_w    = ^fast_sh_res_raw_c[7:4];
    wire            fres_pf_next_c = fres_use_alu_c ? fres_alu_pf_k :
                                     ((ex_state == EX_PRI_WR) ? fres_pri_pf_k : ~(fsh_p_lo_w ^ fsh_p_hi_w));
    wire [31:0] lw0_t0_c = lw0_sel_alu_c ? alu_res_c : lw0_cold_c;
    // synthesis translate_off
    wire [31:0] fres_next_c = (ex_state == EX_PRI_WR) ? pri_res_r :
                              (lw0_sel_sh_c ? fast_sh_res_c : alu_res_c);
    // synthesis translate_on

    logic [31:0] lw1_next_c;
    logic [23:0] pwh0_next_c, pwh1_next_c;
    logic        w0_v_next_c;
    logic  [2:0] w0_idx_next_c;
    logic  [2:0] w0_lanes_next_c;
    logic        pm_gpr_mod  [0:7];
    logic [31:0] pm_gpr_val_c[0:7];
    logic        ptr_mod     [0:7];
    logic [31:0] ptr_val_c   [0:7];
    logic [31:0] ret_efl_final, ret_final_eip;
    logic [10:0] ret_next_uip, ret_next_call_uip;
    logic        ret_need_fl, ret_take_tf, ret_take_db;

    always_comb begin
        logic        cs32, mispred, is_b8, is_b16, pm_ovr, ret_tgt_eq_pred_c;
        logic [31:0] sec_wb_val, seq_eip;
        logic [23:0] pwh0_cand, pwh1_raw, pwh1_cand;
        logic [10:0] uip_plus1_c, uip_non_jcc_c, uip_jcc_nt_c;

        for (int i = 0; i < 8; i++) begin
            pm_gpr_mod[i]   = 1'b0;
            pm_gpr_val_c[i] = gm[i];
            ptr_mod[i]      = 1'b0;
            ptr_val_c[i]    = gm[i];
        end

        if (ex_state == EX_PM_WAIT && pm_wb_rollback_ptrs) begin
            pm_gpr_val_c[4] = esp0;
            pm_gpr_mod[4]   = 1'b1;
            if (!rep_active) begin
                pm_gpr_val_c[6] = esi0; pm_gpr_mod[6] = 1'b1;
                pm_gpr_val_c[7] = edi0; pm_gpr_mod[7] = 1'b1;
                pm_gpr_val_c[1] = ecx0; pm_gpr_mod[1] = 1'b1;
            end else if (rep_esi_dirty_r) begin
                pm_gpr_val_c[6] = esi0; pm_gpr_mod[6] = 1'b1;
            end
        end

        is_b8  = (ex_wb_sz_r == 2'd0);
        is_b16 = (ex_wb_sz_r == 2'd1);
        // Pure-FF pre-decoded secondary writeback (ex_sec_pwh1_r + 1-LUT EAX/EDX ORs):
        // Deletes 7-LUT decode_reg_dst_fn(sec_wb_rc) cascade off ex_uop.op -> gpr (-4.5ns, kills 157 paths / -136ns TNS!)
        begin
            logic sec_mul_edx_v;
            sec_mul_edx_v = (ex_state == EX_SIDE_WAIT) && eu2_done && !eu2_div_fault && eu2_t0_we && ex_dec_r.is_mul_edx;
            sec_wb_val    = ret_cmpxchg_eax ? pri_res_r : (sec_mul_edx_v ? eu2_t0_out : mem_val_r);
            lw1_next_c    = is_b8 ? {16'd0, sec_wb_val[7:0], sec_wb_val[7:0]} : sec_wb_val;

            pm_ovr    = (ex_state == EX_PM_WAIT) && (pm_wb_rollback_ptrs || pm_wb_gpr_we);
            pwh0_cand = 24'd0;
            pwh1_raw  = 24'd0;
            if (!pm_ovr) begin
                if (((ex_state == EX_PRI_WR) && (ex_uop.op == OP_LOOP) && (ex_uop.imm15[1:0] != LOOP_JCXZ[1:0])) ||
                    ex_uop.sec_op == SEC_DEC_ECX || (ex_uop.sec_op == SEC_ST_EDI && rep_active)) begin
                    ptr_val_c[1] = ecx_dec_asz_w;
                    ptr_mod[1]   = 1'b1;
                end
                if (ret_sec_push || ex_uop.mem_op == MEM_PUSH ||
                    ex_uop.mem_op == MEM_POP || ex_uop.op == OP_LEAVE) begin
                    ptr_val_c[4] = fast_ptr_esp;
                    ptr_mod[4]   = 1'b1;
                end
                if (cur_adv_esi) begin
                    ptr_val_c[6] = fast_ptr_esi;
                    ptr_mod[6]   = 1'b1;
                end
                if (cur_adv_edi || ret_sec_edi) begin
                    ptr_val_c[7] = fast_ptr_edi;
                    ptr_mod[7]   = 1'b1;
                end

                if ((ex_state == EX_RUN) && cur_is_fast_shift) begin
                    pwh0_cand = ex_dst_pwh0_r;
                end else if (!ret_sup_wb) begin
                    pwh0_cand = ex_dst_pwh0_r;
                end

                pwh1_raw = ex_sec_pwh1_r;
                if (ret_cmpxchg_eax) begin
                    pwh1_raw[2:0] = is_b8 ? 3'b001 : (is_b16 ? 3'b011 : 3'b111);
                end
                if (sec_mul_edx_v) begin
                    pwh1_raw[8:6] = is_b16 ? 3'b011 : 3'b111;
                end
            end
        end
        // Primary lw0 overrides secondary lw1 on overlapping lanes (e.g. XADD EAX, EAX -> 2*EAX wins!).
        // Secondary writes (XCHG/XADD/MUL-EDX/CMPXCHG-EAX) never occur in OP_FLAGS_CTL/OP_SYS_OP/EX_X87_WAIT,
        // so pure-FF ex_dst_pwh0_r & ret_fire_gpr_k 100% sever CR0/vm/ret_sup_wb/x87_irq_abort from all 256 gpr[] FFs (-65.7ns TNS!)
        pwh1_cand   = ret_cmpxchg_eax ? pwh1_raw : (pwh1_raw & ~ex_dst_pwh0_r);
        // synthesis translate_off
        if (reset_n && !e_squash_w && ret_fire_nold_k && (pwh1_cand !== (pwh1_raw & ~pwh0_cand)))
            $error("z486: pwh1_cand=%h != ref=%h in state=%0d op=%0d", pwh1_cand, (pwh1_raw & ~pwh0_cand), ex_state, ex_uop.op);
        // synthesis translate_on
        pwh0_next_c = ret_fire ? pwh0_cand : 24'd0;
        pwh1_next_c = ret_fire_gpr_k ? pwh1_cand : 24'd0;
        begin
            logic [2:0] w0_l_c;
            logic       w0_en_c;
            w0_en_c         = !pm_ovr && (pwh0_cand != 24'd0);
            w0_l_c          = ex_dec_r.dst_hi8 ? 3'b010 :
                              (ex_wb_sz_r == 2'd0) ? 3'b001 :
                              (ex_wb_sz_r == 2'd1) ? 3'b011 : 3'b111;
            w0_v_next_c     = ret_fire && w0_en_c;
            w0_idx_next_c   = ex_dst_idx_r;
            w0_lanes_next_c = w0_l_c;
        end

        cs32          = segs[ZSEG_CS].flags[7] && !(pe && ret_efl[EFL_BIT_VM]);
        ret_efl_final = ret_efl | EFL_FIXED;
        if (ex_uop.uop_end && (ex_mar.pfx_0f || (ex_mar.opcode != 8'hCF && ex_mar.opcode != 8'h9D))) begin
            ret_efl_final[EFL_BIT_RF] = 1'b0;
        end

        uip_plus1_c       = cur_uip + 11'd1;
        uip_non_jcc_c     = (ex_uop.flow_op == FLOW_RET) ? call_uip : ex_uop.next_uaddr;
        uip_jcc_nt_c      = uip_plus1_c;
        ret_next_call_uip = (ex_uop.flow_op == FLOW_CALL) ? uip_plus1_c : call_uip;
        ret_next_uip      = ((ex_uop.flow_op == FLOW_JCC) && !ret_jcc_taken) ? uip_plus1_c : uip_non_jcc_c;

        seq_eip       = cs32 ? cur_next_eip_raw : {16'd0, cur_next_eip_raw[15:0]};
        ret_final_eip = ret_br_tk ? ret_br_tgt : (branched_this_insn ? EIP : seq_eip);

        // Pre-registered branch-target equality for relative/PRI branches; OP_RET_NEAR uses 2-LUT balanced ret_pred_eq_w
        ret_tgt_eq_pred_c = ((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE))
                          ? (ex_dec_r.br_is_ret_near ? ret_pred_eq_w : ex_rel_pred_eq_r)
                          : pri_br_tgt_eq_r;
        mispred = ret_br_res ? ((ret_br_tk != ex_pred_taken) || (ret_br_tk && !ret_tgt_eq_pred_c))
                             : ex_pred_taken;
        // Live SMC flush is handled 100% uniformly via 1-FF smc_squash_r (severs ex_mem_lin_r -> smc_hit_all -> ex_flush_pipe_r/rsb -0.925ns!)
        ret_need_fl = mispred || ret_force_fl || ex_need_cs_flush_r || branched_this_insn;
        ret_take_tf = trap_armed && !inhibit_tf && !ret_hlt_next;
        ret_take_db = dbg_data_trap_hit && !ret_hlt_next;
    end

    // =========================================================================
    // Stage A1 (`iq_* -> a1_r`) & Stage A2 (`a1_r -> m_r / E`) Address Split
    // =========================================================================
    function automatic logic [7:0] uop_addr_gpr_mask_ms_fn(
        input z486_uop_t u,
        input z486_mar_t m,
        input logic [7:0] ea_msk_in
    );
        logic       is_ea_op, is_pop_ea, uses_addr;
        logic [7:0] msk;
        begin
            is_ea_op  = ((u.op == OP_X87_DISPATCH) && (m.mod != 2'd3)) ||
                        (u.op == OP_LEA) || (u.op == OP_EA_CALC) || (u.op == OP_BT_EA);
            is_pop_ea = (u.mem_op == MEM_POP) && (u.sec_op == SEC_ST_EDI);
            uses_addr = ((u.mem_op != MEM_NONE) && (u.mem_op != MEM_IO_RD) && (u.mem_op != MEM_IO_WR)) || is_ea_op;
            msk       = 8'd0;
            if (uses_addr) begin
                case (u.addr_mode)
                    ADDR_EA:     msk = ea_msk_in;
                    ADDR_STACK:  msk = (u.op == OP_LEAVE) ? 8'h20 : (is_pop_ea ? (8'h10 | ea_msk_in) : 8'h10);
                    ADDR_ESI:    msk = 8'h40;
                    ADDR_EDI:    msk = 8'h80;
                    ADDR_EBX_AL: msk = 8'h09;
                    default:     msk = 8'd0;
                endcase
            end
            uop_addr_gpr_mask_ms_fn = msk;
        end
    endfunction

    wire [7:0] ex_wb_non_ptr_mask = ex_wb_non_ptr_mask_r;
    wire       ex_modifies_esp    = ex_dec_r.modifies_esp;
    wire       ex_esp_no_fwd      = ex_modifies_esp && !cur_stack32;
    wire [7:0] iq_addr_gpr_mask   = skid_valid ? skid_addr_gmask : d2_addr_gmask_in;
    wire [7:0] iq_ea_gpr_mask     = skid_valid ? skid_ea_gmask   : d2_ea_gmask_in;

    // Pre-computed A1 latch-time static hazard & stack-delta summary (registered into a1_r ->
    // kills a1_r.uop.dst -> msk~6 -> msk~8 -> iq_a1_static -> a1_r.*|ena -5.6ns on S4 #3-#10 & -40 ALMs!)
    wire [1:0] a1_in_sz_w        = resolve_sz_fn(iq_mar, segs[ZSEG_SS].flags[7], iq_uop.sz_mode);
    wire [3:0] a1_in_bytes_w     = 4'd1 << a1_in_sz_w;
    logic      a1_in_dst_gpr_w, a1_in_dst_hi8_w;
    logic [2:0] a1_in_dst_idx_w;
    always_comb begin
        decode_reg_dst_fn(iq_uop.dst, (a1_in_sz_w == 2'd0), iq_mar,
                          a1_in_dst_gpr_w, a1_in_dst_idx_w, a1_in_dst_hi8_w);
    end
    function automatic logic sp_imm8_track_ok_fn(
        input z486_uop_t u,
        input z486_mar_t m,
        input logic      s32
    );
        logic signed [7:0] imm8_s;
        begin
            imm8_s = $signed(m.imm[7:0]);
            sp_imm8_track_ok_fn = s32 && m.osz32 && !m.pfx_0f && (m.opcode == 8'h83) &&
                                  (m.mod == 2'd3) && (m.rm == 3'd4) &&
                                  ((m.reg_f == 3'd0) || (m.reg_f == 3'd5)) &&
                                  (u.op == OP_MAR_ALU) && (u.mem_op == MEM_NONE) &&
                                  (imm8_s >= -8'sd12) && (imm8_s <= 8'sd12);
        end
    endfunction
    function automatic logic signed [5:0] sp_imm8_delta_fn(input z486_mar_t m);
        logic signed [5:0] d6;
        begin
            d6 = $signed(m.imm[5:0]);
            sp_imm8_delta_fn = (m.reg_f == 3'd5) ? -d6 : d6;
        end
    endfunction

    wire       a1_in_sp_imm8_ok_w = !iq_is_msrom && sp_imm8_track_ok_fn(iq_uop, iq_mar, segs[ZSEG_SS].flags[7]);
    wire [7:0] a1_in_wb_mask_raw  = uop_wb_non_ptr_mask_fn(iq_uop, iq_mar);
    wire [7:0] a1_in_wb_mask_w    = a1_in_sp_imm8_ok_w ? (a1_in_wb_mask_raw & 8'hEF) : a1_in_wb_mask_raw;
    wire       a1_in_adv_esi_w   = (iq_fast_amode == ADDR_ESI) &&
                                   (iq_uop.mem_op != MEM_NONE) && (iq_uop.mem_op != MEM_IO_RD) && (iq_uop.mem_op != MEM_IO_WR);
    wire       a1_in_adv_edi_w   = ((iq_fast_amode == ADDR_EDI) &&
                                    (iq_uop.mem_op != MEM_NONE) && (iq_uop.mem_op != MEM_IO_RD) && (iq_uop.mem_op != MEM_IO_WR)) ||
                                   ((iq_uop.sec_op == SEC_ST_EDI) && (iq_uop.mem_op != MEM_POP));
    wire [7:0] a1_in_agi_mask_w  = iq_is_msrom ? 8'd0 : (a1_in_wb_mask_w | {a1_in_adv_edi_w, a1_in_adv_esi_w, 6'd0});
    wire       a1_in_mod_esp_w   = (iq_uop.sec_op == SEC_PUSH) || (iq_uop.mem_op == MEM_PUSH) ||
                                   (iq_uop.mem_op == MEM_POP)  || (iq_uop.op == OP_LEAVE);
    wire signed [5:0] a1_in_sp_delta_w =
        ((iq_uop.sec_op == SEC_PUSH) || (iq_uop.mem_op == MEM_PUSH))
            ? -$signed({2'b00, a1_in_bytes_w}) :
        ((iq_uop.mem_op == MEM_POP) && (iq_uop.sec_op != SEC_ESP_ADD_IMM) &&
         !(a1_in_dst_gpr_w && (a1_in_dst_idx_w == 3'd4)))
            ?  $signed({2'b00, a1_in_bytes_w}) :
        a1_in_sp_imm8_ok_w
            ?  sp_imm8_delta_fn(iq_mar) : 6'sd0;
    wire       a1_in_blocks_a1_w = iq_is_msrom ||
                                   (iq_uop.op == OP_SEG_LOAD_RM) || (iq_uop.op == OP_DESC_OP) ||
                                   (iq_uop.op == OP_PROT_QUERY)  || (iq_uop.op == OP_FLAGS_CTL) ||
                                   (iq_uop.op == OP_SYS_OP)      || (iq_uop.op == OP_EVENT_OP) ||
                                   (iq_uop.op == OP_BOUND)       || ((iq_disp_attr & DISP_FLAG_INHIBIT) != 6'd0);

    // Pure-FF A2 (`a1_r`) hazard & stack-delta summary for Stage A1 (raw a1_valid_r/m_valid_r severs ex_flush_pipe_r!)
    wire [7:0] a2_agi_gpr_mask      = !a1_valid_r ? 8'd0 : a1_r.agi_gpr_mask;
    wire       a2_modifies_esp_w    = a1_r.modifies_esp;
    wire signed [5:0] a2_sp_delta_for_a1_w = (a1_valid_r && !a1_r.is_msrom) ? a1_r.sp_delta_raw : 6'sd0;
    wire       a2_blocks_a1_w       = a1_valid_r && a1_r.blocks_a1;

    // Stage-E & Stage-M AGI masks (a2_to_m_static already checks !use_ms_cand_r -> excludes EX_MSROM_LAT; kills S1 #2!)
    wire [7:0] e_agi_gpr_mask     = (ex_state == EX_IDLE) ? 8'd0 : ex_wb_non_ptr_mask_r;
    wire       m_modifies_esp     = m_r.dec.modifies_esp;
    wire       m_esp_no_fwd       = m_modifies_esp && !cur_stack32;
    wire [7:0] m_agi_gpr_mask     = !m_live_w ? 8'd0 : m_r.agi_gpr_mask;

    // Stage-A1 EA control & SP-delta (declared before deferred-forwarding hazard checks for Quartus 17.0)
    z486_ea_ctl_t iq_ea_ctl_w;
    assign      iq_ea_ctl_w         = skid_valid ? skid_ea_ctl : d2_ea_ctl_in;
    // Pre-decode d2/skid is_lea in parallel BEFORE skid_valid (cuts 3 LUTs off skid_valid -> a1_r.ea_off32!)
    wire        d2_is_lea_w         = !d2_mar.pfx_0f && (d2_mar.opcode == 8'h8D);
    wire        skid_is_lea_w       = !skid_mar.pfx_0f  && (skid_mar.opcode == 8'h8D);
    wire        iq_is_lea_w         = skid_valid ? skid_is_lea_w : d2_is_lea_w;
    wire        iq_bs_en_eff_w      = !iq_mar.moffs && iq_ea_ctl_w.bs_en;
    wire        iq_ix_en_eff_w      = !iq_mar.moffs && iq_ea_ctl_w.ix_en;
    wire        a1_bs_is_sp_w       = !iq_is_lea_w && iq_bs_en_eff_w && (iq_ea_ctl_w.bs_idx == 3'd4);
    wire        a1_ix_is_sp_w       = !iq_is_lea_w && iq_ix_en_eff_w && (iq_ea_ctl_w.ix_idx == 3'd4);
    wire signed [6:0] a1_sp_d_0_w   = $signed({e_sp_delta_w[5], e_sp_delta_w}) +
                                      $signed({m_sp_delta_w[5], m_sp_delta_w}) +
                                      $signed({a2_sp_delta_for_a1_w[5], a2_sp_delta_for_a1_w});
    wire signed [6:0] a1_sp_d_p2_w  = a1_sp_d_0_w + 7'sd2;
    wire signed [6:0] a1_sp_d_p4_w  = a1_sp_d_0_w + 7'sd4;
    wire signed [6:0] a1_ea_sp_d_w  = !iq_fast_is_pop_mem ? a1_sp_d_0_w
                                    : (iq_mar.osz32 ? a1_sp_d_p4_w : a1_sp_d_p2_w);

    // Stage-A1 EA-only AGI hazard (`iq_ea_gpr_mask` comes directly from decoder FF / skid FF -> 0 M10K ROM delay!)
    // Deferred EA forwarding:
    //  1) E->W->A2: ANY non-ESP 8b-low/16b/32b GPR write retiring from Stage E into `w0_val_r` (0 ALU-to-EA path!).
    //  2) M->E->A2: ANY non-ESP 8b-low/16b/32b pure load moving M->E (reads pure-FF `fmt_mem_val_c` in Stage A2 -> 2.00c pointer chase!).
    wire [7:0]  e_a1_ea_mask_raw = (ex_state == EX_IDLE) ? 8'd0
                                 : (ex_wb_non_ptr_mask_r |
                                    {ex_adv_edi_r || sec_is_st_edi_w, ex_adv_esi_r, 1'b0, ex_esp_no_fwd, 4'd0});
    // Static pure-FF E->A1 EA forwarding eligibility (NO chain_ret_nost_c / pri_fault_r / auth_fault / EX_SIDE_WAIT!):
    // When e_w0_ea_fwd_static_w==1 and chain_ret_nost_c==0 (or pri_sup_wb_r==1), ex_wb_non_ptr_mask_r[ex_dst_idx_r]==1
    // keeps iq_a1_ea_haz==1 so iq_to_a1_raw_w==0 and a1_r is NOT loaded! Severs pri_fault_r/auth_fault from Add48 -> a1_r.ea_off32 (-5.990ns S03 #4!)
    wire        e_w0_ea_fwd_static_w = (ex_state != EX_IDLE) && ex_uop.uop_end && (ex_uop.eu_sel != EU_X87) &&
                                       (|ex_dst_pwh0_r) && (ex_dst_idx_r != 3'd4) && !ex_dec_r.dst_hi8 &&
                                       (ex_wb_sz_r != 2'd3) &&
                                       !ex_dec_r.is_mul_edx && !ex_dec_r.sec_xchg_v &&
                                       (ex_uop.sec_op == SEC_NONE) && !ex_adv_esi_r && !ex_adv_edi_r &&
                                       !(ex_dec_r.modifies_esp && !cur_stack32) && (ex_uop.op != OP_LEAVE) &&
                                       !ex_is_br_op_r && !ex_seg_or_sys_op_r && !ex_dec_r.is_flags_ctl &&
                                       (ex_uop.op != OP_BOUND) && (ex_uop.op != OP_BSF) && (ex_uop.op != OP_BSR);
    wire        e_w0_ea_fwd_ok_w     = chain_ret_nost_c && e_w0_ea_fwd_static_w &&
                                       !(ex_state == EX_PRI_WR && pri_sup_wb_r);
    // Pure-FF slot check (severs m_r.sp_delta -> Add43 -> Add45 -> Equal213 -> iq_to_a1_raw_w -> a1_r.*|ena -5.47ns!)
    wire        a1_sp_slot_ok_w  = !iq_is_lea_w && !(a1_bs_is_sp_w || a1_ix_is_sp_w);
    wire        a1_bs_hits_e_w   = e_w0_ea_fwd_static_w && iq_bs_en_eff_w && (iq_ea_ctl_w.bs_idx == ex_dst_idx_r);
    wire        a1_ix_hits_e_w   = e_w0_ea_fwd_static_w && iq_ix_en_eff_w && (iq_ea_ctl_w.ix_idx == ex_dst_idx_r);
    wire        a1_e_slot_ok_w   = a1_sp_slot_ok_w && !(a1_bs_hits_e_w && a1_ix_hits_e_w);
    wire [7:0]  e_a1_ea_fwd_clr_w = (e_w0_ea_fwd_ok_w && a1_e_slot_ok_w) ? (8'd1 << ex_dst_idx_r) : 8'd0;
    wire        a1_in_e_fwd_en_w  = e_w0_ea_fwd_static_w && a1_e_slot_ok_w &&
                                    iq_ea_gpr_mask[ex_dst_idx_r] && (a1_bs_hits_e_w || a1_ix_hits_e_w);
    wire        a1_in_w0_fwd_en_w  = a1_in_e_fwd_en_w;
    wire [1:0]  a1_in_fwd_sz_w     = ex_wb_sz_r;
    wire [1:0]  a1_in_w0_fwd_sc_w  = a1_ix_hits_e_w ? iq_ea_ctl_w.sc : 2'd0;
    wire        a1_bs_fwd_en_w     = a1_in_e_fwd_en_w && a1_bs_hits_e_w;
    wire        a1_ix_fwd_en_w     = a1_in_e_fwd_en_w && a1_ix_hits_e_w;

    // Use raw m_valid_r / a1_valid_r here; !e_squash_w gates iq_to_a1_raw_w ONCE at the final 1-LUT (-6 LUTs off ex_flush_pipe_r!)
    wire [7:0] e_a1_ea_mask       = e_a1_ea_mask_raw & ~e_a1_ea_fwd_clr_w;
    wire [7:0] m_a1_ea_mask       = !m_valid_r ? 8'd0
                                  : (m_r.agi_gpr_mask | {3'd0, m_esp_no_fwd, 4'd0});
    wire [7:0] a2_a1_ea_mask      = (!a1_valid_r || a1_r.is_msrom) ? 8'd0
                                  : (a2_agi_gpr_mask | {3'd0, (a2_modifies_esp_w && !cur_stack32), 4'd0});
    wire       pop16_sp_haz       = iq_fast_is_pop_mem && !cur_stack32 && (a1_bs_is_sp_w || a1_ix_is_sp_w) &&
                                    (gpr4_wr_prev_r || (w0_v_r && (w0_idx_r == 3'd4)) ||
                                     ((ex_state != EX_IDLE) && ex_modifies_esp) ||
                                     (m_valid_r && m_modifies_esp) ||
                                     (a1_valid_r && !a1_r.is_msrom && a2_modifies_esp_w));
    wire       iq_a1_ea_haz       = (((e_a1_ea_mask | m_a1_ea_mask | a2_a1_ea_mask) & iq_ea_gpr_mask) != 8'd0) ||
                                    pop16_sp_haz;

    // Stage-A2 non-EA AGI hazard (`d2_addr_gmask` is already the non-EA mask directly from decoder -> 0 LUTs from a1_r.fast_amode!):
    // Also hold 1 cycle on Stage-W w0_m_r writing ESP/EBP/ESI/EDI/EBX/AL so a2_addr & a2_stk read pure-FF gpr[] (-0.892ns!)
    wire [7:0] a2_non_ea_gmask    = a1_r.addr_gmask;
    wire [7:0] w0_non_ea_mask_w   = {|w0_m_r[23:21], |w0_m_r[20:18], |w0_m_r[17:15], |w0_m_r[14:12],
                                     |w0_m_r[11:9],  2'b00,          w0_m_r[0]};
    // Factor (ex_state != EX_IDLE) OUTSIDE 8-bit ex_wb_non_ptr_mask_r & a2_non_ea_gmask tree
    // (cuts 2 LUTs comb~68->comb~69 off Stage 8.26 S05 #1 ex_state.EX_IDLE -> skid_valid -1.199ns!)
    wire       e_str_a2_raw       = (ex_adv_esi_r && ((a1_r.fast_amode != ADDR_ESI) || (!ex_mar.asz32 && a1_r.mar.asz32)) && a2_non_ea_gmask[6]) ||
                                    ((ex_adv_edi_r || sec_is_st_edi_w) && ((a1_r.fast_amode != ADDR_EDI) || (!ex_mar.asz32 && a1_r.mar.asz32)) && a2_non_ea_gmask[7]) ||
                                    (ex_esp_no_fwd && (a1_r.fast_amode != ADDR_STACK) && a2_non_ea_gmask[4]) ||
                                    (ex_dec_r.is_flags_ctl && (ex_adv_esi_r || ex_adv_edi_r));
    (* keep *) wire a2_e_haz_raw_k = ((ex_wb_non_ptr_mask_r & a2_non_ea_gmask) != 8'd0) || e_str_a2_raw;
    wire [7:0] m_a2_agi_mask_w    = !m_valid_r ? 8'd0 : m_r.agi_gpr_mask;
    wire       m_str_a2_hazard    = m_valid_r && (m_esp_no_fwd && (a1_r.fast_amode != ADDR_STACK) && a2_non_ea_gmask[4]);
    wire       a2_mw_agi_haz_w    = (((m_a2_agi_mask_w | w0_non_ea_mask_w) & a2_non_ea_gmask) != 8'd0) || m_str_a2_hazard;
    wire       a2_agi_hazard      = ((ex_state != EX_IDLE) && a2_e_haz_raw_k) || a2_mw_agi_haz_w;

    wire       cur_is_br_op        = ex_is_br_op_r;
    wire       ex_writes_tmpa      = (ex_uop.dst == REG_TMPA) ||
                                     ((ex_uop.sec_op == SEC_TMPA_STEP) && !same_page_st_reuse_w && !same_page_ld_reuse_w);
    wire       cur_modifies_seg    = ex_seg_or_sys_op_r || cur_is_br_op;
    wire       br_rel_pred_hit      = ex_pred_taken &&
                                      ((!rel_br_fault && ex_rel_pred_eq_r && ex_dec_r.br_is_rel_ok) ||
                                       ((ex_state == EX_PRI_WR) && !pri_fault_r && !pri_abs_chk_r && pri_br_taken_r && pri_br_tgt_eq_r && ex_dec_r.br_is_pri_ok) ||
                                       (((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE)) && ex_dec_r.br_is_ret_near));
    wire       cur_blocks_chain     = ex_seg_or_sys_op_r ||
                                      (cur_is_br_op && !((ex_dec_r.br_is_jcc_rel && !ex_pred_taken && !rel_br_fault) ||
                                                         ((ex_state == EX_PRI_WR) && !pri_fault_r && !pri_abs_chk_r && !pri_br_taken_r && !ex_pred_taken && ex_dec_r.br_is_pri_ok) ||
                                                         br_rel_pred_hit));

    // Next MSROM uop candidate (uc_q_a = next_uaddr / call_uip)
    z486_uop_t ms_uop_a;
    assign ms_uop_a    = z486_uop_t'(uc_q_a);
    wire [7:0] ms_a_amask    = uop_addr_gpr_mask_ms_fn(ms_uop_a, ex_mar, ex_ms_ea_gmask_r);
    wire       ms_str_ea_haz  = (ex_adv_esi_r && (ms_uop_a.addr_mode != ADDR_ESI) && ms_a_amask[6]) ||
                                ((ex_adv_edi_r || sec_is_st_edi_w) && (ms_uop_a.addr_mode != ADDR_EDI) && ms_a_amask[7]) ||
                                (ex_esp_no_fwd && (ms_uop_a.addr_mode != ADDR_STACK) && ms_a_amask[4]);
    wire       ms_w0_addr_haz = ((w0_m_r[14:12] != 3'd0) && (ms_uop_a.addr_mode == ADDR_STACK)) ||
                                ((w0_m_r[20:18] != 3'd0) && (ms_uop_a.addr_mode == ADDR_ESI))   ||
                                ((w0_m_r[23:21] != 3'd0) && (ms_uop_a.addr_mode == ADDR_EDI));
    wire       ms_a_hazard    = ((ex_wb_non_ptr_mask & ms_a_amask) != 8'd0) || ms_str_ea_haz || ms_w0_addr_haz ||
                                (ex_writes_tmpa && (ms_uop_a.addr_mode == ADDR_TMPA)) ||
                                cur_modifies_seg;
    wire       jcc_rep_cont_ok = (ex_uop.ucond == UCOND_REP_CONT) && !jcc_ecx_zero &&
                                 !((!single_step && ((intr && EFLAGS[EFL_BIT_IF]) || (nmi_pend_now && !nmi_blocked))) || dbg_data_trap_hit);
    wire       jcc_repz_cont_spec_ok = ((ex_state == EX_EXEC_CORE) || (ex_state == EX_PRI_WR)) &&
                                       (ex_uop.ucond == UCOND_REPZ_CONT) &&
                                       !jcc_ecx_zero &&
                                       !((!single_step && ((intr && EFLAGS[EFL_BIT_IF]) || (nmi_pend_now && !nmi_blocked))) || dbg_data_trap_hit);
    wire       jcc_repz_cont_ok      = jcc_repz_cont_spec_ok && !rep_zf_stop_fast_w;
    wire       jcc_ecx_fast_ok = ((ex_uop.ucond == UCOND_ECX_NZ) && !jcc_ecx_zero) ||
                                 ((ex_uop.ucond == UCOND_ECX_Z)  &&  jcc_ecx_zero);
    wire       ms_can_stream   = ((ex_uop.flow_op != FLOW_JCC) || jcc_rep_cont_ok || jcc_repz_cont_ok || jcc_ecx_fast_ok) && !cur_modifies_seg &&
                                 (!uop_has_mem_addr_fn(ms_uop_a) || !ms_a_hazard);

    // Stage-A1 EA Offset, Stack Delta Term, Def-Seg Base & Relative Branch Target (`iq_* -> a1_r`)
    logic [2:0]  a1_def_base_sel_w;
    logic [31:0] a1_def_base_w;
    always_comb begin
        // Fold non-MSROM LEAVE (SS) / EDI (ES) base right into a1_r.def_base (0 LUTs in Stage-A2 csa_a -> kills -0.987ns & -20 ALMs!)
        a1_def_base_sel_w = (!iq_is_msrom && iq_fast_is_leave)            ? ZSEG_SS :
                            (!iq_is_msrom && (iq_fast_amode == ADDR_EDI)) ? ZSEG_ES : iq_mar.eff_data_seg;
        case (a1_def_base_sel_w)
            3'd0:    a1_def_base_w = segs[0].base;
            3'd1:    a1_def_base_w = segs[1].base;
            3'd2:    a1_def_base_w = segs[2].base;
            3'd4:    a1_def_base_w = segs[4].base;
            3'd5:    a1_def_base_w = segs[5].base;
            default: a1_def_base_w = segs[3].base;
        endcase
    end
    wire [31:0] a1_len32_w          = {28'd0, iq_mar.insn_len};
    wire [31:0] a1_next_eip_raw_w   = iq_macro_eip + a1_len32_w;
    wire [31:0] a1_rel_imm_w        = iq_mar.imm;
    wire [31:0] a1_rel_s_w          = iq_macro_eip ^ a1_len32_w ^ a1_rel_imm_w;
    wire [31:0] a1_rel_c_w          = ((iq_macro_eip & a1_len32_w) | (iq_macro_eip & a1_rel_imm_w) | (a1_len32_w & a1_rel_imm_w)) << 1;
    wire [31:0] a1_rel_sum_w        = a1_rel_s_w + a1_rel_c_w;
    wire [31:0] a1_rel_tgt_w        = (!iq_mar.osz32) ? {16'd0, a1_rel_sum_w[15:0]} : a1_rel_sum_w;

    wire        a1_s32_w            = segs[ZSEG_SS].flags[7];
    wire        a1_pop16_wrap_w     = gpr4_hi14_all1_r && (iq_mar.osz32 || gpr[4][1]);
    wire [31:0] a1_esp_d32_raw_w    = a1_s32_w ? {{25{a1_ea_sp_d_w[6]}}, a1_ea_sp_d_w}
                                    : (iq_fast_is_pop_mem ? {(a1_pop16_wrap_w ? 16'hFFFF : 16'h0000), 10'd0, (iq_mar.osz32 ? 6'd4 : 6'd2)} : 32'd0);

    // Compact 2-port Stage-A1 GPR read + width-masked deferred forwarding + isolated 1-LUT a1_ix_sh_k
    assign      a1_bs_shared_w      = gm[pm_busy ? pm_sys_idx : iq_ea_ctl_w.bs_idx];
    wire [31:0] a1_bs_masked_w      = !a1_bs_fwd_en_w          ? a1_bs_shared_w :
                                      (a1_in_fwd_sz_w == 2'd2) ? 32'd0 :
                                      (a1_in_fwd_sz_w == 2'd1) ? {a1_bs_shared_w[31:16], 16'd0} :
                                                                 {a1_bs_shared_w[31:8],   8'd0};
    wire [31:0] a1_ix_gm_w          = gm[iq_ea_ctl_w.ix_idx];
    wire [31:0] a1_ix_masked_w      = !a1_ix_fwd_en_w          ? a1_ix_gm_w :
                                      (a1_in_fwd_sz_w == 2'd2) ? 32'd0 :
                                      (a1_in_fwd_sz_w == 2'd1) ? {a1_ix_gm_w[31:16], 16'd0} :
                                                                 {a1_ix_gm_w[31:8],   8'd0};
    (* keep *) wire [31:0] a1_ix_sh_k = a1_ix_masked_w << iq_ea_ctl_w.sc;
    wire [31:0] a1_bs_w             = iq_bs_en_eff_w ? a1_bs_masked_w : 32'd0;
    wire [31:0] a1_ix_sh_w          = iq_ix_en_eff_w ? a1_ix_sh_k     : 32'd0;
    wire [31:0] a1_ea_s2_w          = iq_mar.disp ^ a1_bs_w ^ a1_ix_sh_w;
    wire [31:0] a1_ea_c2_w          = ((iq_mar.disp & a1_bs_w) | ((iq_mar.disp | a1_bs_w) & a1_ix_sh_w)) << 1;
    wire [31:0] a1_ea_off32_w       = a1_ea_s2_w + a1_ea_c2_w;
    wire [31:0] a1_ea_sp_term_w     = a1_bs_is_sp_w ? a1_esp_d32_raw_w :
                                      a1_ix_is_sp_w ? (a1_esp_d32_raw_w << iq_ea_ctl_w.sc) : 32'd0;

    // Stage-A2 Shared Candidate Address & Operand Predecode Calculator (`a1_r` / `ms_uop_a`)
    // Mask a2_macro_uop_w.imm15[14:4]=0 (proven 0 across all non-MSROM dispatch rows -> propagates 10 constant-0 bits into ex_uop!)
    wire        use_ms_cand  = use_ms_cand_r;
    z486_uop_t  a2_macro_uop_w;
    always_comb begin
        a2_macro_uop_w             = a1_r.uop;
        a2_macro_uop_w.imm15[14:4] = 11'd0;
    end
    z486_uop_t  cand_uop_in;
    z486_mar_t  cand_mar_in;
    assign      cand_uop_in  = use_ms_cand ? ms_uop_a  : a2_macro_uop_w;
    assign      cand_mar_in  = use_ms_cand ? ex_mar    : a1_r.mar;
    logic        cand_slin;
    logic [2:0]  cand_sidx;
    logic [31:0] cand_off, cand_lin_fast_w, cand_ea_off;
    logic        cand_aesi, cand_aedi;
    logic [1:0]  cand_sz, cand_sa_sz;
    logic [3:0]  cand_bytes, cand_vipt_bytes;
    logic [5:0]  cand_sb_code;
    wire         cand_is_x87_prep_st = (cand_uop_in.op == OP_X87_DISPATCH) && (cand_uop_in.imm15 == X87_PREP_STORE);
    wire [10:0]  cand_fop_w          = (!cand_mar_in.pfx_0f && (cand_mar_in.opcode[7:3] == 5'b11011))
                                     ? {cand_mar_in.opcode[2:0], cand_mar_in.mod, cand_mar_in.reg_f, cand_mar_in.rm} : 11'd0;
    wire         cand_x87_is_cmd_reg = (cand_uop_in.op == OP_X87_DISPATCH) && (cand_uop_in.imm15 == X87_CMD) &&
                                       (cand_fop_w[7:6] == 2'b11) &&
                                       !((cand_fop_w[10:8] == 3'd7) && (cand_fop_w[7:0] == 8'hE0)) &&
                                       !((cand_fop_w[10:8] == 3'd3) && (cand_fop_w[7:0] >= 8'hE0) && (cand_fop_w[7:0] <= 8'hE4));
    wire         cand_x87_is_pop     = (cand_uop_in.op == OP_X87_DISPATCH) && (cand_uop_in.imm15 == X87_COMMIT_POP);
    wire         cand_x87_is_fnstsw  = (cand_uop_in.op == OP_X87_DISPATCH) && (cand_uop_in.imm15 == X87_FNSTSW_AX) &&
                                       (cand_fop_w == 11'h7E0);
    wire         cand_x87_is_m32     = (cand_uop_in.op == OP_X87_DISPATCH) && (cand_uop_in.imm15 == X87_CMD) &&
                                       (cand_uop_in.mem_op == MEM_LOAD);
    wire         cand_x87_is_st32    = (cand_uop_in.op == OP_X87_DISPATCH) && (cand_uop_in.imm15 == X87_ST32);
    wire         cand_x87_nonwaiting =
        (((cand_fop_w[10:8] == 3'd1) || (cand_fop_w[10:8] == 3'd5)) && (cand_fop_w[7:6] != 2'b11) && (cand_fop_w[5:3] >= 3'd6)) ||
        ((cand_fop_w[10:8] == 3'd7) && (cand_fop_w[7:0] == 8'hE0)) ||
        ((cand_fop_w[10:8] == 3'd3) && (cand_fop_w[7:0] >= 8'hE0) && (cand_fop_w[7:0] <= 8'hE4));
    wire         cand_x87_updates_ptrs =
        !(((cand_fop_w[10:8] == 3'd1) || (cand_fop_w[10:8] == 3'd5)) && (cand_fop_w[7:6] != 2'b11) && (cand_fop_w[5:3] >= 3'd4)) &&
        !((cand_fop_w[10:8] == 3'd3) && (cand_fop_w[7:0] >= 8'hE0) && (cand_fop_w[7:0] <= 8'hE4)) &&
        !((cand_fop_w[10:8] == 3'd7) && (cand_fop_w[7:0] == 8'hE0));
    wire [3:0]   cand_x87_prep_sb    = (cand_fop_w[10:8] == 3'd7 && (cand_fop_w[5:3] == 3'd2 || cand_fop_w[5:3] == 3'd3)) ? 4'd2 :
                                       (cand_fop_w[10:8] == 3'd1 || (cand_fop_w[10:8] == 3'd3 && cand_fop_w[5:3] != 3'd7)) ? 4'd4 : 4'd8;
    wire [7:0]   cand_wb_non_ptr_mask = use_ms_cand ? uop_wb_non_ptr_mask_fn(ms_uop_a, ex_mar) : a1_r.wb_non_ptr_mask;
    wire         cand_is_latch_wb     = uop_is_latch_wb_fn(cand_uop_in, cs_limit_max_r, cs_limit_ge64k_r, cand_mar_in.osz32, use_ms_cand_r);
    wire [5:0]   cand_eff_op          = resolve_eff_op_fn(cand_uop_in.op, cand_mar_in);
    wire         cand_alu_is_sub      = (cand_eff_op == OP_SUB) || (cand_eff_op == OP_CMP) ||
                                        (cand_eff_op == OP_SBB) || (cand_eff_op == OP_DEC) || (cand_eff_op == OP_NEG);
    wire         cand_alu_use_cf      = (cand_eff_op == OP_ADC) || (cand_eff_op == OP_SBB);
    wire         cand_is_cmpxchg      = (cand_uop_in.op == OP_CMPXCHG_STEP);
    wire         cand_is_load_mem     = (cand_uop_in.mem_op == MEM_LOAD)        || (cand_uop_in.mem_op == MEM_POP)         ||
                                        (cand_uop_in.mem_op == MEM_LOAD_ZEXT8)  || (cand_uop_in.mem_op == MEM_LOAD_SEXT8)  ||
                                        (cand_uop_in.mem_op == MEM_LOAD_ZEXT16) || (cand_uop_in.mem_op == MEM_LOAD_SEXT16) ||
                                        (cand_uop_in.mem_op == MEM_LOAD_SYS);
    wire         cand_is_pure_load    = (cand_uop_in.mem_op == MEM_LOAD       || cand_uop_in.mem_op == MEM_POP        ||
                                         cand_uop_in.mem_op == MEM_LOAD_ZEXT8 || cand_uop_in.mem_op == MEM_LOAD_SEXT8 ||
                                         cand_uop_in.mem_op == MEM_LOAD_ZEXT16|| cand_uop_in.mem_op == MEM_LOAD_SEXT16||
                                         cand_uop_in.mem_op == MEM_LOAD_SYS) &&
                                        (cand_uop_in.dst < 6'd20) &&
                                        (cand_uop_in.sec_op != SEC_PUSH) && (cand_uop_in.sec_op != SEC_ST_EDI) &&
                                        (cand_uop_in.sec_op != SEC_XCHG_REG) && (cand_uop_in.sec_op != SEC_TMPA_STEP) &&
                                        (cand_uop_in.flag_ctl == FLG_NONE) &&
                                        ((cand_uop_in.op == OP_LEAVE) ||
                                         ((cand_uop_in.src_a == REG_MEM_VAL) &&
                                          (cand_uop_in.op == OP_MOV || cand_uop_in.op == OP_MOVZX8 || cand_uop_in.op == OP_MOVSX8 ||
                                           cand_uop_in.op == OP_MOVZX16 || cand_uop_in.op == OP_MOVSX16)));
    wire [2:0]   cand_load_fmt        = (cand_uop_in.mem_op == MEM_LOAD_ZEXT8  || cand_uop_in.op == OP_MOVZX8)  ? 3'd1 :
                                        (cand_uop_in.mem_op == MEM_LOAD_SEXT8  || cand_uop_in.op == OP_MOVSX8)  ? 3'd2 :
                                        (cand_uop_in.mem_op == MEM_LOAD_ZEXT16 || cand_uop_in.op == OP_MOVZX16) ? 3'd3 :
                                        (cand_uop_in.mem_op == MEM_LOAD_SEXT16 || cand_uop_in.op == OP_MOVSX16) ? 3'd4 : 3'd0;
    wire [2:0]   cand_sa_sidx         = (cand_uop_in.src_a == REG_MAR_SREG) ? cand_mar_in.sreg_idx : 3'(cand_uop_in.src_a - REG_ES);
    wire         cand_is_store_mem    = (cand_uop_in.mem_op == MEM_STORE) || (cand_uop_in.mem_op == MEM_RMW) ||
                                        (cand_uop_in.mem_op == MEM_PUSH)  || (cand_uop_in.mem_op == MEM_STORE_SYS);
    wire         cand_has_sec_wr      = (cand_uop_in.sec_op == SEC_PUSH) || (cand_uop_in.sec_op == SEC_ST_EDI);
    wire         cand_is_br_op        = (cand_uop_in.op == OP_JCC_REL)       || (cand_uop_in.op == OP_JMP_REL) ||
                                        (cand_uop_in.op == OP_JMP_NEAR_ABS)  || (cand_uop_in.op == OP_CALL_REL) ||
                                        (cand_uop_in.op == OP_CALL_NEAR_ABS) || (cand_uop_in.op == OP_RET_NEAR) ||
                                        (cand_uop_in.op == OP_LOOP);
    wire         cand_is_x87_op       = (cand_uop_in.op == OP_X87_DISPATCH) ||
                                        (cand_uop_in.op == OP_SYS_OP && cand_uop_in.imm15 == SYS_WAIT_FPU);
    wire         cand_io_perm_fast_w  = (cand_uop_in.op == OP_SYS_OP) && (cand_uop_in.imm15 == SYS_IO_PERM_CHK) &&
                                        (!pe || (!vm && (cpl <= EFLAGS[13:12])));
    wire         cand_is_pm_op        = (cand_uop_in.op == OP_DESC_OP)    ||
                                        (cand_uop_in.op == OP_PROT_QUERY) ||
                                        (cand_uop_in.op == OP_SYS_OP   && cand_uop_in.imm15 == SYS_IO_PERM_CHK && !cand_io_perm_fast_w) ||
                                        (cand_uop_in.op == OP_EVENT_OP && cand_uop_in.imm15 == EVT_SW_INT_PREP) ||
                                        (cand_uop_in.op == OP_FLAGS_CTL && cand_uop_in.imm15 == FCTL_IRET_COMMIT && pe && !vm);
    wire         cand_is_aam_op       = (cand_uop_in.op == OP_BCD) &&
                                        ((cand_uop_in.imm15 == BCD_AAM) || (cand_uop_in.imm15 == BCD_AAD));
    wire         cand_is_wbinvd       = (cand_uop_in.op == OP_SYS_OP && cand_uop_in.imm15 == SYS_WBINVD);
    wire         cand_is_lea          = (cand_uop_in.op == OP_LEA);
    wire         cand_seg_or_sys_op   = (cand_uop_in.op == OP_SEG_LOAD_RM) || cand_is_pm_op ||
                                        (cand_uop_in.op == OP_FLAGS_CTL)   || ((cand_uop_in.op == OP_SYS_OP) && !cand_io_perm_fast_w) ||
                                        (cand_uop_in.op == OP_EVENT_OP)    || (cand_uop_in.op == OP_BOUND);
    z486_uop_dec_t cand_dec;
    logic        cand_sa_gpr, cand_sa_hi8, cand_sb_gpr, cand_sb_hi8, cand_dst_gpr, cand_dst_hi8;
    logic [2:0]  cand_sa_idx, cand_sa_sel, cand_sa_sub, cand_sb_idx, cand_sb_sub, cand_dst_idx;
    logic [1:0]  cand_fsh_hi_sel, cand_fsh_lo_sel;
    logic [1:0]  cand_wb_sz, cand_sb_sel;
    logic        cand_sec_xchg_v, cand_sec_xchg_hi8;
    logic [2:0]  cand_sec_xchg_idx;
    logic signed [5:0] cand_sp_delta, cand_e_sp_delta;
    logic        cand_is_fast_shxd, cand_is_fast_shift, cand_is_eu2_op, cand_is_multi_ex;
    logic        cand_fsh_shxd, cand_fsh_rot, cand_fsh_right, cand_fsh_sar, cand_fsh_use_cl;
    logic [4:0]  cand_fsh_imm_cnt;

    wire [2:0]  a2_fast_seg_sel     = (a1_r.fast_amode == ADDR_STACK) ? SEG_SS :
                                      (a1_r.fast_amode == ADDR_EDI)   ? SEG_ES : SEG_DEFAULT;
    wire [2:0]  cand_fast_amode     = use_ms_cand ? ms_uop_a.addr_mode            : a1_r.fast_amode;
    wire [2:0]  cand_fast_seg_sel   = use_ms_cand ? ms_uop_a.seg_sel              : a2_fast_seg_sel;
    wire        cand_fast_is_push   = use_ms_cand ? (ms_uop_a.mem_op == MEM_PUSH) : a1_r.fast_is_push;
    wire        cand_fast_is_leave  = use_ms_cand ? (ms_uop_a.op == OP_LEAVE)     : a1_r.fast_is_leave;

    // Stage-A2 Linear EA Finalization (`a1_r.ea_off32 + a2_ea_term_w + a1_r.def_base`: pure FFs -> 1 CSA + 1 adder!)
    // Pure-FF W->A2 (`w0_val_r`) only (severs mem_val_r -> fmt_mem_val_c -> m_r.seg_vec & -250 ALUTs!)
    wire [31:0] a2_def_base_w       = a1_r.def_base;
    wire [31:0] a2_fwd_src_w        = w0_val_ea_r;
    wire [31:0] a2_fwd_sz_w         = (a1_r.ea_fwd_sz == 2'd0) ? {24'd0, a2_fwd_src_w[7:0]} :
                                      (a1_r.ea_fwd_sz == 2'd1) ? {16'd0, a2_fwd_src_w[15:0]} :
                                                                 a2_fwd_src_w;
    wire [31:0] a2_w0_sh_w          = a2_fwd_sz_w << a1_r.ea_w0_sc;
    wire [31:0] a2_ea_sp_term32_w   = a1_r.ea_w0_en ? a2_w0_sh_w : {{13{a1_r.ea_sp_term19[18]}}, a1_r.ea_sp_term19};
    wire [31:0] a2_ea_off32_w       = a1_r.ea_off32 + a2_ea_sp_term32_w;
    wire [31:0] a2_lin_s_w          = a1_r.ea_off32 ^ a2_ea_sp_term32_w ^ a2_def_base_w;
    wire [31:0] a2_lin_c_w          = ((a1_r.ea_off32 & a2_ea_sp_term32_w) |
                                       ((a1_r.ea_off32 | a2_ea_sp_term32_w) & a2_def_base_w)) << 1;
    wire [31:0] a2_ea_lin32_w       = a2_lin_s_w + a2_lin_c_w;
    wire        a2_ea_c_off16_w     = a2_ea_off32_w[16] ^ a1_r.ea_off32[16] ^ a2_ea_sp_term32_w[16];
    wire        a2_ea_c15_csa_w     = (a1_r.ea_off32[15] & a2_ea_sp_term32_w[15]) |
                                      ((a1_r.ea_off32[15] | a2_ea_sp_term32_w[15]) & a2_def_base_w[15]);
    wire        a2_ea_c_lo16_w      = a2_ea_lin32_w[16] ^ a2_lin_s_w[16] ^ a2_lin_c_w[16];
    wire        a2_ea_lin16_c16     = a2_ea_c_lo16_w ^ a2_ea_c15_csa_w ^ a2_ea_c_off16_w;
    wire [15:0] a2_def_base_p1_w    = a2_def_base_w[31:16] + 16'd1;
    wire [31:0] a2_ea_off_w         = a1_r.mar.asz32 ? a2_ea_off32_w : {16'd0, a2_ea_off32_w[15:0]};
    wire [31:0] a2_ea_lin_w         = {
        a1_r.mar.asz32  ? a2_ea_lin32_w[31:16] :
        a2_ea_lin16_c16 ? a2_def_base_p1_w     :
                          a2_def_base_w[31:16],
        a2_ea_lin32_w[15:0]
    };

    // =========================================================================
    // Decoupled `a2_stk_*` (pure-FF a1_r: ZERO u_ucode_rom!) & `ms_stk_*` (MSROM) + Split `a2_addr` & `ms_addr`
    // - Severs u_ucode_rom M10K Tco completely from a2_lin_w -> m_mem_lin_r / m_tlb_vpn_r (-1.095ns Seed 3!).
    // - Shares ONE 32-bit non-EA offset adder across ADDR_ESI / ADDR_EDI / ADDR_EBX_AL (-150 LEs) and
    //   replaces use_raw_gpr in csa32_ok with pure-FF (ex_si/di_delta_r == 0) (-0.226ns Seed 2!).
    // =========================================================================
    // Explicit 1-LUT-per-bit 6-input LUT for ms_push_d[5:1] = e_sp_delta_w[5:1] - (osz32 ? 2 : 1) (kills 4-LUT Add58 -2.9ns!)
    (* keep *) wire [4:0] ms_push_d_hi_k = {
        e_sp_delta_w[5] ^ (!e_sp_delta_w[4] && !e_sp_delta_w[3] && !e_sp_delta_w[2] && (ex_mar.osz32 || !e_sp_delta_w[1])),
        e_sp_delta_w[4] ^ (!e_sp_delta_w[3] && !e_sp_delta_w[2] && (ex_mar.osz32 || !e_sp_delta_w[1])),
        e_sp_delta_w[3] ^ (!e_sp_delta_w[2] && (ex_mar.osz32 || !e_sp_delta_w[1])),
        e_sp_delta_w[2] ^ (ex_mar.osz32 || !e_sp_delta_w[1]),
        ex_mar.osz32 ? e_sp_delta_w[1] : ~e_sp_delta_w[1]
    };
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (reset_n && (ms_push_d_hi_k !== (e_sp_delta_w[5:1] - (ex_mar.osz32 ? 5'd2 : 5'd1))))
            $fatal(1, "z486: ms_push_d_hi_k=%02h != ref=%02h (d=%02h osz32=%b)",
                   ms_push_d_hi_k, (e_sp_delta_w[5:1] - (ex_mar.osz32 ? 5'd2 : 5'd1)), e_sp_delta_w[5:1], ex_mar.osz32);
    end
    // synthesis translate_on

    logic [31:0] a2_stk_off_w, a2_stk_lin_w, ms_stk_off_w, ms_stk_lin_w;
    logic [11:0] a2_stk_pr_lo12_w;
    always_comb begin
        logic        a2_s32, stk_c16, stk_c15_csa, stk_c_sp16, stk_c_lo16;
        logic [15:0] ss_base_hi_p1, stk_hi16;
        logic [31:0] stk_sp_raw, stk_sx, stk_csa_s, stk_csa_c, stk_lin32;
        logic signed [5:0] a2_push_d, a2_stk_d, ms_push_d, ms_stk_d, stk_d_shared;
        logic [11:0] pr_ex_sx, pr_m_sx, pr_csa1_s, pr_csa1_c, pr_csa2_s, pr_csa2_c;
        a2_s32        = segs[ZSEG_SS].flags[7];
        ss_base_hi_p1 = ss_base_hi_p1_r;

        // Dedicated 12-bit 4:2-CSA stack preread address for d2_vipt_lo12 (POP/RET only: fast_is_push==0 ->
        // ZERO Add54, ZERO a1_r.mar.osz32, ZERO ex_sp_m2/m4_r -> kills S3 #1 -1.540ns & S1 #3 -1.003ns!)
        pr_ex_sx         = {{6{ex_sp_delta_r[5]}}, ex_sp_delta_r};
        pr_m_sx          = m_valid_r ? {{6{m_r.sp_delta[5]}}, m_r.sp_delta} : 12'd0;
        pr_csa1_s        = segs[ZSEG_SS].base[11:0] ^ gpr[4][11:0] ^ pr_ex_sx;
        pr_csa1_c        = ((segs[ZSEG_SS].base[11:0] & gpr[4][11:0]) |
                            ((segs[ZSEG_SS].base[11:0] | gpr[4][11:0]) & pr_ex_sx)) << 1;
        pr_csa2_s        = pr_csa1_s ^ pr_csa1_c ^ pr_m_sx;
        pr_csa2_c        = ((pr_csa1_s & pr_csa1_c) |
                            ((pr_csa1_s | pr_csa1_c) & pr_m_sx)) << 1;
        a2_stk_pr_lo12_w = pr_csa2_s + pr_csa2_c;

        // Single shared 32-bit stack offset + CSA linear adder across mutually-exclusive Stage A2 (!use_ms_cand_r)
        // and cold MSROM (use_ms_cand_r) -> saves ~90 ALMs with 0 M10K path!
        a2_push_d     = a1_r.fast_is_push ? (a1_r.mar.osz32 ? -6'sd4 : -6'sd2) : 6'sd0;
        a2_stk_d      = ex_sp_delta_r + (m_valid_r ? m_r.sp_delta : 6'sd0) + a2_push_d;
        ms_push_d     = {ms_push_d_hi_k, e_sp_delta_w[0]};
        ms_stk_d      = (ms_uop_a.mem_op == MEM_PUSH) ? ms_push_d : e_sp_delta_w;
        stk_d_shared  = use_ms_cand_r ? ms_stk_d : a2_stk_d;
        stk_sx        = {{26{stk_d_shared[5]}}, stk_d_shared};
        stk_sp_raw    = gpr[4] + stk_sx;
        stk_c_sp16    = stk_sp_raw[16] ^ gpr[4][16] ^ stk_sx[16];
        stk_csa_s     = segs[ZSEG_SS].base ^ gpr[4] ^ stk_sx;
        stk_csa_c     = ((segs[ZSEG_SS].base & gpr[4]) | ((segs[ZSEG_SS].base | gpr[4]) & stk_sx)) << 1;
        stk_lin32     = stk_csa_s + stk_csa_c;
        stk_c15_csa   = (segs[ZSEG_SS].base[15] & gpr[4][15]) | ((segs[ZSEG_SS].base[15] | gpr[4][15]) & stk_sx[15]);
        stk_c_lo16    = stk_lin32[16] ^ stk_csa_s[16] ^ stk_csa_c[16];
        stk_c16       = stk_c_lo16 ^ stk_c15_csa ^ stk_c_sp16;
        stk_hi16      = stk_c16 ? ss_base_hi_p1 : segs[ZSEG_SS].base[31:16];
        a2_stk_off_w  = a2_s32 ? stk_sp_raw : {16'd0, stk_sp_raw[15:0]};
        a2_stk_lin_w  = a2_s32 ? stk_lin32  : {stk_hi16, stk_lin32[15:0]};
        ms_stk_off_w  = a2_stk_off_w;
        ms_stk_lin_w  = a2_stk_lin_w;
    end

    logic        a2_slin_w;
    logic [2:0]  a2_sidx_w;
    logic [31:0] a2_off_w, a2_other_lin_raw_w;
    logic [11:0] a2_other_lin_lo12_w;
    logic        a2_adv_esi_w, a2_adv_edi_w;
    always_comb begin
        logic        s32, a2_nea_c16_16b, other_use_16b_hi, a2_str_mem_ok;
        logic [15:0] other_lo16, other_hi16_32, csa_a_hi_p1;
        logic [31:0] leave_off, a2_nea_sum32, a2_nea_off;
        logic [31:0] csa_a, csa_b, csa_c, csa_s, csa_cy, other_sum32, non_ea_off;
        s32          = segs[ZSEG_SS].flags[7];
        a2_slin_w    = 1'b0;
        a2_sidx_w    = a1_r.vseg_idx;
        // Pure FF a1_r.def_base (already SS for LEAVE / ES for EDI) -> ZERO LUTs on csa_a (-2.15ns off dcache_inst!)
        leave_off    = s32 ? gpr[5] : {16'd0, gpr[5][15:0]};
        csa_a        = a1_r.def_base;
        case (a1_r.fast_csab_sel)
            2'd0:    csa_b = gpr[5];
            2'd1:    csa_b = gpr[7];
            2'd2:    csa_b = gpr[3];
            default: csa_b = gpr[6];
        endcase
        case (a1_r.fast_csac_sel)
            2'd0:    csa_c = 32'd0;
            2'd1:    csa_c = {{27{ex_di_delta_r[4]}}, ex_di_delta_r};
            2'd2:    csa_c = {24'd0, gpr[0][7:0]};
            default: csa_c = {{27{ex_si_delta_r[4]}}, ex_si_delta_r};
        endcase
        a2_nea_sum32  = csa_b + csa_c;
        a2_nea_off    = a1_r.mar.asz32 ? a2_nea_sum32 : {16'd0, a2_nea_sum32[15:0]};
        a2_str_mem_ok = (a1_r.uop.mem_op != MEM_NONE) && (a1_r.uop.mem_op != MEM_IO_RD) && (a1_r.uop.mem_op != MEM_IO_WR);
        a2_adv_esi_w  = (a1_r.fast_amode == ADDR_ESI) && a2_str_mem_ok;
        a2_adv_edi_w  = a1_r.fast_is_edi              && a2_str_mem_ok;

        csa_s              = csa_a ^ csa_b ^ csa_c;
        csa_cy             = ((csa_a & csa_b) | ((csa_a | csa_b) & csa_c)) << 1;
        other_sum32        = csa_s + csa_cy;
        other_lo16         = other_sum32[15:0];
        other_hi16_32      = other_sum32[31:16];
        csa_a_hi_p1        = csa_a[31:16] + 16'd1;
        // Exact algebraic identity: csa_cy[16], csa_b[16], csa_c[16] all cancel! (1 3-input XOR!)
        a2_nea_c16_16b     = other_sum32[16] ^ csa_a[16] ^ a2_nea_sum32[16];
        other_use_16b_hi   = a1_r.fast_is_leave ? !s32 : !a1_r.mar.asz32;
        a2_other_lin_raw_w = {other_use_16b_hi ? (a2_nea_c16_16b ? csa_a_hi_p1 : csa_a[31:16]) : other_hi16_32, other_lo16};
        a2_other_lin_lo12_w = other_lo16[11:0];
        non_ea_off         = a1_r.fast_use_stk ? a2_stk_off_w : (a1_r.fast_is_leave ? leave_off : a2_nea_off);
        a2_off_w           = a1_r.fast_use_ea ? a2_ea_off_w : non_ea_off;
    end
    // Pre-mux EA/STK so a2_other_lin_raw_w enters ONE final 2:1 LUT at m_mem_lin_r (kills -1.392ns fast_csac_sel->m_mem_lin_r!)
    (* keep *) wire [31:0] a2_ea_stk_lin_k = a1_r.fast_use_ea ? a2_ea_lin_w : a2_stk_lin_w;
    wire [31:0] a2_lin_w = (a1_r.fast_use_ea || a1_r.fast_use_stk) ? a2_ea_stk_lin_k : a2_other_lin_raw_w;

    logic        ms_slin_w;
    logic [2:0]  ms_sidx_w;
    logic [31:0] ms_off_w, ms_ff_lin_c, ms_tmpa_lin_c;
    logic        ms_adv_esi_w, ms_adv_edi_w;
    always_comb begin
        logic [31:0] ms_si_sx, ms_di_sx, ms_esi_raw32, ms_edi_raw32, ms_esi_off, ms_edi_off;
        logic [31:0] ms_str_lin, ms_tmpa_base;
        logic        ms_is_edi_c, ms_str_mem_ok;
        ms_slin_w    = (ms_uop_a.seg_sel == SEG_LINEAR);
        ms_sidx_w    = (ms_uop_a.seg_sel == SEG_LINEAR) ? ZSEG_DS :
                       (ms_uop_a.seg_sel == SEG_SS)     ? ZSEG_SS :
                       (ms_uop_a.seg_sel == SEG_ES)     ? ZSEG_ES : ex_mar.eff_data_seg;
        // Pure-FF ESI/EDI offsets + single shared ms_str_lin adder (-40 ALMs!)
        ms_si_sx     = {{27{ex_si_delta_r[4]}}, ex_si_delta_r};
        ms_di_sx     = {{27{ex_di_delta_r[4]}}, ex_di_delta_r};
        ms_esi_raw32 = gpr[6] + ms_si_sx;
        ms_edi_raw32 = gpr[7] + ms_di_sx;
        ms_esi_off   = ex_mar.asz32 ? ms_esi_raw32 : {16'd0, ms_esi_raw32[15:0]};
        ms_edi_off   = ex_mar.asz32 ? ms_edi_raw32 : {16'd0, ms_edi_raw32[15:0]};
        ms_is_edi_c  = (ms_uop_a.addr_mode == ADDR_EDI);
        ms_str_lin   = (ms_is_edi_c ? segs[ZSEG_ES].base : ex_ms_def_base_r) + (ms_is_edi_c ? ms_edi_off : ms_esi_off);

        case (ms_uop_a.seg_sel)
            SEG_LINEAR: ms_tmpa_base = 32'd0;
            SEG_SS:     ms_tmpa_base = segs[ZSEG_SS].base;
            SEG_ES:     ms_tmpa_base = segs[ZSEG_ES].base;
            default:    ms_tmpa_base = ex_ms_def_base_r;
        endcase
        // Pure-FF/ROM select (ms_tmpa_fast_step_w) severs st_page_safe_w / same_page_*_reuse_w / ms_a_hazard from ms_lin_w & ms_off_w!
        // When same-page reuse fails on SEC_TMPA_STEP, ex_writes_tmpa -> ms_a_hazard stalls into EX_MSROM_LAT, which reloads from tmpa.
        ms_tmpa_lin_c = ((ex_state != EX_MSROM_LAT) && st_reuse_tmpa_w)
                      ? {ex_mem_lin_r[31:12], rp_es_lin_nxt12_w}
                      : (ms_tmpa_base + tmpa);
        ms_str_mem_ok = (ms_uop_a.mem_op != MEM_NONE) && (ms_uop_a.mem_op != MEM_IO_RD) && (ms_uop_a.mem_op != MEM_IO_WR);
        ms_adv_esi_w  = (ms_uop_a.addr_mode == ADDR_ESI) && ms_str_mem_ok;
        ms_adv_edi_w  = (ms_uop_a.addr_mode == ADDR_EDI) && ms_str_mem_ok;
        case (ms_uop_a.addr_mode)
            ADDR_EA: begin
                ms_off_w    = ex_ms_ea_off_r;
                ms_ff_lin_c = ex_ms_ea_lin_r;
            end
            ADDR_STACK: begin
                ms_off_w    = ms_stk_off_w;
                ms_ff_lin_c = ex_ms_def_base_r;
            end
            ADDR_TMPA: begin
                ms_off_w    = ((ex_state != EX_MSROM_LAT) && st_reuse_tmpa_w)
                            ? {ex_mem_off_r[31:12], ex_mem_off_r[11:0] + {8'd0, cur_bytes}}
                            : tmpa;
                ms_ff_lin_c = ex_ms_def_base_r;
            end
            ADDR_ESI: begin
                ms_off_w    = ms_esi_off;
                ms_ff_lin_c = ms_str_lin;
            end
            ADDR_EDI: begin
                ms_off_w    = ms_edi_off;
                ms_ff_lin_c = ms_str_lin;
            end
            default: begin
                ms_off_w    = 32'd0;
                ms_ff_lin_c = ex_ms_def_base_r;
            end
        endcase
    end
    (* keep *) wire [31:0] ms_ff_lin_k = ms_ff_lin_c;
    wire [31:0] ms_lin_w = (ms_uop_a.addr_mode == ADDR_TMPA)  ? ms_tmpa_lin_c :
                           (ms_uop_a.addr_mode == ADDR_STACK) ? ms_stk_lin_w  :
                                                                ms_ff_lin_k;

    always_comb begin
        cand_slin       = use_ms_cand ? ms_slin_w    : a2_slin_w;
        cand_sidx       = use_ms_cand ? ms_sidx_w    : a2_sidx_w;
        cand_off        = a2_off_w;
        cand_lin_fast_w = a2_lin_w;
        cand_ea_off     = a2_ea_off_w;
        cand_aesi       = use_ms_cand ? ms_adv_esi_w : a2_adv_esi_w;
        cand_aedi       = use_ms_cand ? ms_adv_edi_w : a2_adv_edi_w;

        cand_sz         = resolve_sz_fn(cand_mar_in, segs[ZSEG_SS].flags[7], cand_uop_in.sz_mode);
        if (cand_is_aam_op ||
            ((cand_sz == 2'd0) && (cand_uop_in.op == OP_MUL || cand_uop_in.op == OP_IMUL ||
                                   cand_uop_in.op == OP_DIV || cand_uop_in.op == OP_IDIV))) begin
            cand_wb_sz = 2'd1;
        end else begin
            cand_wb_sz = cand_sz;
        end
        cand_bytes      = 4'd1 << cand_sz;
        cand_vipt_bytes = cand_is_x87_prep_st ? cand_x87_prep_sb :
                          (cand_uop_in.mem_op == MEM_LOAD_ZEXT8  || cand_uop_in.mem_op == MEM_LOAD_SEXT8)  ? 4'd1 :
                          (cand_uop_in.mem_op == MEM_LOAD_ZEXT16 || cand_uop_in.mem_op == MEM_LOAD_SEXT16) ? 4'd2 :
                          cand_bytes;
        begin
            logic       sb_raw_gpr, sb_raw_hi8, is_xchg_rr_c;
            logic [2:0] sb_raw_idx;
            is_xchg_rr_c = (cand_uop_in.mem_op == MEM_NONE) && (cand_uop_in.sec_op == SEC_XCHG_REG) && (cand_uop_in.op == OP_MOV);
            cand_sb_code = is_xchg_rr_c ? cand_uop_in.dst : cand_uop_in.src_b;

            cand_sa_sz = cand_sz;
            if (cand_uop_in.op == OP_MOVZX8 || cand_uop_in.op == OP_MOVSX8)       cand_sa_sz = 2'd0;
            else if (cand_uop_in.op == OP_MOVZX16 || cand_uop_in.op == OP_MOVSX16) cand_sa_sz = 2'd1;
            else if ((cand_uop_in.op == OP_DIV || cand_uop_in.op == OP_IDIV) && cand_sz == 2'd0) cand_sa_sz = 2'd1;
            else if (cand_uop_in.mem_op == MEM_IO_RD || cand_uop_in.mem_op == MEM_IO_WR ||
                     (cand_uop_in.op == OP_SYS_OP && cand_uop_in.imm15 == SYS_IO_PERM_CHK)) cand_sa_sz = 2'd1;

            decode_reg_dst_fn(cand_uop_in.src_a, (cand_sa_sz == 2'd0), cand_mar_in,
                              cand_sa_gpr, cand_sa_idx, cand_sa_hi8);
            decode_reg_dst_fn(cand_uop_in.src_b, (cand_sz == 2'd0), cand_mar_in,
                              sb_raw_gpr, sb_raw_idx, sb_raw_hi8);
            decode_reg_dst_fn(cand_uop_in.dst, (cand_sz == 2'd0), cand_mar_in,
                              cand_dst_gpr, cand_dst_idx, cand_dst_hi8);
            if (!use_ms_cand && (cand_uop_in.op == OP_LEA)) begin
                cand_sa_gpr = a1_r.lea_bs_en;
                cand_sa_idx = a1_r.lea_bs_idx;
                cand_sa_hi8 = 1'b0;
                cand_sb_gpr = a1_r.lea_ix_en;
                cand_sb_idx = a1_r.lea_ix_idx;
                cand_sb_hi8 = 1'b0;
            end else begin
                cand_sb_gpr = is_xchg_rr_c ? cand_dst_gpr : sb_raw_gpr;
                cand_sb_idx = is_xchg_rr_c ? cand_dst_idx : sb_raw_idx;
                cand_sb_hi8 = is_xchg_rr_c ? cand_dst_hi8 : sb_raw_hi8;
            end
        end

        begin
            logic sec_use_mreg_c, sec_b8_c;
            sec_use_mreg_c    = (cand_uop_in.mem_op == MEM_RMW) || (cand_uop_in.op == OP_XADD_ALU);
            sec_b8_c          = (cand_sz == 2'd0);
            cand_sec_xchg_v   = (cand_uop_in.sec_op == SEC_XCHG_REG) && (sec_use_mreg_c || cand_sa_gpr);
            cand_sec_xchg_idx = sec_use_mreg_c ? (sec_b8_c ? {1'b0, cand_mar_in.reg_f[1:0]} : cand_mar_in.reg_f) : cand_sa_idx;
            cand_sec_xchg_hi8 = sec_use_mreg_c ? (sec_b8_c && cand_mar_in.reg_f[2]) : cand_sa_hi8;
        end
        if ((cand_uop_in.sec_op == SEC_PUSH) || (cand_uop_in.mem_op == MEM_PUSH)) begin
            cand_sp_delta   = -$signed({2'b00, cand_bytes});
            cand_e_sp_delta = -$signed({2'b00, cand_bytes});
        end else if ((cand_uop_in.mem_op == MEM_POP) && (cand_uop_in.sec_op != SEC_ESP_ADD_IMM) &&
                     !(cand_dst_gpr && (cand_dst_idx == 3'd4))) begin
            cand_sp_delta   = $signed({2'b00, cand_bytes});
            cand_e_sp_delta = $signed({2'b00, cand_bytes});
        end else if (!use_ms_cand && (a1_r.sp_delta_raw != 6'sd0)) begin
            cand_sp_delta   = a1_r.sp_delta_raw;
            cand_e_sp_delta = a1_r.sp_delta_raw;
        end else begin
            cand_sp_delta   = 6'sd0;
            cand_e_sp_delta = (cand_uop_in.mem_op == MEM_POP) ? $signed({2'b00, cand_bytes}) : 6'sd0;
        end

        cand_sa_sel   = 3'd0;
        cand_sa_sub   = 3'd0;
        if (!cand_sa_gpr) begin
            case (cand_uop_in.src_a)
                REG_MEM_VAL:   cand_sa_sel = 3'd1;
                REG_T0, REG_T1, REG_T2, REG_T3: begin
                    cand_sa_sel = 3'd3;
                    cand_sa_sub = {1'b0, 2'(cand_uop_in.src_a - REG_T0)};
                end
                REG_TMPA:      begin cand_sa_sel = 3'd5; cand_sa_sub = 3'd0; end
                REG_TMP_SEL:   begin cand_sa_sel = 3'd5; cand_sa_sub = 3'd1; end
                default:       cand_sa_sel = 3'd2;
            endcase
        end

        cand_sb_sel   = 2'd0;
        cand_sb_sub   = 3'd0;
        if (!cand_sb_gpr) begin
            case (cand_uop_in.src_b)
                REG_MEM_VAL:    cand_sb_sel = 2'd2;
                REG_T0:         begin cand_sb_sel = 2'd3; cand_sb_sub = 3'd0; end
                REG_T1:         begin cand_sb_sel = 2'd3; cand_sb_sub = 3'd1; end
                REG_ASZ_STRIDE: begin cand_sb_sel = 2'd3; cand_sb_sub = 3'd3; end
                default:        cand_sb_sel = 2'd1;
            endcase
        end

        cand_fsh_shxd    = (cand_uop_in.op == OP_SHLD) || (cand_uop_in.op == OP_SHRD);
        cand_fsh_rot     = !cand_fsh_shxd && !cand_mar_in.reg_f[2];
        cand_fsh_right   = cand_fsh_shxd ? (cand_uop_in.op == OP_SHRD) : cand_mar_in.reg_f[0];
        cand_fsh_sar     = !cand_fsh_shxd && (cand_mar_in.reg_f == 3'd7);
        cand_fsh_use_cl  = cand_fsh_shxd ? cand_mar_in.opcode[0]
                                         : !((cand_uop_in.src_b == REG_IMM_MAR) || (cand_uop_in.src_b == REG_IMM_UOP));
        cand_fsh_imm_cnt = (cand_fsh_shxd || (cand_uop_in.src_b == REG_IMM_MAR))
                         ? cand_mar_in.imm[4:0] : cand_uop_in.imm15[4:0];
        begin
            logic [4:0] cand_rot_cnt_c;
            logic       cand_fsh_rcl_rcr_c;
            cand_fsh_rcl_rcr_c = !cand_fsh_shxd && (cand_mar_in.reg_f[2:1] == 2'b01);
            cand_rot_cnt_c     = (cand_sz == 2'd0) ? {2'b00, cand_fsh_imm_cnt[2:0]} :
                                 (cand_sz == 2'd1) ? {1'b0,  cand_fsh_imm_cnt[3:0]} : cand_fsh_imm_cnt;
            cand_is_fast_shxd  = cand_sa_gpr && (cand_sz == 2'd2) && !cand_is_load_mem && !cand_is_store_mem &&
                                 cand_fsh_shxd && (cand_uop_in.flag_ctl != FLG_NONE) &&
                                 (cand_fsh_use_cl || (cand_fsh_imm_cnt != 5'd0));
            cand_is_fast_shift = (cand_sa_gpr && (cand_sz != 2'd3) && !cand_sa_hi8 && !cand_is_load_mem && !cand_is_store_mem &&
                                  (cand_uop_in.op == OP_SHIFT_MAR) && (cand_uop_in.flag_ctl == FLG_SHIFT) &&
                                  ((!cand_fsh_use_cl && (cand_fsh_imm_cnt != 5'd0) &&
                                    (cand_mar_in.reg_f[2] ||
                                     ((cand_mar_in.reg_f[2:1] == 2'b00) && (cand_rot_cnt_c != 5'd0)) ||
                                     (cand_fsh_rcl_rcr_c && (cand_fsh_imm_cnt == 5'd1)))) ||
                                   (cand_fsh_use_cl && cand_mar_in.reg_f[2])));
            cand_dec.fsh_rcl_rcr = cand_fsh_rcl_rcr_c;
        end
        cand_is_eu2_op     = !cand_is_fast_shift && !cand_is_fast_shxd && (
                             (cand_uop_in.op == OP_SHIFT_MAR) || (cand_uop_in.op == OP_SHL)  ||
                             (cand_uop_in.op == OP_SHR)       || (cand_uop_in.op == OP_SAR)  ||
                             (cand_uop_in.op == OP_SHLD)      || (cand_uop_in.op == OP_SHRD) ||
                             (cand_uop_in.op == OP_MUL)       || (cand_uop_in.op == OP_IMUL) ||
                             (cand_uop_in.op == OP_DIV)       || (cand_uop_in.op == OP_IDIV) ||
                             (cand_uop_in.op == OP_BSF)       || (cand_uop_in.op == OP_BSR)  ||
                             (cand_uop_in.op == OP_CMPXCHG_STEP));
        cand_is_multi_ex   = cand_is_eu2_op || cand_is_x87_op || cand_is_pm_op || cand_is_aam_op || cand_is_wbinvd;
        if (!cand_fsh_right) begin
            cand_fsh_hi_sel = 2'd1;
            cand_fsh_lo_sel = cand_fsh_shxd ? 2'd3 : (cand_fsh_rot && !cand_dec.fsh_rcl_rcr ? 2'd1 : 2'd0);
        end else begin
            cand_fsh_hi_sel = cand_fsh_shxd ? 2'd3 : (cand_fsh_rot && !cand_dec.fsh_rcl_rcr ? 2'd1 : (cand_fsh_sar ? 2'd2 : 2'd0));
            cand_fsh_lo_sel = 2'd1;
        end

        cand_dec.sz              = cand_sz;
        cand_dec.wb_sz           = cand_wb_sz;
        cand_dec.sa_sz           = cand_sa_sz;
        cand_dec.sa_gpr          = cand_sa_gpr;
        cand_dec.sa_mem          = (cand_uop_in.src_a == REG_MEM_VAL);
        cand_dec.sa_meip         = (cand_uop_in.src_a == REG_MACRO_EIP);
        cand_dec.sa_hi8          = cand_sa_hi8;
        cand_dec.sa_sel          = cand_sa_sel;
        cand_dec.sa_sub          = cand_sa_sub;
        cand_dec.sb_hi8          = cand_sb_hi8;
        cand_dec.sb_idx          = cand_sb_idx;
        cand_dec.sb_sub          = cand_sb_sub;
        cand_dec.sb_sel          = cand_sb_sel;
        cand_dec.bytes           = cand_bytes;
        cand_dec.is_x87_prep_st  = cand_is_x87_prep_st;
        cand_dec.x87_is_cmd_reg  = cand_x87_is_cmd_reg;
        cand_dec.x87_is_pop      = cand_x87_is_pop;
        cand_dec.x87_is_fnstsw   = cand_x87_is_fnstsw;
        cand_dec.x87_is_m32      = cand_x87_is_m32;
        cand_dec.x87_is_st32     = cand_x87_is_st32;
        cand_dec.x87_nonwaiting  = cand_x87_nonwaiting;
        cand_dec.x87_updates_ptrs= cand_x87_updates_ptrs;
        cand_dec.x87_has_mem     = (cand_uop_in.mem_op != MEM_NONE);
        begin
            logic [10:0] c_fop;
            logic  [2:0] c_op3, c_reg3;
            logic  [7:0] c_mrm;
            c_fop  = (!cand_mar_in.pfx_0f && (cand_mar_in.opcode[7:3] == 5'b11011))
                   ? {cand_mar_in.opcode[2:0], cand_mar_in.mod, cand_mar_in.reg_f, cand_mar_in.rm} : 11'd0;
            c_op3  = c_fop[10:8];
            c_mrm  = c_fop[7:0];
            c_reg3 = c_mrm[5:3];
            if (c_mrm[7:6] != 2'b11)                                                                    cand_dec.x87_qkind = 3'd0;
            else if (((c_op3 == 3'd1) || (c_op3 == 3'd5) || (c_op3 == 3'd7)) && (c_reg3 == 3'd1))       cand_dec.x87_qkind = 3'd1;
            else if ((c_op3 == 3'd1 && c_mrm == 8'hD0) || (c_op3 == 3'd3 && (c_mrm == 8'hE0 || c_mrm == 8'hE1 || c_mrm == 8'hE4)))
                                                                                                        cand_dec.x87_qkind = 3'd2;
            else if (c_op3 == 3'd1 && c_mrm == 8'hF7)                                                   cand_dec.x87_qkind = 3'd3;
            else if (c_op3 == 3'd1 && c_mrm == 8'hF6)                                                   cand_dec.x87_qkind = 3'd4;
            else if (c_op3 == 3'd5 && c_reg3 == 3'd0)                                                   cand_dec.x87_qkind = 3'd5;
            else if (c_op3 == 3'd7 && c_reg3 == 3'd0)                                                   cand_dec.x87_qkind = 3'd6;
            else if (c_op3 == 3'd3 && c_mrm == 8'hE2)                                                   cand_dec.x87_qkind = 3'd7;
            else                                                                                        cand_dec.x87_qkind = 3'd0;
        end
        cand_dec.wb_non_ptr_mask = cand_wb_non_ptr_mask;
        cand_dec.sec_xchg_v      = cand_sec_xchg_v;
        cand_dec.sec_xchg_idx    = cand_sec_xchg_idx;
        cand_dec.sec_xchg_hi8    = cand_sec_xchg_hi8;
        cand_dec.is_mul_edx      = (cand_uop_in.op == OP_MUL || cand_uop_in.op == OP_IMUL) &&
                                   (cand_uop_in.dst == REG_EAX) && !cand_uop_in.imm15[0] && (cand_sz != 2'd0);
        cand_dec.dst_idx         = cand_dst_idx;
        cand_dec.is_lea          = cand_is_lea;
        cand_dec.is_latch_wb     = (cand_is_latch_wb && !cand_io_perm_fast_w) ||
                                   ((cand_uop_in.op == OP_JCC_REL) && !(cs_limit_max_r || (!cand_mar_in.osz32 && cs_limit_ge64k_r)));
        cand_dec.is_fast_shift   = cand_is_fast_shift || cand_is_fast_shxd;
        cand_dec.is_eu2_op       = cand_is_eu2_op;
        cand_dec.eu2_run_ok      = cand_is_eu2_op && !cand_is_load_mem && (cand_uop_in.mem_op != MEM_RMW);
        cand_dec.is_x87_op       = cand_is_x87_op;
        cand_dec.is_pm_op        = cand_is_pm_op;
        cand_dec.is_aam_op       = cand_is_aam_op;
        cand_dec.is_wbinvd       = cand_is_wbinvd;
        cand_dec.is_multi_ex     = cand_is_multi_ex;
        cand_dec.has_sec_wr      = cand_has_sec_wr;
        cand_dec.is_br_op        = cand_is_br_op;
        cand_dec.seg_or_sys_op   = cand_seg_or_sys_op;
        cand_dec.jcc_dec_ecx_base= (cand_uop_in.sec_op == SEC_DEC_ECX) ||
                                   ((cand_uop_in.op == OP_DEC) && (cand_uop_in.dst == REG_ECX));
        cand_dec.sec_is_st_ea    = (cand_uop_in.sec_op == SEC_ST_EDI) && (cand_uop_in.mem_op == MEM_POP);
        cand_dec.sec_is_st_edi   = (cand_uop_in.sec_op == SEC_ST_EDI) && (cand_uop_in.mem_op != MEM_POP);
        cand_dec.is_flags_ctl    = (cand_uop_in.op == OP_FLAGS_CTL);
        cand_dec.is_mov_to_dr    = (cand_uop_in.op == OP_SYS_OP) && (cand_uop_in.imm15 == SYS_MOV_TO_DR);
        cand_dec.ucond_is_ecx    = (cand_uop_in.ucond == UCOND_ECX_Z)     ||
                                   (cand_uop_in.ucond == UCOND_ECX_NZ)    ||
                                   (cand_uop_in.ucond == UCOND_REP_CONT)  ||
                                   (cand_uop_in.ucond == UCOND_REP_STOP)  ||
                                   (cand_uop_in.ucond == UCOND_REPZ_CONT);
        cand_dec.ucond_ecx_mode  = (cand_uop_in.ucond == UCOND_ECX_Z)     ? 3'd0 :
                                   (cand_uop_in.ucond == UCOND_ECX_NZ)    ? 3'd1 :
                                   (cand_uop_in.ucond == UCOND_REP_CONT)  ? 3'd2 :
                                   (cand_uop_in.ucond == UCOND_REPZ_CONT) ? 3'd4 : 3'd3;
        cand_dec.br_is_rel_ok    = (cand_uop_in.op == OP_JMP_REL) || (cand_uop_in.op == OP_CALL_REL) || (cand_uop_in.op == OP_JCC_REL);
        cand_dec.br_is_pri_ok    = (cand_uop_in.op == OP_JMP_NEAR_ABS) || (cand_uop_in.op == OP_CALL_NEAR_ABS) ||
                                   (cand_uop_in.op == OP_RET_NEAR) || (cand_uop_in.op == OP_LOOP);
        cand_dec.br_is_jcc_rel   = (cand_uop_in.op == OP_JCC_REL);
        cand_dec.br_is_ret_near  = (cand_uop_in.op == OP_RET_NEAR);
        begin
            logic cand_is_only_st_c, cand_run_elig_c;
            cand_is_only_st_c        = (cand_uop_in.mem_op == MEM_STORE) || (cand_uop_in.mem_op == MEM_PUSH) || (cand_uop_in.mem_op == MEM_STORE_SYS);
            cand_run_elig_c          = (cand_uop_in.eu_sel != EU_X87) && !cand_is_load_mem &&
                                       (cand_uop_in.mem_op != MEM_RMW) && (cand_uop_in.mem_op != MEM_PROBE_W) &&
                                       (cand_uop_in.mem_op != MEM_IO_RD) && (cand_uop_in.mem_op != MEM_IO_WR) &&
                                       !cand_is_multi_ex && !cand_dec.is_latch_wb && !cand_has_sec_wr;
            cand_dec.run_fast_ret_nost  = cand_run_elig_c && !cand_is_only_st_c;
            cand_dec.run_fast_ret_st    = cand_run_elig_c &&  cand_is_only_st_c;
            cand_dec.core_fast_ret_nost = cand_is_pure_load ||
                                          (!cand_is_multi_ex && !cand_dec.is_latch_wb && !cand_has_sec_wr && !cand_is_store_mem);
            cand_dec.core_fast_ret_st   = !cand_is_pure_load &&
                                          !cand_is_multi_ex && !cand_dec.is_latch_wb && !cand_has_sec_wr && cand_is_store_mem;
        end
        cand_dec.fast_use_alu    = !cand_is_pure_load && (cand_uop_in.op != OP_MOV) && (cand_uop_in.op != OP_LEAVE) &&
                                   (cand_uop_in.op != OP_LEA) && (cand_uop_in.op != OP_EA_CALC) && (cand_uop_in.op != OP_SETCC);
        cand_dec.fast_nonalu_sel = (cand_is_pure_load || (cand_uop_in.op == OP_LEAVE))         ? 2'd0 :
                                   (cand_uop_in.op == OP_MOV || cand_uop_in.op == OP_BOUND)    ? 2'd1 :
                                   (cand_uop_in.op == OP_LEA || cand_uop_in.op == OP_EA_CALC)  ? 2'd2 : 2'd3;
        case (cand_uop_in.op)
            OP_ADD, OP_OR, OP_ADC, OP_SBB,
            OP_AND, OP_SUB, OP_XOR, OP_CMP, OP_MAR_ALU, OP_TEST,
            OP_INC, OP_DEC, OP_NOT, OP_NEG,
            OP_MOVZX8, OP_MOVSX8, OP_MOVZX16, OP_MOVSX16,
            OP_CBW_CWDE, OP_CWD_CDQ, OP_BSWAP, OP_XADD_ALU: cand_dec.is_alu_op = 1'b1;
            default:                                        cand_dec.is_alu_op = 1'b0;
        endcase
        case (cand_uop_in.op)
            OP_FLAGS_CTL, OP_DTBL_OP, OP_SYS_OP: cand_dec.latch_res_sel = 3'd1;
            OP_BCD:                              cand_dec.latch_res_sel = 3'd2;
            OP_BT_EA:                            cand_dec.latch_res_sel = 3'd3;
            OP_CALL_REL, OP_CALL_NEAR_ABS:       cand_dec.latch_res_sel = 3'd5;
            OP_BT, OP_BTS, OP_BTR, OP_BTC:       cand_dec.latch_res_sel = 3'd7;
            default:                             cand_dec.latch_res_sel = 3'd0;
        endcase
        // Pre-encoded 4-bit cold_sys_sel (eliminates ex_uop.imm15 -> Decoder3 -> cold_sys_res_c -> pri_res_r!).
        cand_dec.cold_sys_sel = 4'd15;
        if (cand_uop_in.op == OP_FLAGS_CTL) begin
            cand_dec.cold_sys_sel = (cand_uop_in.imm15[3:0] == FCTL_LAHF[3:0]) ? 4'd13 : 4'd14;
        end else if (cand_uop_in.op == OP_DTBL_OP) begin
            case (cand_uop_in.imm15[2:0])
                DTBL_SGDT_BAS[2:0]: cand_dec.cold_sys_sel = 4'd9;
                DTBL_SGDT_LIM[2:0]: cand_dec.cold_sys_sel = 4'd10;
                DTBL_SIDT_BAS[2:0]: cand_dec.cold_sys_sel = 4'd11;
                default:            cand_dec.cold_sys_sel = 4'd12;
            endcase
        end else if (cand_uop_in.op == OP_SYS_OP) begin
            if (cand_uop_in.imm15[4:0] == SYS_MOV_FROM_CR[4:0]) begin
                cand_dec.cold_sys_sel = (cand_mar_in.reg_f == 3'd0) ? 4'd6 :
                                        (cand_mar_in.reg_f == 3'd2) ? 4'd7 : 4'd8;
            end else if (cand_uop_in.imm15[4:0] == SYS_MOV_FROM_DR[4:0]) begin
                case (cand_mar_in.reg_f)
                    3'd0:       cand_dec.cold_sys_sel = 4'd0;
                    3'd1:       cand_dec.cold_sys_sel = 4'd1;
                    3'd2:       cand_dec.cold_sys_sel = 4'd2;
                    3'd3:       cand_dec.cold_sys_sel = 4'd3;
                    3'd4, 3'd6: cand_dec.cold_sys_sel = 4'd4;
                    default:    cand_dec.cold_sys_sel = 4'd5;
                endcase
            end else begin
                cand_dec.cold_sys_sel = 4'd15;
            end
        end
        cand_dec.fsh_cnt_one     = (cand_fsh_imm_cnt == 5'd1);
        cand_dec.fsh_right       = cand_fsh_right;
        cand_dec.fsh_rot         = cand_fsh_rot;
        cand_dec.fsh_shxd        = cand_fsh_shxd;
        cand_dec.fsh_sar         = cand_fsh_sar;
        cand_dec.fsh_use_cl      = cand_fsh_use_cl;
        cand_dec.lea_scale       = a1_r.lea_scale;
        cand_dec.lea_bs_en       = a1_r.lea_bs_en;
        cand_dec.lea_ix_en       = a1_r.lea_ix_en;
        begin
            logic [4:0] cand_eff_imm_cnt_c;
            logic [5:0] cand_fsh_width_c;
            cand_eff_imm_cnt_c   = (cand_fsh_rot && !cand_dec.fsh_rcl_rcr)
                                 ? ((cand_sz == 2'd0) ? {2'b00, cand_fsh_imm_cnt[2:0]} :
                                    (cand_sz == 2'd1) ? {1'b0,  cand_fsh_imm_cnt[3:0]} : cand_fsh_imm_cnt)
                                 : cand_fsh_imm_cnt;
            cand_dec.fsh_imm_rcnt = cand_fsh_right ? cand_eff_imm_cnt_c : (5'd0 - cand_eff_imm_cnt_c);
            cand_dec.fsh_hi_sel   = cand_fsh_hi_sel;
            cand_dec.fsh_lo_sel   = cand_fsh_lo_sel;
            cand_dec.fsh_lo_hi8   = (cand_fsh_lo_sel == 2'd1) && (cand_sz != 2'd0);
            cand_dec.fsh_lo_hi16  = (cand_fsh_lo_sel == 2'd1) && (cand_sz == 2'd2);
            cand_fsh_width_c     = (cand_sz == 2'd0) ? 6'd8 : ((cand_sz == 2'd1) ? 6'd16 : 6'd32);
            cand_dec.fsh_cf_zero = !cand_fsh_sar && !cand_fsh_rot && ({1'b0, cand_eff_imm_cnt_c} > cand_fsh_width_c);
            cand_dec.fsh_cf_idx  = (cand_fsh_sar && ({1'b0, cand_eff_imm_cnt_c} > cand_fsh_width_c))
                                 ? ((cand_sz == 2'd0) ? 5'd7 : 5'd15)
                                 : (cand_fsh_right ? 5'(cand_eff_imm_cnt_c - 5'd1)
                                                   : 5'(cand_fsh_width_c[4:0] - cand_eff_imm_cnt_c));
        end
        cand_dec.fast_st_is_sb   = (cand_uop_in.mem_op == MEM_RMW) && (cand_uop_in.sec_op == SEC_XCHG_REG);
        cand_dec.fast_st_is_call = (cand_uop_in.op == OP_CALL_REL);
        cand_dec.fast_st_is_setcc= (cand_uop_in.op == OP_SETCC);
        cand_dec.eff_op          = cand_eff_op;
        cand_dec.alu_is_sub      = cand_alu_is_sub;
        cand_dec.alu_use_cf      = cand_alu_use_cf;
        case (cand_eff_op)
            OP_ADD, OP_ADC, OP_INC, OP_XADD_ALU,
            OP_SUB, OP_CMP, OP_SBB, OP_DEC, OP_NEG: cand_dec.alu_is_arith = 1'b1;
            default:                                cand_dec.alu_is_arith = 1'b0;
        endcase
        case (cand_eff_op)
            OP_MOV:           cand_dec.alu_na_sel = 4'd1;
            OP_OR:            cand_dec.alu_na_sel = 4'd2;
            OP_XOR:           cand_dec.alu_na_sel = 4'd3;
            OP_AND, OP_TEST:  cand_dec.alu_na_sel = 4'd4;
            OP_NOT:           cand_dec.alu_na_sel = 4'd5;
            OP_MOVZX8:        cand_dec.alu_na_sel = 4'd6;
            OP_MOVSX8:        cand_dec.alu_na_sel = 4'd7;
            OP_MOVZX16:       cand_dec.alu_na_sel = 4'd8;
            OP_MOVSX16:       cand_dec.alu_na_sel = 4'd9;
            OP_CBW_CWDE:      cand_dec.alu_na_sel = 4'd10;
            OP_BSWAP:         cand_dec.alu_na_sel = 4'd11;
            OP_CWD_CDQ:       cand_dec.alu_na_sel = 4'd12;
            default:          cand_dec.alu_na_sel = 4'd0;
        endcase
        case (cand_eff_op)
            OP_BTS:  cand_dec.bt_op = 2'd1;
            OP_BTR:  cand_dec.bt_op = 2'd2;
            OP_BTC:  cand_dec.bt_op = 2'd3;
            default: cand_dec.bt_op = 2'd0;
        endcase
        cand_dec.is_cmpxchg      = cand_is_cmpxchg;
        cand_dec.seg_lin         = cand_slin;
        cand_dec.eff_seg         = cand_sidx;
        cand_dec.is_load_mem     = cand_is_load_mem;
        cand_dec.is_store_mem    = cand_is_store_mem;
        cand_dec.is_only_st      = (cand_uop_in.mem_op == MEM_STORE) || (cand_uop_in.mem_op == MEM_PUSH) || (cand_uop_in.mem_op == MEM_STORE_SYS);
        cand_dec.is_rmw          = (cand_uop_in.mem_op == MEM_RMW);
        cand_dec.is_io_mem       = (cand_uop_in.mem_op == MEM_IO_RD) || (cand_uop_in.mem_op == MEM_IO_WR);
        cand_dec.is_probe_w      = (cand_uop_in.mem_op == MEM_PROBE_W);
        cand_dec.is_rsb_keep_br  = (cand_uop_in.op == OP_JCC_REL) || (cand_uop_in.op == OP_JMP_REL) ||
                                   (cand_uop_in.op == OP_JMP_NEAR_ABS) || (cand_uop_in.op == OP_LOOP);
        cand_dec.is_pure_load    = cand_is_pure_load;
        cand_dec.is_load_to_sec  = cand_is_load_mem && !cand_is_store_mem && !cand_is_multi_ex &&
                                   (cand_uop_in.flag_ctl == FLG_NONE) && (cand_uop_in.src_a == REG_MEM_VAL) &&
                                   (cand_uop_in.op == OP_MOV) &&
                                   ((cand_uop_in.sec_op == SEC_ST_EDI) || (cand_uop_in.sec_op == SEC_PUSH));
        cand_dec.dst_hi8         = cand_dst_hi8;
        cand_dec.load_fmt        = cand_load_fmt;
        cand_dec.mv_auth_fmt     = cand_is_pure_load ? cand_load_fmt :
                                   (cand_uop_in.mem_op == MEM_LOAD_ZEXT8)  ? 3'd1 :
                                   (cand_uop_in.mem_op == MEM_LOAD_SEXT8)  ? ((cand_sz == 2'd1) ? 3'd5 : 3'd2) :
                                   (cand_uop_in.mem_op == MEM_LOAD_ZEXT16) ? 3'd3 :
                                   (cand_uop_in.mem_op == MEM_LOAD_SEXT16) ? 3'd4 :
                                   (cand_uop_in.mem_op == MEM_POP)         ? ((cand_sz == 2'd1) ? 3'd3 : 3'd0) : 3'd0;
        cand_dec.mv_vipt_fmt     = ((cand_uop_in.mem_op == MEM_RMW) || cand_dec.is_load_to_sec) ? 3'd0 : cand_dec.mv_auth_fmt;
        cand_dec.adv_esi         = cand_aesi;
        cand_dec.adv_edi         = cand_aedi;
        cand_dec.modifies_esp    = use_ms_cand
                                 ? ((ms_uop_a.sec_op == SEC_PUSH) || (ms_uop_a.mem_op == MEM_PUSH) ||
                                    (ms_uop_a.mem_op == MEM_POP)  || (ms_uop_a.op == OP_LEAVE))
                                 : a1_r.modifies_esp;
        cand_dec.esp_mode        = (cand_uop_in.op == OP_LEAVE)                                       ? 2'd3 :
                                   (cand_uop_in.mem_op == MEM_POP)                                    ? 2'd2 :
                                   ((cand_uop_in.sec_op == SEC_PUSH) || (cand_uop_in.mem_op == MEM_PUSH)) ? 2'd1 : 2'd0;
        cand_dec.sp_step5        = (cand_dec.esp_mode == 2'd0) ? 5'd0 :
                                   (cand_dec.esp_mode == 2'd1) ? (5'd0 - {1'b0, cand_dec.bytes}) :
                                                                 {1'b0, cand_dec.bytes};
        cand_dec.is_ret_imm      = (cand_uop_in.mem_op == MEM_POP) && (cand_uop_in.sec_op == SEC_ESP_ADD_IMM);
    end

    // Single unified 32-bit macro constant m_r.const32 (non-branch macro-uops never use both sa_const & sb_const -> -32 FFs, -45 ALMs!):
    wire [2:0]  a2_sreg_idx_w = (a1_r.uop.src_a == REG_TR)   ? ZSEG_TR   :
                                (a1_r.uop.src_a == REG_LDTR) ? ZSEG_LDTR : a1_r.mar.sreg_idx;
    wire [15:0] a2_sreg_sel_k = segs[a2_sreg_idx_w].sel;
    wire        a2_const_is_sb_w = (a1_r.uop.src_b == REG_IMM_MAR) || (a1_r.uop.src_b == REG_IMM_UOP);
    logic [31:0] a2_const32_w;
    always_comb begin
        case (a1_r.uop.src_a)
            REG_MAR_SREG,
            REG_TR,
            REG_LDTR:     a2_const32_w = {16'd0, a2_sreg_sel_k};
            REG_IMM_MAR:  a2_const32_w = a1_r.mar.imm;
            REG_CR0:      a2_const32_w = CR0 | 32'h0000_0010;
            default: begin
                case (a1_r.uop.src_b)
                    REG_IMM_MAR: a2_const32_w = a1_r.mar.imm;
                    REG_IMM_UOP: a2_const32_w = {28'd0, a1_r.uop.imm15[3:0]};
                    default:     a2_const32_w = 32'd0;
                endcase
            end
        endcase
    end

    logic        ms_sa_gpr_w, ms_sb_gpr_w;
    logic [2:0]  ms_sa_idx_w, ms_sb_idx_w;
    logic        ms_sa_b8_w, ms_sb_b8_w;
    logic [31:0] ms_sa_const_w, ms_sb_const_w;
    always_comb begin
        logic [1:0] ms_op_sz_c, ms_op_sa_sz_c;
        logic       ms_op_sa_b8_c, ms_op_sb_b8_c;
        ms_op_sz_c    = resolve_sz_fn(ex_mar, segs[ZSEG_SS].flags[7], ms_uop_a.sz_mode);
        ms_op_sa_sz_c = ms_op_sz_c;
        if (ms_uop_a.op == OP_MOVZX8 || ms_uop_a.op == OP_MOVSX8)       ms_op_sa_sz_c = 2'd0;
        else if (ms_uop_a.op == OP_MOVZX16 || ms_uop_a.op == OP_MOVSX16) ms_op_sa_sz_c = 2'd1;
        else if ((ms_uop_a.op == OP_DIV || ms_uop_a.op == OP_IDIV) && (ms_op_sz_c == 2'd0)) ms_op_sa_sz_c = 2'd1;
        else if (ms_uop_a.mem_op == MEM_IO_RD || ms_uop_a.mem_op == MEM_IO_WR ||
                 (ms_uop_a.op == OP_SYS_OP && ms_uop_a.imm15 == SYS_IO_PERM_CHK)) ms_op_sa_sz_c = 2'd1;
        ms_op_sa_b8_c = (ms_op_sa_sz_c == 2'd0);
        ms_op_sb_b8_c = (ms_op_sz_c == 2'd0);
        ms_sa_b8_w    = ms_op_sa_b8_c;
        ms_sb_b8_w    = ms_op_sb_b8_c;

        case (ms_uop_a.src_a)
            REG_EAX, REG_ECX, REG_EDX, REG_EBX,
            REG_ESP, REG_EBP, REG_ESI, REG_EDI: begin
                ms_sa_gpr_w = 1'b1;
                ms_sa_idx_w = 3'(ms_uop_a.src_a - REG_EAX);
            end
            REG_MAR_RM: begin
                ms_sa_gpr_w = 1'b1;
                ms_sa_idx_w = ms_op_sa_b8_c ? {1'b0, ex_mar.rm[1:0]} : ex_mar.rm;
            end
            REG_MAR_REG: begin
                ms_sa_gpr_w = 1'b1;
                ms_sa_idx_w = ms_op_sa_b8_c ? {1'b0, ex_mar.reg_f[1:0]} : ex_mar.reg_f;
            end
            default: begin
                ms_sa_gpr_w = 1'b0;
                ms_sa_idx_w = 3'd0;
            end
        endcase

        case (ms_uop_a.src_b)
            REG_EAX:     begin ms_sb_gpr_w = 1'b1; ms_sb_idx_w = 3'd0; end
            REG_EDX:     begin ms_sb_gpr_w = 1'b1; ms_sb_idx_w = 3'd2; end
            REG_MAR_REG: begin ms_sb_gpr_w = 1'b1; ms_sb_idx_w = ms_op_sb_b8_c ? {1'b0, ex_mar.reg_f[1:0]} : ex_mar.reg_f; end
            default:     begin ms_sb_gpr_w = 1'b0; ms_sb_idx_w = 3'd0; end
        endcase

        case (ms_uop_a.src_a)
            REG_CS:        ms_sa_const_w = {16'd0, segs[ZSEG_CS].sel};
            REG_IMM_MAR:   ms_sa_const_w = ex_mar.imm;
            REG_IMM_MAR2:  ms_sa_const_w = {16'd0, ex_mar.imm2};
            REG_IMM_UOP:   ms_sa_const_w = {{17{ms_uop_a.imm15[14]}}, ms_uop_a.imm15};
            REG_NEXT_EIP:  ms_sa_const_w = (cs32_now_r || (ms_op_sa_sz_c == 2'd2))
                                         ? ex_next_eip_raw_r : {16'd0, ex_next_eip_raw_r[15:0]};
            REG_MACRO_EIP: ms_sa_const_w = macro_eip;
            REG_OSZ_BYTES: ms_sa_const_w = ex_mar.osz32 ? 32'd4 : 32'd2;
            default:       ms_sa_const_w = 32'd0;
        endcase

        case (ms_uop_a.src_b)
            REG_IMM_MAR:   ms_sb_const_w = ex_mar.imm;
            REG_IMM_UOP:   ms_sb_const_w = {{17{ms_uop_a.imm15[14]}}, ms_uop_a.imm15};
            REG_OSZ_BYTES: ms_sb_const_w = ex_mar.osz32 ? 32'd4 : 32'd2;
            default:       ms_sb_const_w = 32'd0;
        endcase
    end

    wire boundary_nmi = !single_step && !pause_req && nmi_pend_now && !nmi_blocked;
    wire boundary_irq = !single_step && !pause_req && intr && EFLAGS[EFL_BIT_IF] && !inhibit_irq;
    wire boundary_int = boundary_nmi || boundary_irq;

    // Stage-A2 Precomputed Segment Access & Single-DW Check for Stage M (dedicated 6:1 segs[a1_r.vseg_idx] -> kills -1.796ns!)
    logic        a2_m_seg_fault, a2_m_seg_herr, a2_m_single_dw, a2_m_same_page_8b, a2_m_same_page_split;
    logic [7:0]  a2_m_seg_vec;
    logic [15:0] a2_m_seg_err;
    logic [3:0]  a2_vipt_bytes_w;
    always_comb begin
        logic [1:0]  a2_sz_c;
        logic [3:0]  a2_bytes_c, a2_x87_sb_c;
        logic [10:0] a2_fop_c;
        logic        a2_is_x87_prep_c, a2_m_need_w, a2_m_sup;
        z486_seg_t   a2_vseg_c;
        logic [31:0] a2_vseg_lim_c;
        case (a1_r.vseg_idx)
            3'd0:    a2_vseg_c = segs[0];
            3'd1:    a2_vseg_c = segs[1];
            3'd2:    a2_vseg_c = segs[2];
            3'd4:    a2_vseg_c = segs[4];
            3'd5:    a2_vseg_c = segs[5];
            default: a2_vseg_c = segs[3];
        endcase
        a2_vseg_lim_c    = z486_seg_byte_limit(a2_vseg_c);
        a2_sz_c          = resolve_sz_fn(a1_r.mar, segs[ZSEG_SS].flags[7], a1_r.uop.sz_mode);
        a2_bytes_c       = 4'd1 << a2_sz_c;
        a2_fop_c         = (!a1_r.mar.pfx_0f && (a1_r.mar.opcode[7:3] == 5'b11011))
                         ? {a1_r.mar.opcode[2:0], a1_r.mar.mod, a1_r.mar.reg_f, a1_r.mar.rm} : 11'd0;
        a2_is_x87_prep_c = (a1_r.uop.op == OP_X87_DISPATCH) && (a1_r.uop.imm15 == X87_PREP_STORE);
        a2_x87_sb_c      = (a2_fop_c[10:8] == 3'd7 && (a2_fop_c[5:3] == 3'd2 || a2_fop_c[5:3] == 3'd3)) ? 4'd2 :
                           (a2_fop_c[10:8] == 3'd1 || (a2_fop_c[10:8] == 3'd3 && a2_fop_c[5:3] != 3'd7)) ? 4'd4 : 4'd8;
        a2_vipt_bytes_w  = a2_is_x87_prep_c ? a2_x87_sb_c :
                           (a1_r.uop.mem_op == MEM_LOAD_ZEXT8  || a1_r.uop.mem_op == MEM_LOAD_SEXT8)  ? 4'd1 :
                           (a1_r.uop.mem_op == MEM_LOAD_ZEXT16 || a1_r.uop.mem_op == MEM_LOAD_SEXT16) ? 4'd2 :
                           a2_bytes_c;
        a2_m_need_w    = (a1_r.uop.mem_op == MEM_STORE) || (a1_r.uop.mem_op == MEM_RMW) ||
                         (a1_r.uop.mem_op == MEM_PUSH)  || (a1_r.uop.mem_op == MEM_STORE_SYS) ||
                         a2_is_x87_prep_c;
        a2_m_sup       = (a1_r.uop.mem_op == MEM_LOAD_SYS) || (a1_r.uop.mem_op == MEM_STORE_SYS);
        a2_m_same_page_8b = a2_vipt_bytes_w[3] && !a2_is_x87_prep_c &&
                            !(a2_lin_w[11:3] == 9'h1FF && a2_lin_w[2:0] != 3'd0);
        a2_m_single_dw = a2_vipt_bytes_w[3]
                       ? (a2_m_same_page_8b && (a2_lin_w[1:0] == 2'b00) &&
                          (a2_m_need_w || (a2_lin_w[5:2] != 4'b1111)))
                       : ((a2_m_need_w ? 1'b0 : (a2_lin_w[5:2] != 4'b1111)) ||
                          (({1'b0, a2_lin_w[1:0]} + {1'b0, a2_vipt_bytes_w[2:0]}) <= 4'd4));
        a2_m_same_page_split = a2_m_need_w && !a2_vipt_bytes_w[3] && !a2_m_single_dw &&
                               (a2_lin_w[11:2] != 10'h3FF);
        check_segment_access(
            a2_slin_w, a1_r.vseg_idx,
            a2_vseg_c.sel[15:2], a2_vseg_c.flags, a2_vseg_lim_c,
            a2_lin_w[1:0], a2_off_w, a2_vipt_bytes_w, a2_m_need_w, a2_m_sup,
            pe, pe && vm, cpl, CR0[18], EFLAGS[EFL_BIT_AC],
            a2_m_seg_fault, a2_m_seg_vec, a2_m_seg_herr, a2_m_seg_err
        );
    end

    // Stage-M TLB + Pure-FF Segment check outputs (0 m_r.mem_off -> 33b add/cmp round-trip through mmu_inst!)
    wire         m_raw_seg_fault    = m_uses_vipt_w && m_r.seg_fault;
    wire         m_raw_rd_tlb_ok    = !m_raw_seg_fault && m_r.single_dw && vipt_rd_tlb_ok_w;
    wire         m_raw_st_split     = !dr7_any_data_w && !m_raw_seg_fault && m_r.same_page_split && vipt_wr_tlb_ok_w &&
                                      m_r.dec.is_only_st && !m_r.dec.has_sec_wr && !m_r.dec.x87_is_st32 && !m_r.dec.is_br_op;
    wire         m_raw_st_any_ok    = (!m_raw_seg_fault && m_r.single_dw && vipt_wr_tlb_ok_w) || m_raw_st_split;
    wire         m_raw_probe_ok     = !dr7_any_data_w && !m_raw_seg_fault && m_r.single_dw && vipt_wr_tlb_ok_w;
    wire         m_raw_is_vga       = vipt_is_vga_w;
    wire [31:0]  m_raw_phys         = vipt_phys_w;

    wire         m_is_ld_or_rmw    = m_r.dec.is_load_mem || m_is_rmw_w;

    // Stage-M L1D finalize + 0-bubble E->M & W->M store-to-load forward (PUSH+POP, CALL+RET, RMW->load, MOV [m],r -> MOV r,[m]):
    wire [3:0]   e_st_be_lo_w      = (cur_rep_bytes == 4'd1) ? (4'h1 << e_phys_r[1:0]) :
                                     (cur_rep_bytes == 4'd2) ? (4'h3 << e_phys_r[1:0]) :
                                                               (4'hF << e_phys_r[1:0]);
    wire [3:0]   e_st_be_w         = e_st_split_hi_r ? e_split_hi_be_r : e_st_be_lo_w;
    logic [31:0] split_hi_data_c;
    logic  [3:0] split_hi_be_c;
    always_comb begin
        // m_raw_st_split is strictly is_only_st (never RMW), so split_hi_data_c always reads e_pre_st_wdata_w
        // (severs alu_res_c -> 3-way byte-shift -> pri_res_r -5.22ns!)
        case (e_phys_r[1:0])
            2'd1: begin
                split_hi_data_c = {24'd0, e_pre_st_wdata_w[31:24]};
                split_hi_be_c   = 4'b0001;
            end
            2'd2: begin
                split_hi_data_c = {16'd0, e_pre_st_wdata_w[31:16]};
                split_hi_be_c   = 4'b0011;
            end
            default: begin
                split_hi_data_c = {8'd0,  e_pre_st_wdata_w[31:8]};
                split_hi_be_c   = cur_rep_bytes[1] ? 4'b0001 : 4'b0111;
            end
        endcase
    end
    wire         e_st_m_conflict_w = e_pre_st_commit_now &&
                                     ((m_r.res_be == 4'h0) || (m_mem_lin_r[11:2] == e_phys_r[11:2]));
    wire         ws_st_m_conflict_w = ws_valid_r &&
                                     ((m_r.res_be == 4'h0) || (m_mem_lin_r[11:2] == ws_phys_r[11:2]));
    wire         e_st_uma_prot_w   = (PROTECT_UMA_ROM != 0) && (e_phys_r[31:18] == 14'h0003);
    wire         e_st_sh_mbx_w     = (ENABLE_SHARED_MAILBOX != 0) && (e_phys_r[31:13] == 19'h67);
    wire         e_st_dev_mmio_w   = (ENABLE_DEVICE_MMIO != 0) && device_mmio_enable;
    wire         m_vipt_can_res_w  = m_is_ld_or_rmw && !m_raw_seg_fault && m_r.single_dw &&
                                     vipt_ram_rd_ok_w && !dr7_any_data_w;
    // Algebraic 1-LUT byte-coverage check (m_mem_lin_r[11:0]==e_phys_r[11:0] guarantees same start byte -> cuts 4 LUTs off mem_val_r!)
    wire         e_st_covers_m_w   = !m_r.vipt_bytes[2]
                                   ? (!m_r.vipt_bytes[1] || !ex_dec_r.bytes[0])
                                   : (ex_dec_r.bytes[3] || ex_dec_r.bytes[2] || rep_dw2_r);
    // Data-mux STLF match omits m_vipt_can_res_w and redundant !m_raw_is_vga (!e_is_vga_r/!ws_is_vga_r + phys equality already
    // guarantees non-VGA -> severs ex_tlb_vpn_r -> fast_e_hit_k -> vipt_is_vga_out -> mem_val_r -2.5ns!)
    wire         e_st_m_data_ok_w  = !e_res_valid_r && e_pre_st_commit_now && !e_is_vga_r &&
                                     !e_st_split_r && !e_st_split_hi_r &&
                                     !cache_off_req && !cache_off_sim &&
                                     !e_st_uma_prot_w && !e_st_sh_mbx_w && !e_st_dev_mmio_w &&
                                     m_is_ld_or_rmw && m_r.single_dw && (m_r.res_be != 4'h0) &&
                                     (m_mem_lin_r[11:0] == e_phys_r[11:0]) &&
                                     e_st_covers_m_w &&
                                     (dcache_vipt_resolve_phys_addr_raw[31:12] == e_phys_r[31:12]);
    wire         ws_st_m_data_ok_w = !e_res_valid_r && ws_valid_r && !e_st_m_conflict_w && !ws_is_vga_r &&
                                     !cache_off_req && !cache_off_sim && !ws_prot_or_mmio_r &&
                                     m_is_ld_or_rmw && m_r.single_dw && (m_r.res_be != 4'h0) &&
                                     (m_mem_lin_r[11:0] == ws_phys_r[11:0]) &&
                                     ((m_r.res_be & ~ws_be_r) == 4'h0) &&
                                     (dcache_vipt_resolve_phys_addr_raw[31:12] == ws_phys_r[31:12]);
    wire         e_st_m_exact_w    = m_vipt_can_res_w && e_st_m_data_ok_w;
    wire         e_to_m_stlf_ok_w    = e_st_m_exact_w && !e_st_rmw_alu_w;
    wire         e_rmw_to_m_ws_fwd_w = e_st_m_exact_w &&  e_st_rmw_alu_w && !m_r.dec.is_load_to_sec;
    wire         ws_to_m_stlf_ok_w = m_vipt_can_res_w && ws_st_m_data_ok_w;
    wire         m_vipt_l1_hit_w   = m_vipt_can_res_w && !e_res_valid_r && m_ld_pr_ok_r &&
                                     !e_st_m_conflict_w && !ws_st_m_conflict_w && ex_vipt_hit;
    wire         m_ld_hit_eff_w    = e_to_m_stlf_ok_w || ws_to_m_stlf_ok_w || m_vipt_l1_hit_w;
    wire         m_ld_retry_eff_w  = m_vipt_can_res_w && !m_ld_hit_eff_w &&
                                     (e_res_valid_r || !m_ld_pr_ok_r || e_st_m_conflict_w || ws_st_m_conflict_w || dcache_vipt_resolve_retry);

    // Pure-FF M->E chaining split into store-free (chain_ret_nost_ff_c / chain_ret_nost_nosq_c) vs store-gated (chain_ret_st_nosq_c):
    // Keep w_fused_misp_w OFF speculative frontend/preread controls (d2_vipt_preread, d2_vipt_s_k, iq_to_a1_raw_w, skid_valid)
    // and keep mmu_auth_done/mmu_auth_fault OFF m_wants_pr_w -> d2_vipt_s_k -> dcache M10K (kills Seed 04 -5.301ns with 0% Doom IPC loss!)
    logic chain_ret_nost_ff_c, chain_ret_st_nosq_c;
    always_comb begin
        chain_ret_nost_ff_c = 1'b0;
        chain_ret_st_nosq_c = 1'b0;
        case (ex_state)
            EX_RUN: begin
                if (ex_x87_reg_ok_r || ex_x87_fnstsw_ok_r || cur_is_fast_shift || ex_dec_r.run_fast_ret_nost ||
                    (e_m_ld_hit_r && (ex_x87_fast_m32_ok_r || ex_dec_r.core_fast_ret_nost))) begin
                    chain_ret_nost_ff_c = 1'b1;
                end else if (ex_dec_r.run_fast_ret_st || (e_m_ld_hit_r && ex_dec_r.core_fast_ret_st)) begin
                    chain_ret_st_nosq_c = e_vipt_ok && !e_seg_fault_r && !e_st_split_r;
                end
            end
            EX_AUTH_RD:   chain_ret_nost_ff_c = 1'b0;
            EX_EXEC_CORE: begin
                chain_ret_nost_ff_c = ex_x87_fast_m32_ok_r || ex_dec_r.core_fast_ret_nost;
                chain_ret_st_nosq_c = !chain_ret_nost_ff_c && ex_dec_r.core_fast_ret_st && e_vipt_ok && !e_seg_fault_r && !e_st_split_r;
            end
            EX_AAM_DIV:   chain_ret_nost_ff_c = 1'b0;
            // Local deterministic 2-bit MUL/IMUL countdown keeps 0-bubble IMUL chaining while severing eu2_done -> z486!
            EX_SIDE_WAIT: chain_ret_nost_ff_c = (ex_side_mul_cnt_r == 2'd1) && !cur_is_store_mem;
            EX_X87_WAIT:  chain_ret_nost_ff_c = 1'b0;
            EX_PRI_WR: begin
                if (!pri_fault_r && !pri_abs_chk_r && !ex_has_sec_wr_r && !cur_is_x87_st64) begin
                    if (!cur_is_store_mem) chain_ret_nost_ff_c = 1'b1;
                    else                   chain_ret_st_nosq_c = e_vipt_ok && !e_seg_fault_r && !e_st_split_r;
                end
            end
            EX_SEC_WR:    chain_ret_st_nosq_c = e_vipt_ok && !e_seg_fault_r && !e_st_split_r;
            default: ;
        endcase
        if (smc_squash_r) begin
            chain_ret_nost_ff_c = 1'b0;
            chain_ret_st_nosq_c = 1'b0;
        end
    end
    wire chain_ret_nost_auth_c = !smc_squash_r && (ex_state == EX_AUTH_RD) &&
                                 mmu_auth_done && !mmu_auth_fault && cur_is_pure_load && (ex_load_fmt_r == 3'd0) && ex_uop.uop_end;
    wire chain_ret_nost_nosq_c = chain_ret_nost_ff_c || chain_ret_nost_auth_c;
    wire chain_ret_nost_c   = chain_ret_nost_nosq_c;
    wire chain_ret_st_c     = chain_ret_st_nosq_c;
    wire chain_ret_fire_pre = chain_ret_nost_c || (chain_ret_st_c && e_pre_st_hit_w);

    wire chain_env_slow_k = !ex_flush_pipe_r && !halted && !throttle_hold && !single_step &&
                             !EFLAGS[EFL_BIT_TF] && !inhibit_irq && !inhibit_tf && !nmi_pend_now &&
                             !(intr && EFLAGS[EFL_BIT_IF]) && !smc_pending_r &&
                             !ex_need_cs_flush_r && !branched_this_insn && !trap_armed && !dbg_data_trap_hit;
    wire chain_env_ok       = chain_env_slow_k && (!ex_pred_taken || br_rel_pred_hit);
    wire idle_env_nosq_ok   = !smc_squash_r && (ex_state == EX_IDLE) && !ex_flush_pipe_r && !halted &&
                              !throttle_hold && !(single_step && dbg_first_done) && !boundary_int;
    wire idle_env_ok        = idle_env_nosq_ok;
    wire e_chain_common_c   = ex_uop.uop_end && chain_env_ok && !cur_blocks_chain;
    wire e_can_chain_nost_pr_c   = chain_ret_nost_ff_c   && e_chain_common_c;
    wire e_can_chain_nost_nosq_c = chain_ret_nost_nosq_c && e_chain_common_c;
    wire e_can_chain_st_nosq_c   = chain_ret_st_nosq_c   && e_chain_common_c;
    wire e_can_chain_nost_c = chain_ret_nost_c && e_chain_common_c;
    wire e_can_chain_st_c   = chain_ret_st_c   && e_chain_common_c;
    wire e_can_chain_m_pre  = e_can_chain_nost_c || (e_can_chain_st_c && e_pre_st_hit_w);
    wire chain_ret_fire     = chain_ret_fire_pre && e_ld_hit_gate;
    wire e_can_chain_m      = e_can_chain_m_pre && e_ld_hit_gate;
    wire ex_can_chain_d2    = e_can_chain_m;
    wire m_to_e_nost_pr_c   = m_valid_r && (idle_env_nosq_ok || e_can_chain_nost_pr_c);
    wire m_to_e_nost_nosq_c = m_valid_r && (idle_env_nosq_ok || e_can_chain_nost_nosq_c);
    wire m_to_e_st_nosq_c   = m_valid_r && e_can_chain_st_nosq_c;
    wire m_to_e_pre_nosq_w  = m_to_e_nost_nosq_c || (m_to_e_st_nosq_c && e_pre_st_hit_w);
    wire m_to_e_nost_c      = m_valid_r && (idle_env_ok || e_can_chain_nost_c);
    wire m_to_e_st_c        = m_valid_r && e_can_chain_st_c;
    (* maxfan = 32 *) wire m_to_e_pre  = m_to_e_nost_c || (m_to_e_st_c && e_pre_st_hit_w);
    (* maxfan = 32 *) wire m_to_e_fire = m_to_e_pre && e_ld_hit_gate;

    // Unified Non-MSROM Pipeline (`D2 -> A1 -> A2 -> M -> E -> W`):
    // - 100% of non-MSROM, non-fault instructions issue through Stage M (`a2_to_m_fire`), eliminating `A2 -> E` chaining!
    // - `A2 -> E` is strictly `EX_IDLE && !m_valid_r` for MSROM entry (`a2_to_e_msrom_fire`) and fetch/decode/BP faults (`a2_to_e_fault_fire`).
    wire m_blocks_a2_w     = m_valid_r && m_r.blocks_a2;
    wire m_blocks_ag       = m_blocks_a2_w;
    // Pure-FF empty-M fill across ALL macro EX states when !ex_seg_or_sys_op_r:
    // allows A2->M to refill an empty M during 2-cycle EX_RUN (RMW/SHRD/IMUL/FSTP), EX_PRI_WR, EX_SEC_WR, EX_X87_WAIT, etc.,
    // AND deletes e_can_chain_m_pre from a2_to_m_dst_ok (-4 LUT levels / +1.5ns off ex_state.EX_PRI_WR -> m_valid_r!)
    wire e_wait_can_fill_m = !m_valid_r && !use_ms_cand_r && !ex_seg_or_sys_op_r &&
                             (ex_state != EX_IDLE) && (ex_state != EX_MSROM_ADDR) &&
                             (ex_state != EX_PM_WAIT) && (ex_state != EX_INTA_WAIT) &&
                             !single_step && !EFLAGS[EFL_BIT_TF] && !bp_chk_req &&
                             !ex_flush_pipe_r && !halted && !throttle_hold && !boundary_int &&
                             !smc_pending_r;

    // Pure-FF m_valid_r/a1_valid_r inside a2_to_m_static + 2x2 real 2-input AND CE tree (ZERO SynDup 1-input buffer hops -> kills -0.985ns S05!)
    wire a2_bp_ok_for_m    = !bp_chk_req || ((ex_state == EX_IDLE) && !m_valid_r && bp_chk_done_r);
    wire a2_to_m_nosq_w    = a1_valid_r && !use_ms_cand_r &&
                             !a1_r.is_msrom && !a2_any_fault && a2_bp_ok_for_m &&
                             !a2_agi_hazard && !m_blocks_a2_w;
    wire a2_to_m_static    = !e_squash_w && a2_to_m_nosq_w;
    wire a2_to_m_dst_ok    = (idle_env_ok && !m_valid_r) || e_wait_can_fill_m ||
                             (!single_step && !EFLAGS[EFL_BIT_TF] && !bp_chk_req && m_to_e_pre);
    wire a2_m_st_0  = a2_to_m_static;
    wire a2_m_st_1  = a2_to_m_static;
    wire a2_m_ok_0  = a2_to_m_dst_ok;
    wire a2_m_ok_1  = a2_to_m_dst_ok;
    wire a2_m_ok_nom_k = (idle_env_nosq_ok && !m_valid_r) || e_wait_can_fill_m;
    wire a2_m_ok_en_k  = !single_step && !EFLAGS[EFL_BIT_TF] && !bp_chk_req;
    (* maxfan = 16 *) wire a2_to_m_fire_a  = a2_m_st_0 && a2_m_ok_0;
    (* maxfan = 16 *) wire a2_to_m_fire_b  = a2_m_st_0 && a2_m_ok_1;
    (* maxfan = 16 *) wire a2_to_m_fire_b2 = a2_m_st_1 && a2_m_ok_0;
    (* maxfan = 16 *) wire a2_to_m_fire_c  = a2_m_st_1 && a2_m_ok_1;
    (* keep, maxfan = 16 *) wire a2_to_m_for_mv = a2_to_m_static && a2_to_m_dst_ok;
    wire                   a2_to_m_fire    = a2_to_m_for_mv;

    wire a2_idle_base_c    = !e_squash_w && a1_valid_r && !m_valid_r && idle_env_ok && bp_chk_ok;
    (* maxfan = 16 *) wire a2_to_e_fault_fire = a2_idle_base_c && a2_any_fault;
    wire a2_to_e_fetch_pf_w = a2_idle_base_c && !a2_bp_fault && (a1_r.fetch_fkind == 2'd2);
    wire a2_to_e_bp_fire_w  = a2_idle_base_c && a2_bp_fault;
    (* maxfan = 16 *) wire a2_to_e_msrom_fire = a2_idle_base_c && !a2_any_fault && a1_r.is_msrom;
    wire a1_take_w         = a2_to_m_for_mv || a2_to_e_fault_fire || a2_to_e_msrom_fire;

    // Stage-A1 Issue Control (raw a1_valid_r/m_valid_r + ONE final !e_squash_w gate -> kills 8-LUT P42 #1 -2.184ns!)
    wire iq_a1_blocks_w    = use_ms_cand_r ||
                             ((ex_state != EX_IDLE) &&
                              (ex_seg_or_sys_op_r || (ex_state == EX_MSROM_ADDR) ||
                               (ex_state == EX_PM_WAIT) || (ex_state == EX_INTA_WAIT))) ||
                             m_blocks_ag || a2_blocks_a1_w ||
                             (a1_valid_r && bp_chk_req) ||
                             (single_step && (dbg_first_done || a1_valid_r || m_valid_r || (ex_state != EX_IDLE)));
    wire iq_a1_static_k    = iq_valid && !iq_a1_blocks_w && !iq_a1_ea_haz;
    wire iq_a1_nom_k       = iq_a1_static_k && (!a1_valid_r || (a2_to_m_nosq_w && a2_m_ok_nom_k));
    wire iq_a1_need_m_k    = iq_a1_static_k && a1_valid_r && a2_to_m_nosq_w && a2_m_ok_en_k;
    // Pure-FF smc_squash_r only (severs EFLAGS -> w_fused_misp_w -> a1_r.uop / skid_valid -3.5ns!)
    wire iq_to_a1_raw_w    = !smc_squash_r && (iq_a1_nom_k || (iq_a1_need_m_k && m_to_e_pre_nosq_w));
    (* maxfan = 16 *) wire iq_to_a1_fire     = iq_to_a1_raw_w;
    (* maxfan = 16 *) wire iq_to_a1_fire_a   = iq_to_a1_raw_w;
    (* maxfan = 16 *) wire iq_to_a1_fire_b   = iq_to_a1_raw_w;
    (* maxfan = 16 *) wire iq_to_a1_ea_ce_k  = iq_to_a1_raw_w;
    (* maxfan = 16 *) wire iq_to_a1_fire_c   = iq_to_a1_raw_w;
    wire                   iq_to_a1_fire_d   = iq_to_a1_fire_c;
    (* maxfan = 16 *) wire d2_can_take       = iq_to_a1_raw_w;

    // Stage-A2/M synchronous 256-entry L0 D-TLB read index (re-reads m_tlb_vpn_r while stalled, else prereads a2_lin_w[19:12])
    assign m_l0_raddr_w = (m_valid_r && !m_to_e_pre) ? m_tlb_vpn_r[7:0] : a2_lin_w[19:12];
    // synthesis translate_off
    reg [7:0] dbg_m_l0_raddr_r;
    always_ff @(posedge clk) begin
        if (!reset_n) dbg_m_l0_raddr_r <= 8'd0;
        else          dbg_m_l0_raddr_r <= m_l0_raddr_w;
        if (reset_n && m_valid_r && !ex_flush_pipe_r && CR0[31] && (dbg_m_l0_raddr_r !== m_tlb_vpn_r[7:0]))
            $fatal(1, "z486: m_l0_raddr_r=%02h != m_tlb_vpn_r[7:0]=%02h", dbg_m_l0_raddr_r, m_tlb_vpn_r[7:0]);
    end
    // synthesis translate_on

    // Stage-A2 L1D Preread + Stage-M stall re-preread + Stage-E MSROM/REP/retry preread:
    wire        rep_run_preread_w   = !vipt_owner_is_m && (ex_state == EX_RUN) && e_vipt_ok &&
                                      rep_active && cur_is_load_to_sec && sec_is_st_edi_w && !EFLAGS[EFL_BIT_DF];
    wire        e_sec_rd_preread_w  = (ex_state == EX_SEC_WR) && !e_vipt_ok && rep_active && rep_ds_valid_r;
    wire        e_leg_rd_preread_w  = !vipt_owner_is_m && !e_vipt_ok && (ex_state == EX_RUN) && (cur_is_load_mem || cur_is_rmw);
    wire        e_owns_pr_w         = rep_pipe_active || e_sec_rd_preread_w || rep_run_preread_w || any_ld_reuse_pr_w || e_leg_rd_preread_w;
    wire        a2_wants_pr_w       = a1_valid_r && !a1_r.is_msrom && a1_r.fast_is_ld_or_rmw;
    wire        m_wants_pr_w        = m_valid_r && m_is_ld_or_rmw &&
                                      (!(m_to_e_nost_pr_c || m_to_e_st_nosq_c) || !a2_wants_pr_w);
    wire [12:0] rep_run_nxt_lin13_w = {1'b0, cur_mem_lin[11:0]} + {9'd0, cur_bytes};
    wire  [2:0] rep_run_b0_w        = (rep_run_nxt_lin13_w[1:0] == 2'b00) ? 3'd4 : cur_bytes[2:0];
    wire [11:0] rep_vipt_lo12_p4_w  = rep_ds_next_lin_lo_r[11:0] + 12'd4;
    wire [11:0] rep_vipt_lo12_pb_w  = rep_ds_next_lin_lo_r[11:0] + {8'd0, cur_bytes};
    // Balanced 2-level non-A2 preread mux (replaces 5-LUT serial Selector407 chain on S02 #4!)
    wire                   d2_vipt_non_a2_en_w = e_owns_pr_w || m_wants_pr_w;
    wire                   d2_pr_rep_grp_w     = rep_pipe_active || e_sec_rd_preread_w || rep_run_preread_w;
    wire [11:0]            d2_pr_rep_pipe_lo_w = !(e_pre_st_hit_w && !e_st_split_r) ? rep_ds_next_lin_lo_r[11:0]
                                                                                    : (movs_dw2_nxt_w ? rep_vipt_lo12_p4_w : rep_vipt_lo12_pb_w);
    wire [11:0]            d2_pr_rep_lo12_w    = rep_pipe_active    ? d2_pr_rep_pipe_lo_w :
                                                 e_sec_rd_preread_w ? rep_ds_next_lin_lo_r[11:0] :
                                                                      rep_run_nxt_lin13_w[11:0];
    wire [11:0]            d2_pr_reuse_lo12_w  = same_page_ld_reuse_pr_w ? st_lin_lo_new_w :
                                                 cmps_es_reuse_pr_w      ? cmps_es_lo13_w[11:0] :
                                                                           cmps_ds_lo13_w[11:0];
    wire [11:0]            d2_pr_other_lo12_w  = any_ld_reuse_pr_w  ? d2_pr_reuse_lo12_w :
                                                 e_leg_rd_preread_w ? cur_mem_lin[11:0] :
                                                                      m_mem_lin_r[11:0];
    (* keep *) wire [11:0] d2_vipt_non_a2_lo12_k = d2_pr_rep_grp_w ? d2_pr_rep_lo12_w : d2_pr_other_lo12_w;
    (* keep *) wire  [1:0] d2_vipt_s_k = d2_vipt_non_a2_en_w ? 2'd3 :
                                         a1_r.fast_use_ea    ? 2'd0 :
                                         a1_r.fast_use_stk   ? 2'd1 : 2'd2;
    always_comb begin
        case (d2_vipt_s_k)
            2'd0:    d2_vipt_lo12 = a2_ea_lin_w[11:0];
            2'd1:    d2_vipt_lo12 = a2_stk_pr_lo12_w;
            2'd2:    d2_vipt_lo12 = a2_other_lin_lo12_w;
            default: d2_vipt_lo12 = d2_vipt_non_a2_lo12_k;
        endcase

        d2_vipt_preread = !smc_squash_r && (d2_vipt_non_a2_en_w || a2_wants_pr_w);
    end

    // Registered-Only Single-Port MSROM Address Mux (pure-FF a2_msrom_entry -> zero M10K-to-M10K path!)
    wire ms_can_stream_ce = !cur_modifies_seg && (!uop_has_mem_addr_fn(ms_uop_a) || !ms_a_hazard);
    always_comb begin
        if (ex_state == EX_MSROM_ADDR) begin
            uc_addr_a = cur_uip[8:0];
            uc_ce_a   = 1'b1;
        end else if (ex_state == EX_MSROM_LAT) begin
            uc_addr_a = (ms_uop_a.flow_op == FLOW_RET) ? call_uip[8:0] : ms_uop_a.next_uaddr[8:0];
            uc_ce_a   = 1'b1;
        end else if ((ex_state != EX_IDLE) && !ex_uop.uop_end) begin
            uc_addr_a = (ms_uop_a.flow_op == FLOW_RET) ? ret_next_call_uip[8:0]
                                                       : ms_uop_a.next_uaddr[8:0];
            uc_ce_a   = ret_fire && ms_can_stream_ce;
        end else begin
            uc_addr_a = a2_msrom_entry[8:0];
            uc_ce_a   = a2_to_e_msrom_fire;
        end
    end

    // =========================================================================
    // Sequential Helper Tasks
    // =========================================================================
    task automatic start_fault_core_task(
        input logic [7:0]  vec,
        input logic        herr,
        input logic [15:0] err
    );
        begin
            pm_sexc_r        <= 1'b1;
            pm_evec_r        <= vec;
            pm_eherr_r       <= herr;
            pm_ezero_r       <= 1'b0;
            if (herr) pm_eerr_r <= err;
            pm_etrap_r       <= 1'b0;
            pm_wait_mode_r   <= 2'd1;
            rep_pipe_r       <= 1'b0;
            ex_sp_delta_r    <= 6'sd0;
            ex_si_delta_r    <= 5'sd0;
            ex_di_delta_r    <= 5'sd0;
            e_from_m_r       <= 1'b0;
            e_leg_probed_r   <= 1'b0;
            e_m_ld_hit_r     <= 1'b0;
            e_m_ld_retry_r   <= 1'b0;
            e_res_valid_r    <= 1'b0;
            pri_cmpxchg_eax_r <= 1'b0;
            exc_notify_valid <= 1'b1;
            exc_notify_vec   <= vec;
            dpi_uop_faulted  <= 1'b1;
            dpi_uop_fvec     <= vec;
        end
    endtask

    task automatic start_fault_task(
        input logic [7:0]  vec,
        input logic        herr,
        input logic [15:0] err
    );
        begin
            start_fault_core_task(vec, herr, err);
            // synthesis translate_off
            ex_state_ref_r   <= EX_PM_WAIT;
            // synthesis translate_on
        end
    endtask

    task automatic start_fault0_task(
        input logic [7:0]  vec,
        input logic        herr
    );
        begin
            pm_sexc_r        <= 1'b1;
            pm_evec_r        <= vec;
            pm_eherr_r       <= herr;
            pm_ezero_r       <= 1'b1;
            pm_etrap_r       <= 1'b0;
            pm_wait_mode_r   <= 2'd1;
            rep_pipe_r       <= 1'b0;
            ex_sp_delta_r    <= 6'sd0;
            ex_si_delta_r    <= 5'sd0;
            ex_di_delta_r    <= 5'sd0;
            e_from_m_r       <= 1'b0;
            e_leg_probed_r   <= 1'b0;
            e_m_ld_hit_r     <= 1'b0;
            e_m_ld_retry_r   <= 1'b0;
            e_res_valid_r    <= 1'b0;
            pri_cmpxchg_eax_r <= 1'b0;
            // synthesis translate_off
            ex_state_ref_r   <= EX_PM_WAIT;
            // synthesis translate_on
            exc_notify_valid <= 1'b1;
            exc_notify_vec   <= vec;
            dpi_uop_faulted  <= 1'b1;
            dpi_uop_fvec     <= vec;
        end
    endtask

    task automatic latch_leg_vipt_probe_ctrl_task;
        logic leg_rd_span_ok_c, leg_st_split_c;
        begin
            leg_rd_span_ok_c     = cur_is_rmw
                                 ? vipt_single_dw_w
                                 : (ex_vipt_bytes_r[3]
                                    ? vipt_single_dw_w
                                    : ((cur_mem_lin[5:2] != 4'b1111) ||
                                       (({1'b0, cur_mem_lin[1:0]} + {1'b0, ex_vipt_bytes_r[2:0]}) <= 4'd4)));
            leg_st_split_c       = !dr7_any_data_w && !ex_vipt_seg_fault && !vipt_single_dw_w &&
                                   !ex_vipt_bytes_r[3] && (cur_mem_lin[11:2] != 10'h3FF) && vipt_wr_tlb_ok_w &&
                                   ((ex_state == EX_SEC_WR) || (cur_is_only_st && !ex_has_sec_wr_r && !cur_is_x87_op && !cur_is_br_op));
            e_ld_pr_ok_r         <= d2_vipt_preread && dcache_vipt_probe_accepted;
            e_st_any_ok_r        <= (!dr7_any_data_w && !ex_vipt_seg_fault && vipt_single_dw_w && vipt_wr_tlb_ok_w) || leg_st_split_c;
            e_st_split_r         <= leg_st_split_c;
            e_st_split_hi_r      <= 1'b0;
            e_rd_tlb_ok_r        <= !ex_vipt_seg_fault && leg_rd_span_ok_c && vipt_rd_tlb_ok_w;
            e_probe_w_ok_r       <= vipt_probe_w_ok_w;
            e_is_vga_r           <= vipt_is_vga_w;
            e_seg_fault_r        <= ex_vipt_seg_fault;
            e_seg_herr_r         <= ex_vipt_seg_herr;
            e_leg_probed_r       <= 1'b1;
            if (ex_state == EX_RUN) begin
                e_res_valid_r    <= (cur_is_load_mem || cur_is_rmw) &&
                                    !ex_vipt_seg_fault && leg_rd_span_ok_c && vipt_ram_rd_ok_w &&
                                    d2_vipt_preread && dcache_vipt_probe_accepted;
            end
        end
    endtask

    // Fanout-split candidate EX clock enables (MSROM-only in Stage 8: EX_MSROM_LAT or !ex_uop.uop_end!)
    wire e_x87_in_flight = !use_raw_gpr && (ex_uop.eu_sel == EU_X87);
    wire load_cand_base_c = !e_squash_w &&
                            ((ex_state == EX_MSROM_LAT) || (ret_fire_mem_k && !ex_uop.uop_end));
    (* keep, maxfan = 32 *) wire load_cand_dec_pre = load_cand_base_c;
    wire                         load_cand_aux_pre = load_cand_dec_pre;
    // Fanout-split 1-LUT Stage-E issue clock enables directly from e_ld_hit_gate
    wire load_ex_any_pre = m_to_e_pre || a2_to_e_fault_fire || a2_to_e_msrom_fire;
    (* keep, maxfan = 32 *) wire load_ex_hit_a = load_ex_any_pre && e_ld_hit_gate;
    wire                         load_ex_hit_b = load_ex_hit_a;
    (* keep, maxfan = 32 *) wire load_ex_hit_c = load_ex_any_pre && e_ld_hit_gate;
    (* keep, maxfan = 32 *) wire load_ex_hit_d = (ex_state == EX_IDLE) && load_ex_any_pre;
    wire load_cand_dec_w = load_cand_dec_pre && e_ld_hit_gate;

    // Dedicated Stage-E segment descriptor read (z486_prot_pm reads segs[pm_sys_idx] directly -> kills -0.803ns S01 #1..#20!)
    wire        may_load_sec_w    = ex_has_sec_wr_r &&
                                    ((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE) ||
                                     (ex_state == EX_PRI_WR) || ((ex_state == EX_SEC_WAIT) && !ex_sec_is_second_r));
    wire        vipt_sel_m_pre_w  = !may_load_sec_w && m_valid_r;
    wire [2:0]  m_vseg_c          = a1_r.vseg_idx;
    wire [2:0]  shared_vseg_idx_w = may_load_sec_w ? sec_seg : (vipt_sel_m_pre_w ? m_r.dec.eff_seg : ms_sidx_w);
    wire [2:0] shared_vseg_idx_lim_w = shared_vseg_idx_w;
    wire [2:0] shared_vseg_idx_sf_w  = shared_vseg_idx_w;
    wire [15:0] shared_vseg_sel_full_w = segs[shared_vseg_idx_sf_w].sel;
    wire [13:0] shared_vseg_sel_hi_w   = shared_vseg_sel_full_w[15:2];
    wire [19:0] shared_vseg_lim_raw_w  = segs[shared_vseg_idx_lim_w].limit_raw;
    wire [15:0] shared_vseg_flags_w    = segs[shared_vseg_idx_sf_w].flags;
    wire [31:0] shared_vseg_lim_eff_w  = segs[shared_vseg_idx_lim_w].flags[6] ? {shared_vseg_lim_raw_w, 12'hFFF}
                                                                              : {12'h000, shared_vseg_lim_raw_w};
    wire        skid_load_en_w  = !ex_flush_pipe_r && !skid_valid && d2_valid;
    wire        ex_io_rd_patch_w = !e_squash_w && (ex_state == EX_AUTH_RD) &&
                                   mmu_auth_done && !mmu_auth_fault && (ex_uop.mem_op == MEM_IO_RD);
    wire [23:0] m_pwh0_w         = calc_pwh0_fn(m_r.uop, m_r.dst_gpr, m_r.dst_idx, m_r.dec.dst_hi8, m_r.dec.wb_sz);
    wire [23:0] m_sec_pwh1_w     = calc_sec_pwh1_fn(m_r.dec.sec_xchg_v, m_r.dec.sec_xchg_idx, m_r.dec.sec_xchg_hi8, m_r.dec.wb_sz);
    wire [23:0] cand_pwh0_w      = calc_pwh0_fn(cand_uop_in, cand_dst_gpr, cand_dst_idx, cand_dec.dst_hi8, cand_dec.wb_sz);
    wire [23:0] cand_sec_pwh1_w  = calc_sec_pwh1_fn(cand_sec_xchg_v, cand_sec_xchg_idx, cand_sec_xchg_hi8, cand_dec.wb_sz);

    // Module-level Stage-E control strobes shared cleanly across reset-free & reset-initialized always_ff blocks
    wire        st_reuse_edi_w      = (ex_uop.addr_mode == ADDR_EDI) && (ms_uop_a.addr_mode == ADDR_EDI) && (ex_vipt_seg_r == ZSEG_ES);
    wire        ld_reuse_esi_w      = (ex_uop.addr_mode == ADDR_ESI) && (ms_uop_a.addr_mode == ADDR_ESI) && (ex_vipt_seg_r == ex_mar.eff_data_seg);
    wire        st_reuse_tmpa_w     = (ex_uop.sec_op == SEC_TMPA_STEP) && (ex_uop.addr_mode == ADDR_TMPA) &&
                                      (ms_uop_a.addr_mode == ADDR_TMPA) && (ex_vipt_seg_r == ZSEG_SS) && (ms_uop_a.seg_sel == SEG_SS);
    wire        st_lin_lo_is_tmpa_w  = (ex_uop.sec_op == SEC_TMPA_STEP) && (ex_uop.addr_mode == ADDR_TMPA) && (ex_vipt_seg_r == ZSEG_SS);
    wire [11:0] rp_es_lin_nxt12_w   = ex_mem_lin_r[11:0] + {8'd0, cur_rep_bytes};
    wire [11:0] st_lin_lo_new_w     = (st_lin_lo_is_tmpa_w || !EFLAGS[EFL_BIT_DF]) ? rp_es_lin_nxt12_w : (ex_mem_lin_r[11:0] - {8'd0, cur_rep_bytes});
    wire        st_page_safe_w      = (st_lin_lo_is_tmpa_w || !EFLAGS[EFL_BIT_DF])
                                    ? ((ex_mem_off_r[11:3] != 9'h1FF) && (ex_mem_lin_r[11:3] != 9'h1FF))
                                    : ((ex_mem_off_r[11:3] != 9'h000) && (ex_mem_lin_r[11:3] != 9'h000));
    // Zero-carry 1-LUT same-page next-step alignment check (deletes Add91 carry chain from e_needs_vipt_probe_r & ex_si_delta_r!)
    wire        st_reuse_align_ok_w  = cur_bytes[2] ? (ex_mem_lin_r[1:0] == 2'b00)
                                     : cur_bytes[1] ? (rep_dw2_r ? (ex_mem_lin_r[1:0] != 2'b11)
                                                                 : (ex_mem_lin_r[1:0] != 2'b01))
                                     : 1'b1;
    wire        same_page_st_reuse_w = !cur_modifies_seg &&
                                       ((ex_uop.flow_op != FLOW_JCC) || jcc_rep_cont_ok || jcc_ecx_fast_ok) &&
                                       e_vipt_ok && e_st_any_ok_r && !e_seg_fault_r && !dr7_any_en_r &&
                                       (ms_uop_a.mem_op == MEM_STORE) && (st_reuse_edi_w || st_reuse_tmpa_w) && !ex_seg_lin_r &&
                                       ex_vipt_slim_pgoff_ok_r && st_page_safe_w &&
                                       (!rep_dw2_r || st_reuse_align_ok_w);
    wire        same_page_ld_pr_base_w = !cur_modifies_seg &&
                                         ((ex_state == EX_EXEC_CORE) || (ex_state == EX_PRI_WR)) &&
                                         e_vipt_ok && e_rd_tlb_ok_r && !e_is_vga_r && !e_seg_fault_r && !dr7_any_en_r &&
                                         !ex_seg_lin_r && ex_vipt_slim_pgoff_ok_r;
    wire        same_page_ld_base_w  = same_page_ld_pr_base_w && st_page_safe_w && st_reuse_align_ok_w &&
                                       ((ex_state == EX_EXEC_CORE) || (!pri_abs_chk_r && !pri_fault_r)) &&
                                       ((ex_uop.flow_op != FLOW_JCC) || jcc_rep_cont_ok || jcc_repz_cont_spec_ok || jcc_ecx_fast_ok);
    wire        same_page_ld_reuse_w = same_page_ld_base_w &&
                                       (ms_uop_a.mem_op == MEM_LOAD) && (st_reuse_tmpa_w || ld_reuse_esi_w || st_reuse_edi_w);
    // Pure-FF preread predicate (ZERO gpr[1] ECX cmp, ZERO pri_fault_r, ZERO u_ucode_rom -> kills -5.174ns S04 #7 & -4.990ns S02 #4!)
    wire        same_page_ld_reuse_pr_w = same_page_ld_pr_base_w && ex_is_sp_ld_pr_uop_r;
    // Dual-stream same-page preread for REPZ/REPNZ CMPS:
    // Keep speculative preread predicates (`cmps_*_reuse_pr_w`) pure-FF (ZERO gpr[1]/gpr[6]/gpr[7] comparators on d2_vipt_s_k -> dcache M10K!),
    // while keeping exact bounds, jcc_repz_cont_spec_ok & alignment checks on `cmps_*_reuse_w` (which gates `e_res_valid_r` / `e_ld_pr_ok_r`).
    wire [31:0] cmps_es_off_w        = ex_mar.asz32 ? gpr[7] : {16'd0, gpr[7][15:0]};
    wire [12:0] cmps_es_lo13_w       = {1'b0, segs[ZSEG_ES].base[11:0]} + {1'b0, gpr[7][11:0]};
    wire [31:0] cmps_ds_off_w        = ex_mar.asz32 ? gpr[6] : {16'd0, gpr[6][15:0]};
    wire [12:0] cmps_ds_lo13_w       = {1'b0, ex_ms_def_base_r[11:0]} + {1'b0, gpr[6][11:0]};
    wire        cmps_es_reuse_pr_w   = !cur_modifies_seg && rep_active && (ex_state == EX_EXEC_CORE) &&
                                       ex_is_cmps_es_uop_r && !dr7_any_en_r && !ex_seg_lin_r &&
                                       rep_es_valid_r && !rep_es_is_vga_r && !(w0_m_r[23] || w0_m_r[22] || w0_m_r[21]);
    wire        cmps_ds_reuse_pr_w   = !cur_modifies_seg && rep_active && (ex_state == EX_EXEC_CORE) &&
                                       ex_is_cmps_ds_uop_r && !dr7_any_en_r && !ex_seg_lin_r &&
                                       rep_ds_valid_r && !(w0_m_r[20] || w0_m_r[19] || w0_m_r[18]);
    wire        cmps_es_reuse_w      = cmps_es_reuse_pr_w && (ms_uop_a.addr_mode == ADDR_EDI) && (ms_uop_a.mem_op == MEM_LOAD) &&
                                       (cmps_es_off_w[31:12] == rep_es_off_hi_r) && (cmps_es_lo13_w[12] == rep_es_c12_r) &&
                                       (cmps_es_off_w[11:0] <= 12'hFFC) && (cmps_es_lo13_w[11:0] <= 12'hFFC) &&
                                       (({1'b0, cmps_es_lo13_w[1:0]} + {1'b0, cur_bytes[2:0]}) <= 4'd4);
    wire        cmps_ds_reuse_w      = cmps_ds_reuse_pr_w && jcc_repz_cont_spec_ok && (ms_uop_a.addr_mode == ADDR_ESI) && (ms_uop_a.mem_op == MEM_LOAD) &&
                                       (cmps_ds_off_w[31:12] == rep_ds_off_hi_r) && (cmps_ds_lo13_w[12] == rep_ds_c12_r) &&
                                       (cmps_ds_off_w[11:0] <= 12'hFFC) && (cmps_ds_lo13_w[11:0] <= 12'hFFC) &&
                                       (({1'b0, cmps_ds_lo13_w[1:0]} + {1'b0, cur_bytes[2:0]}) <= 4'd4);
    wire        any_ld_reuse_pr_w    = same_page_ld_reuse_pr_w || cmps_es_reuse_pr_w || cmps_ds_reuse_pr_w;
    wire        any_ld_reuse_w       = same_page_ld_reuse_w || cmps_es_reuse_w || cmps_ds_reuse_w;
    wire        ms_next_need_probe_k = ms_can_stream && uop_uses_vipt_fn(ms_uop_a) && !same_page_st_reuse_w && !any_ld_reuse_w;
    wire        ms_next_leg_probed_k = ms_can_stream && (!uop_uses_vipt_fn(ms_uop_a) || same_page_st_reuse_w || any_ld_reuse_w);
    // Pre-compute secondary-store reuse IN PARALLEL with l1_cache ex_vipt_hit (severs tag_way3 -> e_needs_vipt_probe_r -0.710ns!)
    wire [31:0] sec_edi_ff_w     = ex_mar.asz32 ? gpr[7] : {16'd0, gpr[7][15:0]};
    wire [12:0] sec_lo13_w       = {1'b0, sec_base_lo12_w} + {1'b0, (sec_is_st_ea_w ? sec_ea_off[11:0] : gpr[7][11:0])};
    wire        sec_reuse_w      = rep_active && rep_es_valid_r && !dr7_any_en_r && !(w0_m_r[23] || w0_m_r[22] || w0_m_r[21]) &&
                                   sec_is_st_edi_w &&
                                   (sec_edi_ff_w[31:12] == rep_es_off_hi_r) && (sec_edi_ff_w[11:0] <= 12'hFFC) &&
                                   (sec_lo13_w[12] == rep_es_c12_r) &&
                                   (({1'b0, sec_lo13_w[1:0]} + {1'b0, cur_bytes[2:0]}) <= 4'd4);
    wire        ss_push_align_w  = (cur_bytes[2] ? (gpr[4][1:0] == 2'b00) : (gpr[4][1:0] != 2'b01));
    wire        ss_wr_reuse_w    = ss_wr_valid_r && !dr7_any_en_r && !tlb_flush_all && !tlb_invlpg_valid &&
                                   !(w0_m_r[14] || w0_m_r[13] || w0_m_r[12]) &&
                                   !(CR0[18] && EFLAGS[EFL_BIT_AC] && (cpl == 2'd3)) &&
                                   (ex_uop.sec_op == SEC_PUSH) &&
                                   (segs[ZSEG_SS].base[11:0] == 12'd0) && !ss_wr_c12_r &&
                                   ((cur_stack32 ? gpr[4][31:12] : {16'd0, gpr[4][15:12]}) == ss_wr_off_hi_r) &&
                                   (gpr[4][11:2] != 10'd0) && (gpr[4][11:2] != 10'h3FF) &&
                                   ss_push_align_w;
    wire        ea_wr_reuse_w    = ea_wr_valid_r && !dr7_any_en_r && !tlb_flush_all && !tlb_invlpg_valid &&
                                   !(CR0[18] && EFLAGS[EFL_BIT_AC] && (cpl == 2'd3)) &&
                                   sec_is_st_ea_w && (ex_mar.eff_data_seg == ea_wr_seg_r) &&
                                   (sec_ea_off[31:12] == ea_wr_off_hi_r) && (sec_ea_off[11:0] <= 12'hFFC) &&
                                   (sec_lo13_w[12] == ea_wr_c12_r) &&
                                   (({1'b0, sec_lo13_w[1:0]} + {1'b0, cur_bytes[2:0]}) <= 4'd4);
    (* keep *) wire sec_reuse_any_k  = sec_reuse_w || ss_wr_reuse_w || ea_wr_reuse_w;
    (* keep *) wire sec_need_probe_k = !sec_reuse_any_k;
    wire [1:0]  st_dw2_exp_lo2_w     = rep_dw2_r ? 2'b00 : 2'b10;
    wire        st_dw2_nxt_w         = same_page_st_reuse_w && rep_w16_fwd_ok && ecx_nxt_ge2_w &&
                                       (ex_uop.mem_op == MEM_STORE) && (ex_uop.addr_mode == ADDR_EDI) &&
                                       (ex_uop.sec_op == SEC_DEC_ECX) && jcc_rep_cont_ok &&
                                       (ex_mem_off_r[1:0] == st_dw2_exp_lo2_w) && (ex_mem_lin_r[1:0] == st_dw2_exp_lo2_w);

    logic       do_dispatch_fast_nr_w, do_leg_vipt_probe_w, load_sec_vipt_w, load_sec_nohit_w, load_sec_onhit_w;
    logic       auth_ld_preload_w, rep_st_dw2_load_w;
    (* keep, maxfan = 16 *) logic do_dispatch_store_nr_w;
    logic [3:0] auth_mode_w;
    logic [1:0] mem_val_mode_w;
    always_comb begin
        do_dispatch_fast_nr_w  = 1'b0;
        do_dispatch_store_nr_w = 1'b0;
        do_leg_vipt_probe_w    = 1'b0;
        load_sec_nohit_w       = 1'b0;
        load_sec_onhit_w       = 1'b0;
        auth_ld_preload_w      = 1'b0;
        auth_mode_w            = 4'd0;
        mem_val_mode_w         = 2'd0;
        rep_st_dw2_load_w      = 1'b0;

        if (!e_squash_w) begin
            case (ex_state)
                EX_IDLE: begin
                    if (!ex_flush_pipe_r && !boundary_nmi && boundary_irq)
                        auth_mode_w = 4'd1;
                end
                EX_RUN: begin
                    if (x87_fast_m32_fire) begin
                    end else if (x87_pre_pass) begin
                        if (ex_run_needs_ld_w) begin
                            if (!e_vipt_ok) begin
                                if (!vipt_owner_is_m) do_leg_vipt_probe_w = 1'b1;
                            end else if (!e_seg_fault_r) begin
                                auth_ld_preload_w = 1'b1;
                                if (!e_from_m_r) begin
                                    mem_val_mode_w = 2'd1;
                                    if (cur_is_load_to_sec && e_rd_tlb_ok_r && !e_is_vga_r && e_ld_pr_ok_r)
                                        load_sec_onhit_w = 1'b1;
                                end else if (e_m_ld_ws_fwd_r) begin
                                    mem_val_mode_w = 2'd3;
                                end
                            end
                        end else if (cur_is_probe_w) begin
                            if (!e_vipt_ok) begin
                                if (!vipt_owner_is_m) do_leg_vipt_probe_w = 1'b1;
                            end else if (!e_probe_w_fast_ok_w) begin
                                auth_mode_w = 4'd3;
                            end
                        end else if (cur_is_io_mem) begin
                            auth_mode_w = 4'd4;
                        end else if ((ex_is_x87_prep_st_r || ex_x87_is_st32_r ||
                                      (cur_is_store_mem && !ex_run_st_fault && !cur_is_multi_ex && !cur_is_latch_wb)) && !e_vipt_ok) begin
                            if (!vipt_owner_is_m) do_leg_vipt_probe_w = 1'b1;
                        end else if (!(ex_x87_reg_ok_r || ex_x87_fnstsw_ok_r || (e_m_ld_hit_r && cur_is_pure_load)) &&
                                     (cur_is_multi_ex || cur_is_latch_wb || (!cur_is_store_mem && ex_has_sec_wr_r))) begin
                            do_dispatch_fast_nr_w = 1'b1;
                        end
                    end
                    // EU_X87 always has cur_is_multi_ex=1 -> sever x87_pre_pass/ex_dec_r.x87_has_mem from do_dispatch_store_nr_w (-2.0ns S03 #1!)
                    if (!x87_need_pre && !ex_run_needs_ld_w && !cur_is_probe_w && !cur_is_io_mem &&
                        !cur_is_multi_ex && !cur_is_latch_wb && cur_is_store_mem && !ex_run_st_fault && e_vipt_ok &&
                        (e_seg_fault_r || (e_pre_st_hit_w ? (ex_has_sec_wr_r || e_st_split_r) : !e_st_hold_ok_w))) begin
                        do_dispatch_store_nr_w = 1'b1;
                    end
                end
                EX_RMW_PROBE: begin
                    if (mmu_auth_done && !mmu_auth_fault) auth_mode_w = 4'd5;
                end
                EX_AUTH_RD: begin
                    if (mmu_auth_done && !mmu_auth_fault && !(cur_is_pure_load && (ex_load_fmt_r == 3'd0) && ex_uop.uop_end))
                        mem_val_mode_w = 2'd2;
                end
                EX_EXEC_CORE: begin
                    if (!ex_x87_fast_m32_ok_r && !cur_is_pure_load && cur_is_store_mem &&
                        !cur_is_multi_ex && !cur_is_latch_wb && !e_vipt_ok) begin
                        if (!vipt_owner_is_m) do_leg_vipt_probe_w = 1'b1;
                    end else if (!ex_x87_fast_m32_ok_r && !cur_is_pure_load &&
                                 (cur_is_multi_ex || cur_is_latch_wb || (!cur_is_store_mem && ex_has_sec_wr_r))) begin
                        do_dispatch_fast_nr_w = 1'b1;
                    end else if (!ex_x87_fast_m32_ok_r && !cur_is_pure_load &&
                                 cur_is_store_mem &&
                                 (e_seg_fault_r || (e_pre_st_hit_w ? (ex_has_sec_wr_r || e_st_split_r) : !e_st_hold_ok_w))) begin
                        do_dispatch_store_nr_w = 1'b1;
                    end
                end
                EX_PRI_WR: begin
                    if (!pri_abs_chk_r && !pri_fault_r) begin
                        if (!cur_is_store_mem) begin
                            if (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI)
                                load_sec_nohit_w = 1'b1;
                        end else if (!e_vipt_ok) begin
                            if (!vipt_owner_is_m) do_leg_vipt_probe_w = 1'b1;
                        end else if (!e_seg_fault_r) begin
                            if (!e_pre_st_hit_w && !e_st_hold_ok_w) begin
                                auth_mode_w = 4'd6;
                            end
                        end
                    end
                end
                EX_SEC_WR: begin
                    if (!e_vipt_ok) begin
                        if (!vipt_owner_is_m) do_leg_vipt_probe_w = 1'b1;
                    end else if (!e_seg_fault_r && !e_pre_st_hit_w) begin
                        if (!(e_st_any_ok_r && !dr7_any_en_r))
                            auth_mode_w = 4'd7;
                    end
                end
                EX_SEC_WAIT: begin
                    if (mmu_auth_done && !mmu_auth_fault && !ex_sec_is_second_r &&
                        (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI))
                        load_sec_nohit_w = 1'b1;
                end
                default: ;
            endcase

            // Flat 2-LUT primary fast-store -> secondary-store transition (severs always35 -> Selector518 from ex_mem_off_r|ena -0.622ns S03 #1!)
            if (e_pre_st_req_w && (ex_state != EX_SEC_WR) && ex_has_sec_wr_r && e_pre_st_hit_w) begin
                load_sec_nohit_w = 1'b1;
            end
            if (do_dispatch_fast_nr_w) begin
                if (!cur_is_eu2_op && !cur_is_x87_op && !cur_is_pm_op &&
                    !cur_is_aam_op && !cur_is_wbinvd && !cur_is_latch_wb &&
                    (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI))
                    load_sec_nohit_w = 1'b1;
            end else if (do_dispatch_store_nr_w) begin
                if (!e_seg_fault_r && !e_pre_st_hit_w) begin
                    auth_mode_w = 4'd8;
                end
            end else if (ret_fire && !ex_uop.uop_end) begin
                if ((ex_state == EX_SEC_WR) && rep_pipe_r)
                    mem_val_mode_w = 2'd1;
                if (!rep_pipe_stay_pre_w)
                    rep_st_dw2_load_w = st_dw2_nxt_w;
            end
        end
        load_sec_vipt_w = load_sec_nohit_w || (load_sec_onhit_w && e_vipt_hit_eff);
    end

    // Structured Stage-E pre-read operand muxes (collapses 851 LEs -> 288 LEs / ~-320 ALMs!):
    // Shared iss_lw1_k + (* keep *) 8:1 gm[idx] + (* keep *) 4:1 ptr mux (indexed by idx[1:0]: 4->0, 1->1, 6->2, 7->3) + 1-LUT 4:1 lane mux!
    (* keep, maxfan = 16 *) wire [2:0] iss_sa_idx_w   = m_valid_r ? m_r.sa_idx               : ms_sa_idx_w;
    (* keep, maxfan = 16 *) wire [2:0] iss_sb_idx_w   = m_valid_r ? m_r.dec.sb_idx           : ms_sb_idx_w;
    wire        iss_sa_gpr_w   = m_valid_r ? m_r.dec.sa_gpr           : ms_sa_gpr_w;
    wire        iss_sb_gpr_w   = m_valid_r ? (m_r.dec.sb_sel == 2'd0) : ms_sb_gpr_w;
    wire [31:0] iss_sa_const_w = m_valid_r ? (m_r.const_is_sb ? 32'd0 : m_r.const32) : ms_sa_const_w;
    wire [31:0] iss_sb_const_w = m_valid_r ? (m_r.const_is_sb ? m_r.const32 : 32'd0) : ms_sb_const_w;
    wire        iss_b8_w       = (ex_wb_sz_r == 2'd0);
    wire        iss_b16_w      = (ex_wb_sz_r == 2'd1);
    wire        iss_act_w      = !use_raw_gpr && (ex_state != EX_PM_WAIT);
    wire        iss_mul_edx_w  = (ex_state == EX_SIDE_WAIT) && (ex_side_mul_cnt_r == 2'd1) && ex_dec_r.is_mul_edx;
    wire [31:0] iss_sec_val_w  = ret_cmpxchg_eax ? pri_res_r : (iss_mul_edx_w ? eu2_t0_out : mem_val_r);
    wire [31:0] iss_lw1_k = iss_b8_w ? {16'd0, iss_sec_val_w[7:0], iss_sec_val_w[7:0]} : iss_sec_val_w;
    // Compact 2-port Stage-E operand GPR read (collapses 7 gm[] ports / 608-LE 40:1 mux -> 2 ports / ~-200 ALMs!)
    (* keep *) wire [31:0] ga_gm_k = gm[iss_sa_idx_w];
    (* keep *) wire [31:0] gb_gm_k = gm[iss_sb_idx_w];
    wire [31:0] ga_ptr_k        = (iss_sa_idx_w[1:0] == 2'd0) ? fast_ptr_esp_k :
                                  (iss_sa_idx_w[1:0] == 2'd1) ? ecx_dec_asz_w  :
                                  (iss_sa_idx_w[1:0] == 2'd2) ? fast_ptr_esi   : fast_ptr_edi;
    wire [31:0] gb_ptr_k        = (iss_sb_idx_w[1:0] == 2'd0) ? fast_ptr_esp_k :
                                  (iss_sb_idx_w[1:0] == 2'd1) ? ecx_dec_asz_w  :
                                  (iss_sb_idx_w[1:0] == 2'd2) ? fast_ptr_esi   : fast_ptr_edi;
    (* keep *) wire [3:0] iss_ptr_vec_k = {
        iss_act_w && (cur_adv_edi || ret_sec_edi),
        iss_act_w && cur_adv_esi,
        iss_act_w && (ret_sec_push || ex_dec_r.esp_mode[1] || (ex_uop.mem_op == MEM_PUSH)),
        iss_act_w && (ex_uop.sec_op == SEC_DEC_ECX || (ex_uop.sec_op == SEC_ST_EDI && rep_active) ||
                      ((ex_state == EX_PRI_WR) && (ex_uop.op == OP_LOOP) && (ex_uop.imm15[1:0] != LOOP_JCXZ[1:0])))
    };
    logic [31:0] iss_ga_val_c, iss_gb_val_c;
    logic [23:0] iss_pwh1_dbg_c;
    logic  [3:0] iss_ptr_dbg_c;
    always_comb begin
        logic [23:0] iss_pwh1_raw_c, iss_pwh1_pre_c, iss_pwh1_c;
        logic  [2:0] ga_pwh1_m, gb_pwh1_m;
        logic        iss_pwh1_en_c, ga_ptr_en, gb_ptr_en;
        logic  [1:0] ga_s0, ga_s1, ga_s2, gb_s0, gb_s1, gb_s2;

        iss_pwh1_raw_c = ex_sec_pwh1_r;
        if (ret_cmpxchg_eax) iss_pwh1_raw_c[2:0] = iss_b8_w  ? 3'b001 : (iss_b16_w ? 3'b011 : 3'b111);
        if (iss_mul_edx_w)   iss_pwh1_raw_c[8:6] = iss_b16_w ? 3'b011 : 3'b111;
        iss_pwh1_en_c  = iss_act_w;
        iss_pwh1_pre_c = ret_cmpxchg_eax ? iss_pwh1_raw_c : (iss_pwh1_raw_c & ~ex_dst_pwh0_r);
        iss_pwh1_c     = iss_pwh1_en_c ? iss_pwh1_pre_c : 24'd0;
        iss_pwh1_dbg_c = iss_pwh1_c;
        iss_ptr_dbg_c  = iss_ptr_vec_k;

        // Apply iss_pwh1_en_c AFTER the 8:1x3b mux (cuts 3 LUTs + 2.5ns off use_raw_gpr -> ex_gb_pref_r & saves 24 LUTs!)
        ga_pwh1_m = iss_pwh1_en_c ? iss_pwh1_pre_c[3*iss_sa_idx_w +: 3] : 3'd0;
        gb_pwh1_m = iss_pwh1_en_c ? iss_pwh1_pre_c[3*iss_sb_idx_w +: 3] : 3'd0;
        ga_ptr_en = (iss_sa_idx_w == 3'd1) ? iss_ptr_vec_k[0] :
                    (iss_sa_idx_w == 3'd4) ? iss_ptr_vec_k[1] :
                    (iss_sa_idx_w == 3'd6) ? iss_ptr_vec_k[2] :
                    (iss_sa_idx_w == 3'd7) ? iss_ptr_vec_k[3] : 1'b0;
        gb_ptr_en = (iss_sb_idx_w == 3'd1) ? iss_ptr_vec_k[0] :
                    (iss_sb_idx_w == 3'd4) ? iss_ptr_vec_k[1] :
                    (iss_sb_idx_w == 3'd6) ? iss_ptr_vec_k[2] :
                    (iss_sb_idx_w == 3'd7) ? iss_ptr_vec_k[3] : 1'b0;
        // 1-LUT per-lane 4:1 mux: 0=const, 1=ptr, 2=lw1, 3=gm
        ga_s0 = !iss_sa_gpr_w ? 2'd0 : ga_ptr_en ? 2'd1 : ga_pwh1_m[0] ? 2'd2 : 2'd3;
        ga_s1 = !iss_sa_gpr_w ? 2'd0 : ga_ptr_en ? 2'd1 : ga_pwh1_m[1] ? 2'd2 : 2'd3;
        ga_s2 = !iss_sa_gpr_w ? 2'd0 : ga_ptr_en ? 2'd1 : ga_pwh1_m[2] ? 2'd2 : 2'd3;
        gb_s0 = !iss_sb_gpr_w ? 2'd0 : gb_ptr_en ? 2'd1 : gb_pwh1_m[0] ? 2'd2 : 2'd3;
        gb_s1 = !iss_sb_gpr_w ? 2'd0 : gb_ptr_en ? 2'd1 : gb_pwh1_m[1] ? 2'd2 : 2'd3;
        gb_s2 = !iss_sb_gpr_w ? 2'd0 : gb_ptr_en ? 2'd1 : gb_pwh1_m[2] ? 2'd2 : 2'd3;
        case (ga_s0) 2'd0: iss_ga_val_c[7:0]   = iss_sa_const_w[7:0];   2'd1: iss_ga_val_c[7:0]   = ga_ptr_k[7:0];   2'd2: iss_ga_val_c[7:0]   = iss_lw1_k[7:0];   default: iss_ga_val_c[7:0]   = ga_gm_k[7:0];   endcase
        case (ga_s1) 2'd0: iss_ga_val_c[15:8]  = iss_sa_const_w[15:8];  2'd1: iss_ga_val_c[15:8]  = ga_ptr_k[15:8];  2'd2: iss_ga_val_c[15:8]  = iss_lw1_k[15:8];  default: iss_ga_val_c[15:8]  = ga_gm_k[15:8];  endcase
        case (ga_s2) 2'd0: iss_ga_val_c[31:16] = iss_sa_const_w[31:16]; 2'd1: iss_ga_val_c[31:16] = ga_ptr_k[31:16]; 2'd2: iss_ga_val_c[31:16] = iss_lw1_k[31:16]; default: iss_ga_val_c[31:16] = ga_gm_k[31:16]; endcase
        case (gb_s0) 2'd0: iss_gb_val_c[7:0]   = iss_sb_const_w[7:0];   2'd1: iss_gb_val_c[7:0]   = gb_ptr_k[7:0];   2'd2: iss_gb_val_c[7:0]   = iss_lw1_k[7:0];   default: iss_gb_val_c[7:0]   = gb_gm_k[7:0];   endcase
        case (gb_s1) 2'd0: iss_gb_val_c[15:8]  = iss_sb_const_w[15:8];  2'd1: iss_gb_val_c[15:8]  = gb_ptr_k[15:8];  2'd2: iss_gb_val_c[15:8]  = iss_lw1_k[15:8];  default: iss_gb_val_c[15:8]  = gb_gm_k[15:8];  endcase
        case (gb_s2) 2'd0: iss_gb_val_c[31:16] = iss_sb_const_w[31:16]; 2'd1: iss_gb_val_c[31:16] = gb_ptr_k[31:16]; 2'd2: iss_gb_val_c[31:16] = iss_lw1_k[31:16]; default: iss_gb_val_c[31:16] = gb_gm_k[31:16]; endcase
    end

    wire        w0_val_ce_w          = ret_fire_nold_k || ((ex_state == EX_PM_WAIT) && pm_wb_gpr_we);
    wire        load_pref_en_w       = (ex_state == EX_IDLE) || (ex_state == EX_MSROM_LAT) || m_to_e_pre || load_cand_dec_pre;
    wire [2:0]  nxt_w0_idx_w         = ex_dst_idx_r;
    wire [2:0]  nxt_w0_lanes_w       = use_raw_gpr ? 3'd0 :
                                       (ex_dec_r.dst_hi8 ? 3'b010 :
                                        (ex_wb_sz_r == 2'd0) ? 3'b001 :
                                        (ex_wb_sz_r == 2'd1) ? 3'b011 : 3'b111);
    wire        a2_use_rel_tgt_w     = (a1_r.uop.op == OP_JCC_REL)  || (a1_r.uop.op == OP_JMP_REL) ||
                                       (a1_r.uop.op == OP_CALL_REL) || (a1_r.uop.op == OP_LOOP);
    wire [12:0] rp_nxt_lin_lo_dw     = {1'b0, rep_ds_next_lin_lo_r[11:0]} + {9'd0, movs_nxt_bytes_w};
    wire [12:0] rp_nxt_off_lo_dw     = {1'b0, rep_ds_next_off_lo_r[11:0]} + {9'd0, movs_nxt_bytes_w};
    wire [1:0]  rp_lo2_cur_dw        = movs_dw2_nxt_w ? 2'b00 : (rep_ds_next_lin_lo_r[1:0] + cur_bytes[1:0]);
    wire [2:0]  rp_b1_dw             = (rp_lo2_cur_dw == 2'b00) ? 3'd4 : cur_bytes[2:0];
    wire [3:0]  am_eff_dw            = auth_ld_preload_w ? 4'd2 : auth_mode_w;
    wire        vipt_sel_m_dw        = !may_load_sec_w && m_valid_r;
    wire [2:0]  nxt_vseg_dw          = may_load_sec_w ? sec_seg   : ms_sidx_w;
    wire [31:0] nxt_off_dw           = may_load_sec_w ? sec_off   : ms_off_w;
    wire [31:0] nxt_lin_dw           = may_load_sec_w ? sec_lin   : ms_lin_w;
    wire [3:0]  nxt_vbytes_dw        = may_load_sec_w ? cur_bytes : cand_vipt_bytes;
    wire        load_cand_addr_nold_dw = !e_squash_w &&
                                         ((ex_state == EX_MSROM_LAT) ||
                                          (ret_fire_nold_k && !ex_uop.uop_end && !rep_pipe_stay_pre_w));
    (* keep, maxfan = 16 *) wire rep_pipe_addr_nold_dw = !e_squash_w && ret_fire_nold_k && !ex_uop.uop_end && rep_pipe_stay_pre_w;
    // Pre-gate e_vipt_no_ws_haz_w in parallel with dcache_e_vipt_hit (cuts 2 LUTs / -2.2ns off tag_way -> ex_mem_off_r!)
    wire                        load_ex_vipt_nohit_dw = m_to_e_pre || load_cand_addr_nold_dw || load_sec_nohit_w;
    wire                        load_ex_vipt_base_dw  = rep_pipe_addr_nold_dw || load_ex_vipt_nohit_dw;
    (* keep *) wire             load_sec_onhit_now_k  = load_sec_onhit_w && e_vipt_no_ws_haz_w;
    (* keep, maxfan = 8 *) wire load_ex_vipt_off_ce_k = load_ex_vipt_base_dw || (load_sec_onhit_now_k && dcache_e_vipt_hit);
    (* keep, maxfan = 8 *) wire load_ex_vipt_lin_ce_k = load_ex_vipt_base_dw || (load_sec_onhit_now_k && dcache_e_vipt_hit);
    (* keep, maxfan = 8 *) wire load_ex_vipt_vpn_ce_k = load_ex_vipt_base_dw || (load_sec_onhit_now_k && dcache_e_vipt_hit);
    (* keep, maxfan = 8 *) wire load_ex_vipt_seg_ce_k = !rep_pipe_addr_nold_dw && (load_ex_vipt_nohit_dw || (load_sec_onhit_now_k && dcache_e_vipt_hit));
    wire        mv_src_auth_dw        = (mem_val_mode_w == 2'd2);
    // synthesis translate_off
    wire        mv_is_raw_dw          = !mv_src_auth_dw && (((ex_state == EX_SEC_WR) && rep_pipe_r) || cur_is_rmw || cur_is_load_to_sec);
    wire [2:0]  mv_fmt_uop_dw         = (ex_uop.mem_op == MEM_LOAD_ZEXT8)  ? 3'd1 :
                                        (ex_uop.mem_op == MEM_LOAD_SEXT8)  ? ((ex_sz_r == 2'd1) ? 3'd5 : 3'd2) :
                                        (ex_uop.mem_op == MEM_LOAD_ZEXT16) ? 3'd3 :
                                        (ex_uop.mem_op == MEM_LOAD_SEXT16) ? 3'd4 :
                                        (ex_uop.mem_op == MEM_POP)         ? ((ex_sz_r == 2'd1) ? 3'd3 : 3'd0) : 3'd0;
    wire [2:0]  mv_fmt_dw             = mv_is_raw_dw ? 3'd0 : (ex_is_pure_load_r ? ex_load_fmt_r : mv_fmt_uop_dw);
    // synthesis translate_on
    wire        mem_val_xchg_en_w     = !e_squash_w && do_dispatch_fast_nr_w &&
                                        !cur_is_multi_ex && cur_is_latch_wb &&
                                        (ex_uop.sec_op == SEC_XCHG_REG) && (ex_uop.mem_op == MEM_NONE);
    wire        mem_val_m_en_w        = !e_squash_w && m_to_e_pre && m_is_ld_or_rmw;
    wire        mem_val_ce_w          = (mem_val_mode_w != 2'd0) || mem_val_xchg_en_w || mem_val_m_en_w;
    wire        mv_use_cold_w         = mem_val_xchg_en_w || mv_src_auth_dw;
    // Exact 4-input 1-LUT mem_val_r mux after vipt_d01/vipt_d23 (merges cold/STLF/L1D-STLF in parallel -> kills -2.29ns!)
    wire [31:0] mv_cold_val_c = mem_val_xchg_en_w
                              ? ((ex_uop.op == OP_XADD_ALU) ? cur_src_a : cur_src_b)
                              : mmu_auth_rdata64[31:0];
    wire [31:0] mv_stlf_val_c = (e_st_m_data_ok_w && !e_st_rmw_alu_w && (mem_val_mode_w != 2'd3)) ? e_pre_st_wdata_w : ws_data_r;
    wire        mv_use_stlf_w = (mem_val_mode_w == 2'd3) || (!e_res_valid_r && ((e_st_m_data_ok_w && !e_st_rmw_alu_w) || ws_st_m_data_ok_w));
    (* keep *) wire        mv_use_alt_k = mv_use_cold_w || mv_use_stlf_w || dcache_vipt_stlf_hit;
    (* keep *) wire [31:0] mv_alt_val_k = mv_use_cold_w ? mv_cold_val_c :
                                          mv_use_stlf_w ? mv_stlf_val_c : dcache_vipt_stlf_data;
    wire [31:0] mv_nxt_dw     = mv_use_alt_k ? mv_alt_val_k : (dcache_vipt_d01 | dcache_vipt_d23);
    wire        t0_sup_wb_c           = ((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE)) ? 1'b0 : ret_sup_wb;
    wire [3:0]  bp_chk_match_w        = dbg_exec_match_fn(bp_chk_lin_r, DR03, DR7) & dr7_en_bits;

    wire        ex_lin_use_sec_dw     = !rep_pipe_addr_nold_dw && !vipt_sel_m_dw && may_load_sec_w;
    wire        ex_vpn_use_ms_dw      = !rep_pipe_addr_nold_dw && !vipt_sel_m_dw && !may_load_sec_w;
    (* keep *) wire [19:0] ex_vpn_nonms_k = rep_pipe_addr_nold_dw ? rep_es_lin_hi_r :
                                            vipt_sel_m_dw         ? m_mem_lin_r[31:12] : sec_lin[31:12];
    wire [31:0] ex_lin_nonsec_k = rep_pipe_addr_nold_dw
                                ? {rep_es_lin_hi_r, ex_mem_lin_r[11:0] + {8'd0, cur_rep_bytes}}
                                : (vipt_sel_m_dw ? m_mem_lin_r : ms_lin_w);

    // Reset-free data pipeline FFs (w0_val_r, fres_*, a1_r, m_r, m_mem_lin_r, skid_* data payload, ex_uop, ex_dec_r, ex_*):
    // All guarded by reset-cleared valid/state bits -> kills asdata and unlocks Cyclone V register packing!
    always_ff @(posedge clk) begin
        if (w0_val_ce_w) begin
            w0_val_r    <= lw0_next_c;
            w0_val_ea_r <= lw0_next_c;
        end
        fres_zlo_r[0] <= fres_sh_en0_k ? (fast_sh_res_raw_c[3:0]   == 4'd0) : fres_nonsh_zlo_k[0];
        fres_zhi_r[0] <= fres_sh_en0_k ? (fast_sh_res_raw_c[7:4]   == 4'd0) : fres_nonsh_zhi_k[0];
        fres_zlo_r[1] <= fres_sh_en1_k ? (fast_sh_res_raw_c[11:8]  == 4'd0) : fres_nonsh_zlo_k[1];
        fres_zhi_r[1] <= fres_sh_en1_k ? (fast_sh_res_raw_c[15:12] == 4'd0) : fres_nonsh_zhi_k[1];
        fres_zlo_r[2] <= fres_sh_en2_k ? (fast_sh_res_raw_c[19:16] == 4'd0) : fres_nonsh_zlo_k[2];
        fres_zhi_r[2] <= fres_sh_en2_k ? (fast_sh_res_raw_c[23:20] == 4'd0) : fres_nonsh_zhi_k[2];
        fres_zlo_r[3] <= fres_sh_en2_k ? (fast_sh_res_raw_c[27:24] == 4'd0) : fres_nonsh_zlo_k[3];
        fres_zhi_r[3] <= fres_sh_en2_k ? (fast_sh_res_raw_c[31:28] == 4'd0) : fres_nonsh_zhi_k[3];
        fres_sf_r  <= fres_sf_next_c;
        fres_pf_r  <= fres_pf_next_c;
        // CPUID-only zero shadow (severs sa_sel -> cur_src_a -> lw0_t0_c -> 4-LUT cmp from t0_is_zero_r -1.260ns S01 #1!)
        t0_is_zero_r <= (!e_squash_w && (ex_state == EX_RUN) && (ex_uop.op == OP_MOV) && (ex_uop.dst == REG_T0) && ex_sa_gpr_r)
                      ? (ga_byp_w == 32'd0)
                      : (t[0] == 32'd0);
        cs_limit_r <= z486_seg_byte_limit(segs[ZSEG_CS]);
        // Unconditional x87 status shadow (0 .ena -> kills done_ok_r -> ex_x87_sw_r -0.330ns!)
        ex_x87_sw_r <= x87_fast_status_word;
        if (load_ex_hit_a) begin
            ex_ms_def_base_r <= m_valid_r ? m_r.def_base : a1_r.def_base;
        end else if ((ex_state != EX_PM_WAIT) && (ex_state != EX_X87_WAIT)) begin
            ex_ms_def_base_r <= ex_aux_sbase;
        end

        if (skid_load_en_w) begin
            skid_mar             <= d2_mar;
            skid_ea_ctl          <= d2_ea_ctl_in;
            skid_fast_amode      <= d2_fast_amode_in;
            skid_fast_is_push    <= d2_fast_is_push_in;
            skid_fast_is_leave   <= d2_fast_is_leave_in;
            skid_fast_is_pop_mem <= d2_fast_is_pop_mem_in;
            skid_fast_uses_vipt  <= d2_fast_uses_vipt_in;
            skid_macro_eip       <= d2_macro_eip;
            skid_fetch_fkind     <= d2_fetch_fkind;
            skid_fetch_pfcode    <= d2_fetch_pfcode;
            skid_pred_taken      <= d2_pred_taken;
            skid_pred_ctr        <= d2_pred_ctr;
            skid_pred_pht_idx    <= d2_pred_pht_idx;
            skid_pred_tgt        <= d2_pred_tgt;
            skid_rsb_sp          <= d2_rsb_sp;
            skid_rsb_cnt         <= d2_rsb_cnt;
            skid_fused_v         <= d2_fused_v;
            skid_fused_cc        <= d2_fused_cc;
            skid_fused_rel       <= d2_fused_rel;
            skid_fused_len0      <= d2_fused_len0;
            skid_uop_raw         <= d2_uop_raw_in;
            skid_disp_attr       <= d2_disp_attr_in;
            skid_rep_slot        <= d2_rep_slot_in;
            skid_is_rep_str      <= d2_is_rep_str_in;
            skid_is_msrom        <= d2_is_msrom_in;
            skid_addr_gmask      <= d2_addr_gmask_in;
            skid_ea_gmask        <= d2_ea_gmask_in;
        end

        if (iq_to_a1_fire_a) begin
            a1_r.mar              <= iq_mar;
            a1_r.mar.disp         <= 32'd0;
            a1_r.uop              <= iq_uop;
            a1_r.disp_attr        <= iq_disp_attr;
            a1_r.rep_slot         <= iq_rep_slot;
            a1_r.is_rep_str       <= iq_is_rep_str;
            a1_r.is_msrom         <= iq_is_msrom;
        end
        if (iq_to_a1_fire_b) begin
            a1_r.fast_amode       <= iq_fast_amode;
            a1_r.vseg_idx         <= (iq_fast_amode == ADDR_STACK) ? ZSEG_SS :
                                     (iq_fast_amode == ADDR_EDI)   ? ZSEG_ES : iq_mar.eff_data_seg;
            a1_r.fast_is_edi      <= (iq_fast_amode == ADDR_EDI);
            a1_r.fast_use_ea      <= (iq_fast_amode == ADDR_EA);
            a1_r.fast_use_stk     <= (iq_fast_amode == ADDR_STACK) && !iq_fast_is_leave;
            a1_r.fast_csab_sel    <= iq_fast_is_leave              ? 2'd0 :
                                     (iq_fast_amode == ADDR_EDI)   ? 2'd1 :
                                     (iq_fast_amode == ADDR_EBX_AL)? 2'd2 : 2'd3;
            a1_r.fast_csac_sel    <= iq_fast_is_leave              ? 2'd0 :
                                     (iq_fast_amode == ADDR_EDI)   ? 2'd1 :
                                     (iq_fast_amode == ADDR_EBX_AL)? 2'd2 : 2'd3;
            a1_r.fast_is_push     <= iq_fast_is_push;
            a1_r.fast_is_leave    <= iq_fast_is_leave;
            a1_r.fast_is_pop_mem  <= iq_fast_is_pop_mem;
            a1_r.fast_uses_vipt   <= iq_fast_uses_vipt;
            a1_r.fast_is_ld_or_rmw <= !iq_is_msrom &&
                                      ((iq_uop.mem_op == MEM_LOAD)        || (iq_uop.mem_op == MEM_POP)         ||
                                       (iq_uop.mem_op == MEM_LOAD_ZEXT8)  || (iq_uop.mem_op == MEM_LOAD_SEXT8)  ||
                                       (iq_uop.mem_op == MEM_LOAD_ZEXT16) || (iq_uop.mem_op == MEM_LOAD_SEXT16) ||
                                       (iq_uop.mem_op == MEM_LOAD_SYS)    || (iq_uop.mem_op == MEM_RMW));
            a1_r.lea_bs_en        <= iq_ea_ctl_w.bs_en;
            a1_r.lea_ix_en        <= iq_ea_ctl_w.ix_en;
            a1_r.lea_bs_idx       <= iq_ea_ctl_w.bs_idx;
            a1_r.lea_ix_idx       <= iq_ea_ctl_w.ix_idx;
            a1_r.lea_scale        <= iq_ea_ctl_w.sc;
            a1_r.addr_gmask       <= iq_addr_gpr_mask;
            a1_r.ea_gmask         <= iq_ea_gpr_mask;
            a1_r.wb_non_ptr_mask  <= a1_in_wb_mask_w;
            a1_r.agi_gpr_mask     <= a1_in_agi_mask_w;
            a1_r.modifies_esp     <= a1_in_mod_esp_w;
            a1_r.blocks_a1        <= a1_in_blocks_a1_w;
            a1_r.sp_delta_raw     <= a1_in_sp_delta_w;
            a1_r.ea_sp_term19     <= a1_ea_sp_term_w[18:0];
        end
        if (iq_to_a1_ea_ce_k) begin
            a1_r.ea_off32         <= (!iq_mar.pfx_0f && (iq_mar.opcode == 8'h8D)) ? iq_mar.disp : a1_ea_off32_w;
            a1_r.ea_w0_en         <= a1_in_w0_fwd_en_w;
            a1_r.ea_fwd_sz        <= a1_in_fwd_sz_w;
            a1_r.ea_w0_sc         <= a1_in_w0_fwd_sc_w;
        end else if (a1_valid_r && a1_r.ea_w0_en) begin
            a1_r.ea_off32         <= a2_ea_off32_w;
            a1_r.ea_w0_en         <= 1'b0;
        end
        if (iq_to_a1_fire_c) begin
            a1_r.macro_eip        <= iq_macro_eip;
            a1_r.next_eip_raw     <= a1_next_eip_raw_w;
            a1_r.rel_tgt          <= a1_rel_tgt_w;
            a1_r.fetch_fkind      <= iq_fetch_fkind;
            a1_r.fetch_pfcode     <= iq_fetch_pfcode;
            a1_r.non_bp_fault     <= a1_in_non_bp_fault;
            a1_r.fault_herr       <= a1_in_fault_herr;
            a1_r.fault_vec        <= a1_in_fault_vec;
            a1_r.fault_err        <= a1_in_fault_err;
            a1_r.pred_taken       <= iq_pred_taken;
            a1_r.pred_ctr         <= iq_pred_ctr;
            a1_r.pred_pht_idx     <= iq_pred_pht_idx;
            a1_r.pred_tgt         <= iq_pred_tgt;
            a1_r.rsb_sp           <= iq_rsb_sp;
            a1_r.rsb_cnt          <= iq_rsb_cnt;
            a1_r.fused_v          <= iq_fused_v;
            a1_r.fused_cc         <= iq_fused_cc;
            a1_r.fused_len0       <= iq_fused_len0;
        end
        if (iq_to_a1_fire_d) begin
            a1_r.def_base         <= a1_def_base_w;
        end

        if (a2_to_m_fire_a) begin
            m_r.mar               <= a1_r.mar;
            m_r.mar.disp          <= 32'd0;
            m_r.mar.imm[31:16]    <= 16'd0;
            m_r.mar.imm2          <= 16'd0;
            m_r.mar.has_modrm     <= 1'b0;
            m_r.mar.moffs         <= 1'b0;
            m_r.mar.grp_valid     <= 1'b0;
            m_r.mar.lock_pfx      <= 1'b0;
            m_r.mar.rep_pfx       <= 2'd0;
            m_r.uop               <= a2_macro_uop_w;
            m_r.uop.is_msrom      <= 1'b0;
            m_r.uop.uop_end       <= 1'b1;
            m_r.uop.flow_op       <= 2'd0;
            m_r.uop.next_uaddr    <= 11'd0;
            m_r.uop.ucond         <= 5'd0;
            m_r.uop.sz_mode       <= 3'd0;
            m_r.uop.addr_mode     <= 3'd0;
            m_r.uop.seg_sel       <= 3'd0;
            m_r.uop.src_a         <= 6'd0;
            m_r.uop.src_b         <= 6'd0;
            m_r.macro_eip         <= a1_r.macro_eip;
            m_r.inhibit_irq       <= (a1_r.disp_attr & DISP_FLAG_INHIBIT) != 6'd0;
        end
        if (a2_to_m_fire_b) begin
            m_r.pred_taken        <= a1_r.pred_taken;
            m_r.pred_ctr          <= a1_r.pred_ctr;
            m_r.pred_pht_idx      <= a1_r.pred_pht_idx;
            m_r.aux_tgt32         <= a1_r.fast_is_pop_mem ? a2_ea_off_w  :
                                     a2_use_rel_tgt_w     ? a1_r.rel_tgt :
                                                            a1_r.pred_tgt;
            m_r.rsb_sp            <= a1_r.rsb_sp;
            m_r.rsb_cnt           <= a1_r.rsb_cnt;
            m_r.fused_v           <= a1_r.fused_v;
            m_r.fused_cc          <= a1_r.fused_cc;
            m_r.fused_len0        <= a1_r.fused_len0;
            m_r.sa_idx            <= cand_sa_idx;
            m_r.dst_gpr           <= cand_dst_gpr;
            m_r.dst_idx           <= cand_dst_idx;
            m_r.vipt_bytes        <= cand_vipt_bytes;
            m_r.agi_gpr_mask      <= a1_r.agi_gpr_mask;
            m_r.sp_delta          <= a1_r.sp_delta_raw;
            m_r.e_sp_delta        <= cand_e_sp_delta;
        end
        if (a2_to_m_fire_b2) begin
            m_r.dec               <= cand_dec;
            m_r.blocks_a2         <= cand_dec.seg_or_sys_op || ((a1_r.disp_attr & DISP_FLAG_INHIBIT) != 6'd0);
        end
        if (a2_to_m_fire_c) begin
            m_r.mem_off           <= a2_off_w;
            m_r.def_base          <= a1_r.def_base;
            m_mem_lin_r           <= a2_lin_w;
            m_tlb_vpn_r           <= a2_lin_w[31:12];
            m_r.const32           <= a2_const32_w;
            m_r.const_is_sb       <= a2_const_is_sb_w;
            m_r.next_eip_raw      <= a1_r.next_eip_raw;
            m_r.rel_pred_eq       <= (a1_r.rel_tgt == a1_r.pred_tgt);
            m_r.seg_fault         <= a2_m_seg_fault;
            m_r.seg_herr          <= a2_m_seg_herr;
            m_r.seg_vec           <= a2_m_seg_vec;
            m_r.seg_err           <= a2_m_seg_err;
            m_r.single_dw         <= a2_m_single_dw;
            m_r.same_page_split   <= a2_m_same_page_split;
            m_r.res_be            <= calc_res_be_fn(a2_lin_w[1:0], a2_vipt_bytes_w);
        end

        // Pure-.ena Stage-E operand latches
        if (load_pref_en_w) begin
            ex_ga_pref_r     <= iss_ga_val_c;
            ex_gb_pref_r     <= iss_gb_val_c;
            ex_ga_w0_match_r <= (iss_sa_gpr_w && (nxt_w0_idx_w == iss_sa_idx_w)) ? nxt_w0_lanes_w : 3'd0;
            ex_gb_w0_match_r <= (iss_sb_gpr_w && (nxt_w0_idx_w == iss_sb_idx_w)) ? nxt_w0_lanes_w : 3'd0;
        end

        // Reset-free Stage-E instruction payload latches (pure-FF `m_valid_r` data mux select; guarded by ex_state != EX_IDLE)
        if (load_ex_hit_a) begin
            ex_mar            <= m_valid_r ? m_r.mar : a1_r.mar;
            ex_mar.disp       <= 32'd0;
            if (!a2_to_e_msrom_fire) begin
                ex_mar.imm[31:16] <= ex_mar.imm[31:16];
                ex_mar.imm2       <= ex_mar.imm2;
            end
        end
        if (load_ex_hit_b) begin
            ex_pred_ctr       <= m_valid_r ? m_r.pred_ctr     : a1_r.pred_ctr;
            ex_pred_pht_idx   <= m_valid_r ? m_r.pred_pht_idx : a1_r.pred_pht_idx;
            ex_pred_tgt       <= m_valid_r ? m_r.aux_tgt32    : a1_r.pred_tgt;
            ex_rsb_sp         <= m_valid_r ? m_r.rsb_sp       : a1_r.rsb_sp;
            ex_rsb_cnt        <= m_valid_r ? m_r.rsb_cnt      : a1_r.rsb_cnt;
        end
        if (load_ex_hit_c) begin
            logic [26:0] meip_blk_sum_c;
            meip_blk_sum_c      = segs[ZSEG_CS].base[31:5] + (m_valid_r ? m_r.macro_eip[31:5] : a1_r.macro_eip[31:5]);
            ex_next_eip_raw_r   <= m_valid_r ? m_r.next_eip_raw : a1_r.next_eip_raw;
            ex_cs_meip_blk_r    <= meip_blk_sum_c;
            ex_meip_blk256_p1_r <= meip_blk_sum_c[26:3] + 24'd1;
        end else if (cs_changed_r) begin
            logic [26:0] meip_blk_cs_c;
            meip_blk_cs_c       = segs[ZSEG_CS].base[31:5] + macro_eip[31:5];
            ex_cs_meip_blk_r    <= meip_blk_cs_c;
            ex_meip_blk256_p1_r <= meip_blk_cs_c[26:3] + 24'd1;
        end
        if (a2_to_e_msrom_fire) begin
            ex_ms_ea_off_r    <= a2_ea_off_w;
            ex_ms_ea_lin_r    <= a2_ea_lin_w;
            ex_ms_ea_gmask_r  <= a1_r.ea_gmask;
        end
        if (e_ld_hit_gate) begin
            // Unified m_to_e_pre || load_cand_dec_pre load using pure-FF m_valid_r select (saves ~65 ALMs & kills done_ok_r -> .d!)
            if (m_to_e_pre) begin
                ex_rel_pred_eq_r  <= m_r.rel_pred_eq;
            end
            if (m_to_e_pre || load_cand_dec_pre) begin
                ex_uop            <= m_valid_r ? m_r.uop              : ms_uop_a;
                ex_uop.is_msrom   <= 1'b0;
                ex_uop.uop_end    <= m_valid_r ? 1'b1                 : ms_uop_a.uop_end;
                ex_uop.next_uaddr <= m_valid_r ? ex_uop.next_uaddr    : ms_uop_a.next_uaddr;
                ex_uop.flow_op    <= m_valid_r ? ex_uop.flow_op       : ms_uop_a.flow_op;
                ex_uop.ucond      <= m_valid_r ? ex_uop.ucond         : ms_uop_a.ucond;
                ex_uop.addr_mode  <= m_valid_r ? ex_uop.addr_mode     : ms_uop_a.addr_mode;
                ex_uop.sz_mode    <= 3'd0;
                ex_uop.seg_sel    <= 3'd0;
                ex_uop.src_a      <= 6'd0;
                ex_uop.src_b      <= 6'd0;
                ex_dec_r          <= m_valid_r ? m_r.dec              : cand_dec;
                ex_cold_sys_sel_r <= m_valid_r ? m_r.dec.cold_sys_sel : cand_dec.cold_sys_sel;
                ex_mv_vipt_fmt_r  <= m_valid_r ? m_r.dec.mv_vipt_fmt  : cand_dec.mv_vipt_fmt;
                ex_fsh_sz_r       <= m_valid_r ? m_r.dec.sz           : cand_dec.sz;
                ex_sa_idx_r       <= m_valid_r ? m_r.sa_idx           : cand_sa_idx;
                ex_sb_idx_r       <= m_valid_r ? m_r.dec.sb_idx       : cand_dec.sb_idx;
                ex_dst_pwh0_r     <= m_valid_r ? m_pwh0_w             : cand_pwh0_w;
                ex_sec_pwh1_r     <= m_valid_r ? m_sec_pwh1_w         : cand_sec_pwh1_w;
                ex_is_sp_ld_pr_uop_r <= !m_valid_r && !ms_uop_a.uop_end && (ms_uop_a.mem_op == MEM_LOAD) &&
                                        (((ms_uop_a.sec_op == SEC_TMPA_STEP) && (ms_uop_a.addr_mode == ADDR_TMPA)) ||
                                         ((ms_uop_a.addr_mode == ADDR_EDI) && ex_mar.opcode[3]) ||
                                         ((ms_uop_a.addr_mode == ADDR_ESI) && (ms_uop_a.ucond == UCOND_REP_CONT)));
                ex_is_cmps_es_uop_r  <= !m_valid_r && !ms_uop_a.uop_end && (ms_uop_a.flow_op != FLOW_JCC) &&
                                        (ms_uop_a.addr_mode == ADDR_ESI) && (ms_uop_a.dst == REG_T0);
                ex_is_cmps_ds_uop_r  <= !m_valid_r && (ms_uop_a.addr_mode == ADDR_EDI) && !ex_mar.opcode[3];
            end
        end
        if (ex_io_rd_patch_w) begin
            ex_dec_r.sa_gpr  <= 1'b0;
            ex_dec_r.sa_mem  <= 1'b1;
            ex_dec_r.sa_meip <= 1'b0;
            ex_dec_r.sa_sel  <= 3'd1;
        end
        if ((ex_state == EX_PM_WAIT) && pm_wb_tmpa_we) begin
            desc_lin_addr <= pm_wb_tmpa;
        end
        if (!e_squash_w && (ex_state == EX_RUN) && !x87_fast_reg_fire && !x87_fast_fnstsw_fire &&
            !cur_is_fast_shift && (cur_is_load_mem || cur_is_rmw) && e_vipt_ok && !e_seg_fault_r &&
            e_run_ld_hit_c && rep_active &&
            ((cur_is_load_to_sec && sec_is_st_edi_w) || (!cur_is_load_to_sec && (ex_uop.addr_mode == ADDR_ESI)))) begin
            rep_ds_c12_r    <= (cur_mem_lin[11:0] < cur_mem_off[11:0]);
            rep_ds_off_hi_r <= cur_mem_off[31:12];
            rep_ds_lin_hi_r <= cur_mem_lin[31:12];
            rep_ds_pfn_r    <= e_phys_r[31:12];
            rep_pfn_diff_r  <= (e_phys_r[31:12] != rep_es_pfn_r);
        end
        if (!e_squash_w && (ex_state == EX_RUN) && !x87_fast_reg_fire && !x87_fast_fnstsw_fire &&
            !cur_is_fast_shift && (cur_is_load_mem || cur_is_rmw) && e_vipt_ok && !e_seg_fault_r &&
            e_run_ld_hit_c && rep_active && !cur_is_load_to_sec && (ex_uop.addr_mode == ADDR_EDI) &&
            (ex_vipt_seg_r == ZSEG_ES)) begin
            rep_es_is_vga_r <= e_is_vga_r;
            rep_es_c12_r    <= (cur_mem_lin[11:0] < cur_mem_off[11:0]);
            rep_es_off_hi_r <= cur_mem_off[31:12];
            rep_es_lin_hi_r <= cur_mem_lin[31:12];
            rep_es_pfn_r    <= e_phys_r[31:12];
        end
        if (!e_squash_w && (ex_state == EX_SEC_WR) && !e_vipt_ok && !vipt_owner_is_m &&
            rep_active && (ex_uop.sec_op == SEC_ST_EDI)) begin
            rep_es_is_vga_r <= vipt_is_vga_w;
            rep_es_c12_r    <= (ex_mem_lin_r[11:0] < ex_mem_off_r[11:0]);
            rep_es_off_hi_r <= ex_mem_off_r[31:12];
            rep_es_lin_hi_r <= ex_mem_lin_r[31:12];
            rep_es_pfn_r    <= vipt_phys_w[31:12];
            // Conservative 0 on first-iteration ES TLB probe (never falsely 1; severs vipt_phys_w -> rep_pfn_diff_r -1.25ns!)
            rep_pfn_diff_r  <= 1'b0;
        end else if (!e_squash_w && (ex_state == EX_SEC_WR) && e_vipt_ok && rep_active) begin
            // Pure-FF PFN inequality 1 cycle after rep_es_pfn_r latches (exact for all subsequent iterations!)
            rep_pfn_diff_r  <= (rep_ds_pfn_r != rep_es_pfn_r);
        end
        if (!e_squash_w && (ex_state == EX_SEC_WR) && e_vipt_ok && !e_seg_fault_r && e_pre_st_hit_w &&
            sec_is_st_ea_w && !tlb_flush_all && !tlb_invlpg_valid) begin
            ea_wr_seg_r    <= ex_mar.eff_data_seg;
            ea_wr_is_vga_r <= e_is_vga_r;
            ea_wr_c12_r    <= (ex_mem_lin_r[11:0] < ex_mem_off_r[11:0]);
            ea_wr_off_hi_r <= ex_mem_off_r[31:12];
            ea_wr_pfn_r    <= e_phys_r[31:12];
        end
        if (!e_squash_w && !tlb_flush_all && !tlb_invlpg_valid &&
            e_vipt_ok && !e_seg_fault_r && e_pre_st_hit_w &&
            (((ex_state == EX_SEC_WR) && (ex_uop.sec_op == SEC_PUSH)) ||
             ((ex_uop.mem_op == MEM_PUSH) && !ex_seg_lin_r && (ex_eff_seg_r == ZSEG_SS) &&
              !ex_seg_or_sys_op_r && ret_fire_mem_k))) begin
            ss_wr_is_vga_r <= e_is_vga_r;
            ss_wr_c12_r    <= (ex_mem_lin_r[11:0] < ex_mem_off_r[11:0]);
            ss_wr_off_hi_r <= ex_mem_off_r[31:12];
            ss_wr_pfn_r    <= e_phys_r[31:12];
        end

        // Reset-free guarded Stage-E / sidecar / branch / debug / TLB data latches (~340 FFs):
        // All guarded by reset-cleared valid/state bits -> saves ~100 ALMs!
        if ((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE)) begin
            side_sa_r <= cur_src_a;
            side_sb_r <= (ex_x87_is_m32_r && ex_bytes_r[3]) ? mem_val_hi_r : cur_src_b;
        end
        if ((ex_state == EX_RUN) || (ex_state == EX_RMW_PROBE) ||
            (ex_state == EX_EXEC_CORE) || (ex_state == EX_PRI_WR) || (ex_state == EX_SEC_WR)) begin
            ex_auth_lin_r <= cur_mem_lin;
        end
        if ((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE) || (ex_state == EX_PRI_WR) || (ex_state == EX_SEC_WR)) begin
            // 1-LUT late ALU merge directly at ex_auth_wdata_r (cuts -1.0ns + -1.6ns from split alu_core_fn!)
            ex_auth_wdata_r <= e_auth_use_alu_k ? alu_res_c : e_auth_nonalu_k;
        end
        if (e_pre_st_commit_now) begin
            ws_phys_r <= e_phys_r;
            ws_be_r   <= e_st_be_w;
            ws_data_r <= e_ws_wdata_w;
        end
        if (split_st_go_w || pri_take_x87hi_w || pri_is_run_core_w || pri_is_wait_w) begin
            // Flat 1-LUT merge for alu_res_c right at pri_res_r (SHLD/SHRD now 1c in EX_RUN!)
            pri_res_r <= split_st_go_w ? split_hi_data_c : (pri_take_alu_w ? alu_res_c : pri_other_k);
        end
        if (split_st_go_w) begin
            e_split_hi_be_r <= split_hi_be_c;
        end
        if (!pri_take_x87hi_w && (pri_is_run_core_w || pri_is_wait_w)) begin
            logic nr_pri_is_run_core_c, nr_pri_is_ldsec_c;
            logic [1:0] nr_pri_efl_sel_c;
            nr_pri_is_run_core_c = (ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE);
            nr_pri_is_ldsec_c    = (ex_state == EX_RUN) && cur_is_load_to_sec;

            nr_pri_efl_sel_c = (ex_state == EX_SIDE_WAIT)                       ? 2'd1 :
                               ((ex_state == EX_PM_WAIT)   && pm_wb_efl_we)     ? 2'd2 :
                               (nr_pri_is_run_core_c && !nr_pri_is_ldsec_c)     ? 2'd3 : 2'd0;
            case (nr_pri_efl_sel_c)
                2'd1:    pri_efl_r <= eu2_eflags_out;
                2'd2:    pri_efl_r <= pm_wb_efl;
                2'd3:    pri_efl_r <= latch_efl_c;
                default: pri_efl_r <= eflags_arch;
            endcase

            if (nr_pri_is_run_core_c || (ex_state == EX_PM_WAIT)) begin
                pri_br_tgt_r    <= (ex_state == EX_PM_WAIT) ? (pm_wb_eip_we ? pm_wb_eip : EIP) : core_br_tgt_c;
                pri_br_ind_r    <= (ex_state == EX_PM_WAIT) ? 1'b1 : core_br_ind_c;
                pri_br_tgt_eq_r <= (ex_state == EX_PM_WAIT) ? 1'b0 :
                                   ((ex_uop.op == OP_JMP_NEAR_ABS) || (ex_uop.op == OP_CALL_NEAR_ABS)) ? abs_pred_eq_w :
                                   (ex_uop.op == OP_RET_NEAR) ? ret_pred_eq_w : ex_rel_pred_eq_r;
                pri_fvec_r      <= core_fvec_c;
                pri_fherr_r     <= core_fherr_c;
            end
        end
        if (!e_squash_w && (ex_state == EX_PRI_WR) && pri_abs_chk_r && (ex_uop.op != OP_BOUND) && (pri_br_tgt_r > cs_limit_r)) begin
            pri_fvec_r  <= 8'd13;
            pri_fherr_r <= 1'b1;
        end
        if (ret_br_res) begin
            ex_br_eip_r     <= macro_eip;
            ex_br_tk_r      <= ret_br_tk;
            ex_br_ind_r     <= ret_br_ind;
            ex_br_cond_r    <= (ex_uop.op == OP_JCC_REL) || (ex_uop.op == OP_LOOP);
            ex_br_ctr_r     <= ex_pred_ctr;
            ex_br_pht_idx_r <= ex_pred_pht_idx;
            ex_br_tgt_r     <= ret_br_tgt;
        end
        if ((ex_state == EX_IDLE) && !bp_chk_lin_v_r) begin
            bp_chk_lin_r <= segs[ZSEG_CS].base + a1_r.macro_eip;
        end
        if (ret_fire_nomem && (ex_uop.op == OP_SYS_OP) && (ex_uop.imm15 == SYS_INVLPG)) begin
            tlb_ip_lin_r <= ex_ms_def_base_r + cur_src_a;
        end

        // Reset-free internal MSROM scratch registers (t[0..5], tmpa, tmp_sel, desc_lo, desc_hi = 304 FFs -> ~-230 ALMs!)
        if (ex_state == EX_PM_WAIT) begin
            if (pm_wb_tmpa_we) tmpa <= pm_wb_tmpa;
            if (pm_wb_t4_we)   t[4] <= pm_wb_t4;
        end
        if (!e_squash_w && (ex_state == EX_SIDE_WAIT) && eu2_done && !eu2_div_fault && eu2_t0_we) begin
            t[0]         <= eu2_t0_out;
        end
        if (!e_squash_w && (ex_state == EX_X87_WAIT) &&
            !(xmem_req && mmu_auth_done && mmu_auth_fault) && x87_done_ok) begin
            if (x87_t0_we) begin
                t[0]         <= x87_t0_out;
            end
            if (x87_t123_we) begin
                t[1] <= x87_t1_out;
                t[2] <= x87_t2_out;
                t[3] <= x87_t3_out;
            end
        end
        if (!e_squash_w && ret_fire_nold_k) begin
            if (ex_uop.sec_op == SEC_TMPA_STEP) begin
                logic [31:0] tmpa_step_c;
                tmpa_step_c = tmpa + {28'd0, cur_bytes};
                if (ex_seg_lin_r)                 tmpa <= tmpa_step_c;
                else if (ex_eff_seg_r == ZSEG_SS) tmpa <= cur_stack32 ? tmpa_step_c : {16'd0, tmpa_step_c[15:0]};
                else                              tmpa <= ex_mar.asz32 ? tmpa_step_c : {16'd0, tmpa_step_c[15:0]};
            end
            if (!t0_sup_wb_c && (ex_uop.dst == REG_T0) && (ex_uop.mem_op != MEM_RMW) &&
                !((ex_state == EX_RUN) && ex_x87_is_cmd_reg_r)) begin
                logic [31:0] t0_wval_c;
                t0_wval_c    = (ex_wb_sz_r == 2'd0) ? {24'd0, lw0_t0_c[7:0]} :
                               (ex_wb_sz_r == 2'd1) ? {16'd0, lw0_t0_c[15:0]} : lw0_t0_c;
                t[0]         <= t0_wval_c;
            end
            begin
                logic        int_wb_sup_c;
                logic [31:0] int_wb_c;
                case (ex_state)
                    EX_SIDE_WAIT: begin int_wb_c = eu2_res_non_mul; int_wb_sup_c = (ex_uop.op == OP_BSF || ex_uop.op == OP_BSR) && eu2_eflags_out[EFL_BIT_ZF]; end
                    EX_X87_WAIT:  begin int_wb_c = x87_res;         int_wb_sup_c = (ex_uop.op == OP_SYS_OP); end
                    EX_PM_WAIT:   begin int_wb_c = pm_res;          int_wb_sup_c = pm_sup_wb; end
                    default:      begin int_wb_c = pri_res_r;       int_wb_sup_c = pri_sup_wb_r; end
                endcase
                if (!int_wb_sup_c && (ex_state != EX_RUN) && (ex_state != EX_EXEC_CORE) &&
                    (ex_uop.mem_op != MEM_RMW)) begin
                    case (ex_uop.dst)
                        REG_T1, REG_T2, REG_T3, REG_T4, REG_T5: begin
                            t[3'(ex_uop.dst - REG_T0)] <= (ex_wb_sz_r == 2'd0) ? {24'd0, int_wb_c[7:0]} :
                                                          (ex_wb_sz_r == 2'd1) ? {16'd0, int_wb_c[15:0]} : int_wb_c;
                        end
                        REG_TMPA:    tmpa    <= int_wb_c;
                        REG_TMP_SEL: tmp_sel <= int_wb_c[15:0];
                        REG_DESC_LO: desc_lo <= int_wb_c;
                        REG_DESC_HI: desc_hi <= int_wb_c;
                        default: ;
                    endcase
                end
            end
        end

        // Reset-free Stage-E VIPT address, physical resolve, memory load, auth request, REP & AAM datapath FFs (351 FFs -> ~-175 ALMs & |asdata->|d!)
        if (!e_squash_w) begin
            if ((ex_state == EX_RUN) && x87_pre_pass && ex_run_needs_ld_w &&
                !e_from_m_r && e_leg_probed_r && !e_seg_fault_r && e_run_ld_hit_c && cur_is_load_to_sec &&
                rep_active && sec_is_st_edi_w) begin
                rep_ds_next_lin_lo_r <= {1'b0, cur_mem_lin[11:0]} + {9'd0, cur_bytes};
                rep_ds_next_off_lo_r <= {1'b0, cur_mem_off[11:0]} + {9'd0, cur_bytes};
            end
            if ((ex_state == EX_AAM_DIV) && (aam_cnt != 4'd0)) begin
                if (aam_is_aad_r) begin
                    if (aam_quo[0]) aam_rem <= aam_rem + aam_div;
                    aam_quo <= {1'b0, aam_quo[7:1]};
                    aam_div <= {aam_div[6:0], 1'b0};
                end else begin
                    if ({aam_rem, aam_quo[7]} >= {1'b0, aam_div}) begin
                        aam_rem <= {aam_rem[6:0], aam_quo[7]} - aam_div;
                        aam_quo <= {aam_quo[6:0], 1'b1};
                    end else begin
                        aam_rem <= {aam_rem[6:0], aam_quo[7]};
                        aam_quo <= {aam_quo[6:0], 1'b0};
                    end
                end
            end
            if ((ex_state == EX_SEC_WR) && !e_vipt_ok && !vipt_owner_is_m && rep_active && (ex_uop.sec_op == SEC_ST_EDI)) begin
                e_res_phys_r <= {rep_ds_pfn_r, rep_ds_next_lin_lo_r[11:0]};
                e_res_be_r   <= calc_res_be_fn(rep_ds_next_lin_lo_r[1:0], (rep_ds_next_lin_lo_r[1:0] == 2'b00) ? 3'd4 : cur_bytes[2:0]);
            end
            if (do_dispatch_fast_nr_w) begin
                if (!cur_is_eu2_op && !cur_is_x87_op && !cur_is_pm_op && cur_is_aam_op) begin
                    if (ex_uop.imm15 == BCD_AAD) begin
                        aam_rem <= 8'd0;
                        aam_quo <= gm[0][15:8];
                        aam_div <= ex_mar.imm[7:0];
                    end else if (ex_mar.imm[7:0] != 8'd0) begin
                        aam_rem <= 8'd0;
                        aam_quo <= cur_src_a[7:0];
                        aam_div <= ex_mar.imm[7:0];
                    end
                end else if (!cur_is_eu2_op && !cur_is_x87_op && !cur_is_pm_op && !cur_is_aam_op && !cur_is_wbinvd) begin
                    if (!cur_is_latch_wb && (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI) && sec_is_st_edi_w) begin
                        rep_ds_next_lin_lo_r <= {1'b0, cur_mem_lin[11:0]} + {9'd0, cur_bytes};
                        rep_ds_next_off_lo_r <= {1'b0, cur_mem_off[11:0]} + {9'd0, cur_bytes};
                    end
                end
            end else if (!do_dispatch_store_nr_w && ret_fire && !ex_uop.uop_end) begin
                if (rep_pipe_stay_pre_w) begin
                    e_phys_r             <= {rep_es_pfn_r, rp_es_lin_nxt12_w};
                    rep_ds_next_lin_lo_r <= rp_nxt_lin_lo_dw;
                    rep_ds_next_off_lo_r <= rp_nxt_off_lo_dw;
                end else if (cmps_es_reuse_w) begin
                    e_phys_r             <= {rep_es_pfn_r, cmps_es_lo13_w[11:0]};
                end else if (cmps_ds_reuse_w) begin
                    e_phys_r             <= {rep_ds_pfn_r, cmps_ds_lo13_w[11:0]};
                end else begin
                    e_phys_r[11:0]       <= st_lin_lo_new_w;
                end
            end
        end

        // Unified single-port e_res_phys_r / e_res_be_r capture (Stage-E legacy/REP resolve only; ZERO u_ucode_rom!)
        if ((rep_pipe_r && e_pre_st_hit_w && !e_st_split_r) || rep_run_preread_w || any_ld_reuse_pr_w || (do_leg_vipt_probe_w && (ex_state == EX_RUN))) begin
            e_res_phys_r <= rep_pipe_r              ? {rep_ds_pfn_r, rp_nxt_lin_lo_dw[11:0]} :
                            rep_run_preread_w       ? {e_phys_r[31:12], rep_run_nxt_lin13_w[11:0]} :
                            same_page_ld_reuse_pr_w ? {e_phys_r[31:12], st_lin_lo_new_w} :
                            cmps_es_reuse_pr_w      ? {rep_es_pfn_r, cmps_es_lo13_w[11:0]} :
                            cmps_ds_reuse_pr_w      ? {rep_ds_pfn_r, cmps_ds_lo13_w[11:0]} :
                                                      vipt_phys_w;
            e_res_be_r   <= rep_pipe_r              ? calc_res_be_fn(rp_lo2_cur_dw, {1'b0, rp_b1_dw}) :
                            rep_run_preread_w       ? calc_res_be_fn(rep_run_nxt_lin13_w[1:0], {1'b0, rep_run_b0_w}) :
                            same_page_ld_reuse_pr_w ? calc_res_be_fn(st_lin_lo_new_w[1:0], cur_bytes) :
                            cmps_es_reuse_pr_w      ? calc_res_be_fn(cmps_es_lo13_w[1:0], cur_bytes) :
                            cmps_ds_reuse_pr_w      ? calc_res_be_fn(cmps_ds_lo13_w[1:0], cur_bytes) :
                                                      calc_res_be_fn(cur_mem_lin[1:0], ex_vipt_bytes_r);
        end

        if (do_leg_vipt_probe_w) begin
            e_seg_vec_r <= ex_vipt_seg_vec;
            e_seg_err_r <= ex_vipt_seg_err;
            e_phys_r    <= vipt_phys_w;
        end

        if ((auth_mode_w != 4'd0) || auth_ld_preload_w) begin
            ex_auth_seg_r    <= ex_vipt_seg_r;
            ex_auth_off_r    <= (am_eff_dw == 4'd4) ? {16'd0, cur_src_a[15:0]} : cur_mem_off;
            ex_auth_bytes_r  <= (am_eff_dw == 4'd1) ? 4'd1 :
                                (am_eff_dw == 4'd2) ? cur_load_bytes : cur_rep_bytes;
            ex_auth_seglin_r <= (am_eff_dw == 4'd4) ? 1'b1 :
                                (am_eff_dw == 4'd7) ? 1'b0 : cur_seg_lin;
            ex_auth_sup_r    <= ((am_eff_dw == 4'd2) || (am_eff_dw == 4'd6) || (am_eff_dw == 4'd8)) && cur_is_sys_mem;
            case (am_eff_dw)
                4'd1: ex_auth_kind_r <= AUTH_INTA;
                4'd3: ex_auth_kind_r <= AUTH_PROBE_W;
                4'd4: ex_auth_kind_r <= (ex_uop.mem_op == MEM_IO_RD) ? AUTH_IO_RD : AUTH_IO_WR;
                4'd6, 4'd7, 4'd8: ex_auth_kind_r <= AUTH_WR;
                default: ex_auth_kind_r <= AUTH_RD;
            endcase
        end

        if (load_ex_vipt_off_ce_k)
            ex_mem_off_r <= rep_pipe_addr_nold_dw
                          ? {rep_es_off_hi_r, ex_mem_off_r[11:0] + {8'd0, cur_rep_bytes}}
                          : (vipt_sel_m_dw ? m_r.mem_off : nxt_off_dw);
        if (load_ex_vipt_lin_ce_k)
            ex_mem_lin_r <= ex_lin_use_sec_dw ? sec_lin : ex_lin_nonsec_k;
        if (load_ex_vipt_vpn_ce_k) begin
            ex_tlb_vpn_r    <= ex_vpn_use_ms_dw ? ms_lin_w[31:12] : ex_vpn_nonms_k;
            ex_vipt_bytes_r <= rep_pipe_addr_nold_dw ? movs_nxt_bytes_w :
                               (vipt_sel_m_dw ? m_r.vipt_bytes : (rep_st_dw2_load_w ? 4'd4 : nxt_vbytes_dw));
        end
        // synthesis translate_off
        if (reset_n && m_vipt_can_res_w && (m_r.res_be != 4'h0) && (m_mem_lin_r[11:0] == e_phys_r[11:0]) && e_pre_st_commit_now && !e_st_split_r && !e_st_split_hi_r) begin
            if (e_st_covers_m_w !== ((m_r.res_be & ~e_st_be_w) == 4'h0))
                $fatal(1, "z486: e_st_covers_m_w=%b != ref=%b (m_be=%h e_be=%h m_vb=%0d e_b=%0d dw2=%b)",
                       e_st_covers_m_w, ((m_r.res_be & ~e_st_be_w) == 4'h0),
                       m_r.res_be, e_st_be_w, m_r.vipt_bytes, ex_dec_r.bytes, rep_dw2_r);
        end
        if (reset_n && (ms_uop_a.mem_op == MEM_STORE) && st_reuse_edi_w && e_vipt_ok && e_st_any_ok_r) begin
            if (st_reuse_align_ok_w !== (({1'b0, st_lin_lo_new_w[1:0]} + {1'b0, cur_bytes[2:0]}) <= 4'd4))
                $fatal(1, "z486: st_reuse_align_ok_w=%b != ref (lin=%h cur_b=%0d dw2=%b df=%b)",
                       st_reuse_align_ok_w, ex_mem_lin_r[1:0], cur_bytes, rep_dw2_r, EFLAGS[EFL_BIT_DF]);
        end
        // synthesis translate_on
        if (load_ex_vipt_seg_ce_k) begin
            ex_vipt_slim_eff_r      <= shared_vseg_lim_eff_w;
            ex_vipt_slim_pgoff_ok_r <= !shared_vseg_flags_w[14] && (shared_vseg_lim_eff_w[11:0] == 12'hFFF);
            ex_vipt_seg_r           <= vipt_sel_m_dw ? m_r.dec.eff_seg : nxt_vseg_dw;
            ex_vipt_ssel_hi_r       <= shared_vseg_sel_hi_w;
            ex_vipt_sflags_r        <= shared_vseg_flags_w;
        end

        if (m_to_e_pre) begin
            e_seg_vec_r  <= m_r.seg_vec;
            e_seg_err_r  <= m_r.seg_err;
            e_phys_r     <= m_raw_phys;
        end else if (load_sec_vipt_w) begin
            e_phys_r     <= {(ex_uop.sec_op == SEC_PUSH) ? ss_wr_pfn_r :
                             sec_is_st_ea_w              ? ea_wr_pfn_r : rep_es_pfn_r, sec_lin[11:0]};
        end else if (split_st_go_w) begin
            e_phys_r     <= {e_phys_r[31:12], e_phys_r[11:2] + 10'd1, 2'b00};
        end else if (!e_squash_w && (ex_state == EX_PRI_WR) && cur_is_x87_st64 && e_pre_st_commit_now) begin
            e_phys_r     <= {e_phys_r[31:12], e_phys_r[11:0] + 12'd4};
        end

        if (mem_val_ce_w) begin
            // synthesis translate_off
            if (mem_val_m_en_w && ((mem_val_mode_w != 2'd0) || mem_val_xchg_en_w))
                $fatal(1, "z486: mem_val_m_en_w collided with mem_val_mode_w=%0d xchg=%b in state=%0d",
                       mem_val_mode_w, mem_val_xchg_en_w, ex_state);
            if (!mv_use_cold_w && !mem_val_m_en_w && (mem_val_mode_w != 2'd3) && (ex_mv_vipt_fmt_r !== mv_fmt_dw))
                $fatal(1, "z486: ex_mv_vipt_fmt_r=%0d != mv_fmt_dw=%0d (ex_state=%0d rep=%b)",
                       ex_mv_vipt_fmt_r, mv_fmt_dw, ex_state, rep_pipe_r);
            if (mv_src_auth_dw && !mem_val_xchg_en_w && (ex_dec_r.mv_auth_fmt !== mv_fmt_dw))
                $fatal(1, "z486: ex_dec_r.mv_auth_fmt=%0d != mv_fmt_dw=%0d (ex_state=%0d)",
                       ex_dec_r.mv_auth_fmt, mv_fmt_dw, ex_state);
            // synthesis translate_on
            mem_val_r <= mv_nxt_dw;
        end
    end

    always_ff @(posedge clk) begin
        if (mem_val_ce_w) begin
            mem_val_hi_r <= mv_src_auth_dw ? mmu_auth_rdata64[63:32] : dcache_vipt_resolve_data_hi;
        end
    end

    // Isolated cold pri_other_k behind (* keep *) so alu_res_c & shxd_res_c enter ONE 4-input 1-LUT right at pri_res_r!
    wire pri_is_run_core_w = (ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE);
    wire pri_is_ldsec_w    = (ex_state == EX_RUN) && cur_is_load_to_sec;
    wire pri_is_latch_w    = pri_is_run_core_w && !pri_is_ldsec_w && cur_is_latch_wb;
    wire pri_is_fast_w     = pri_is_run_core_w && !pri_is_ldsec_w && !cur_is_latch_wb;
    wire pri_use_alu_w     = (pri_is_latch_w && latch_use_alu_c) || (pri_is_fast_w && core_fast_use_alu_c);
    wire pri_is_wait_w     = (ex_state == EX_SIDE_WAIT) || (ex_state == EX_X87_WAIT) || (ex_state == EX_PM_WAIT);
    wire pri_take_x87hi_w  = !e_squash_w && (ex_state == EX_PRI_WR) && cur_is_x87_st64 && e_pre_st_commit_now;
    wire pri_take_alu_w    = !pri_take_x87hi_w && !pri_is_wait_w && pri_use_alu_w;
    wire [31:0] pri_wait_res_w = (ex_state == EX_SIDE_WAIT) ? eu2_res :
                                 (ex_state == EX_X87_WAIT)  ? x87_res : pm_res;
    (* keep *) wire [31:0] pri_other_k =
        pri_take_x87hi_w                 ? x87_res_hi       :
        pri_is_wait_w                    ? pri_wait_res_w   :
        (ex_dec_r.latch_res_sel != 3'd0) ? cold_latch_res_c :
                                           core_fast_non_alu_c;

    // Pure-FF REP MOVS pipeline stay check (no redundant use_ms_cand_r -> severs 2.575ns wire from e_needs_vipt_probe_r!)
    wire rep_stay_align_ok_w = rep_dw2_r     ? (ex_mem_lin_r[1:0] <= 2'd2) :
                               ex_bytes_r[2] ? (ex_mem_lin_r[1:0] == 2'd0) :
                               ex_bytes_r[1] ? (ex_mem_lin_r[1:0] != 2'd1) : 1'b1;
    wire rep_pipe_stay_pre_w = rep_pipe_vipt_en && !dr7_any_en_r &&
                               (ex_uop.ucond == UCOND_REP_CONT) &&
                               !(rep_dw2_r ? rep_ecx_eq2_r : rep_ecx_eq1_r) &&
                               !single_step && !EFLAGS[EFL_BIT_TF] &&
                               !nmi_pend_now && !(intr && EFLAGS[EFL_BIT_IF]) && !throttle_hold &&
                               rep_es_valid_r && e_probe_w_ok_r && !e_seg_fault_r &&
                               (ex_mem_off_r[11:3] != 9'h1FF) &&
                               (ex_mem_lin_r[11:3] != 9'h1FF) &&
                               rep_stay_align_ok_w;

    // Pure e_pre_st_hit_w-free speculative JCC/RET mispredict squash (neither OP_JCC_REL nor OP_RET_NEAR is a store!)
    wire jcc_or_ret_mispred_c =
        e_can_chain_nost_c &&
        ((ex_dec_r.br_is_jcc_rel && (ex_mar_cc_true != ex_pred_taken)) ||
         (((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE)) && ex_dec_r.br_is_ret_near && ex_pred_taken && !ret_pred_eq_w));

    // Pre-encoded 3-bit retire next-state behind (* keep *): 100% e_pre_st_hit_w-free & folds jcc_or_ret_mispred_c!
    (* keep *) wire [2:0] ex_state_ret_code_k =
        !ex_uop.uop_end                                ? (ms_can_stream ? 3'd1 : 3'd2) :
        ((ret_take_tf || ret_take_db) && !single_step) ? 3'd4 :
        jcc_or_ret_mispred_c                           ? 3'd0 :
        (m_to_e_nost_c || m_to_e_st_c)                 ? 3'd1 :
                                                         3'd0;

    // Pure-state rollback pointer snapshot enables (ZERO skid_valid / iq_agi_e_hazard / ag_to_e_pre ->
    // kills S2 skid_valid -> ecx0[31] -1.353ns / -35.53ns TNS across 32 FFs!)
    (* keep, maxfan = 32 *) wire ex_save_ptrs_w = !e_squash_w && (
                               (ex_state == EX_IDLE) ||
                               (((ex_state == EX_MSROM_LAT) ||
                                 (ex_state == EX_RUN)       ||
                                 (ex_state == EX_EXEC_CORE)) && ex_first_uop));
    wire ex_cmps_save_esi_w = !e_squash_w && (ex_state == EX_EXEC_CORE) && cur_is_pure_load &&
                              rep_active && (ex_uop.addr_mode == ADDR_ESI) && (ex_uop.dst == REG_T0);

    // Reset-free rollback pointer snapshot FFs (eliminates 416-LE 5:1/7:1 reset+state muxes -> -200 ALMs real RTL!)
    always_ff @(posedge clk) begin
        if (ex_save_ptrs_w) begin
            esp0 <= gm[4];
            edi0 <= gm[7];
            ecx0 <= gm[1];
        end
        if (ex_save_ptrs_w || ex_cmps_save_esi_w) begin
            esi0 <= gm[6];
        end
    end

    // =========================================================================
    // Pre-combine ex_vipt_hit-free GPR lane enables for pointer GPRs (ECX/ESP/ESI/EDI) so e_ld_hit_gate_gpr
    // enters gpr[1,4,6,7]|ena through strictly ONE 3-input LUT (cuts 3 cascaded LUTs / -3.2ns off S1/S2!)
    (* keep *) wire [3:0] gpr_ptr_pre_k = {
        ret_fire_gpr_k && ptr_mod[7],
        ret_fire_gpr_k && ptr_mod[6],
        ret_fire_gpr_k && ptr_mod[4],
        ret_fire_gpr_k && ptr_mod[1]
    };
    (* keep *) wire [11:0] gpr_other_en_k = {
        pm_gpr_mod[7] || pwh1_next_c[23] || w0_m_r[23], pm_gpr_mod[7] || pwh1_next_c[22] || w0_m_r[22], pm_gpr_mod[7] || pwh1_next_c[21] || w0_m_r[21],
        pm_gpr_mod[6] || pwh1_next_c[20] || w0_m_r[20], pm_gpr_mod[6] || pwh1_next_c[19] || w0_m_r[19], pm_gpr_mod[6] || pwh1_next_c[18] || w0_m_r[18],
        pm_gpr_mod[4] || pwh1_next_c[14] || w0_m_r[14], pm_gpr_mod[4] || pwh1_next_c[13] || w0_m_r[13], pm_gpr_mod[4] || pwh1_next_c[12] || w0_m_r[12],
        pm_gpr_mod[1] || pwh1_next_c[5]  || w0_m_r[5],  pm_gpr_mod[1] || pwh1_next_c[4]  || w0_m_r[4],  pm_gpr_mod[1] || pwh1_next_c[3]  || w0_m_r[3]
    };

    // =========================================================================
    // Dedicated Single-Case ex_state FSM (ZERO post-case overrides -> severs EX_IDLE/a2_to_e_fault_fire/EFLAGS[9]
    // completely from EX_X87_WAIT and all non-IDLE one-hot bits -> kills -1.355ns S05 #1!)
    // =========================================================================
    ex_state_t ex_state_ret_normal_w, ex_disp_fast_st_w;
    always_comb begin
        case (ex_state_ret_code_k)
            3'd1:    ex_state_ret_normal_w = EX_RUN;
            3'd2:    ex_state_ret_normal_w = EX_MSROM_ADDR;
            3'd4:    ex_state_ret_normal_w = EX_PM_WAIT;
            default: ex_state_ret_normal_w = EX_IDLE;
        endcase
        if (cur_is_eu2_op)       ex_disp_fast_st_w = EX_SIDE_WAIT;
        else if (cur_is_x87_op)  ex_disp_fast_st_w = EX_X87_WAIT;
        else if (cur_is_pm_op)   ex_disp_fast_st_w = EX_PM_WAIT;
        else if (cur_is_aam_op)  ex_disp_fast_st_w = ((ex_uop.imm15 != BCD_AAD) && (ex_mar.imm[7:0] == 8'd0)) ? EX_PM_WAIT : EX_AAM_DIV;
        else if (cur_is_wbinvd)  ex_disp_fast_st_w = EX_WBINVD_DRN;
        else if (cur_is_latch_wb) ex_disp_fast_st_w = EX_PRI_WR;
        else if (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI) ex_disp_fast_st_w = EX_SEC_WR;
        else                     ex_disp_fast_st_w = ex_state;
    end

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            ex_state <= EX_IDLE;
        end else if (e_squash_w) begin
            ex_state <= EX_IDLE;
        end else begin
            case (ex_state)
                EX_IDLE: begin
                    if (ex_flush_pipe_r) begin
                    end else if (boundary_nmi) begin
                        ex_state <= EX_PM_WAIT;
                    end else if (boundary_irq) begin
                        ex_state <= EX_INTA_WAIT;
                    end else if (m_to_e_pre) begin
                        ex_state <= EX_RUN;
                    end else if (a2_to_e_fault_fire) begin
                        ex_state <= EX_PM_WAIT;
                    end else if (a2_to_e_msrom_fire) begin
                        ex_state <= EX_MSROM_LAT;
                    end
                end
                EX_MSROM_ADDR: ex_state <= EX_MSROM_LAT;
                EX_MSROM_LAT:  ex_state <= EX_RUN;
                EX_RUN: begin
                    if (x87_fast_m32_fire) begin
                        if (ret_fire_state_k) ex_state <= ex_state_ret_normal_w;
                    end else if (x87_need_pre && x87_pre_noop_skip) begin
                        ex_state <= EX_IDLE;
                    end else if (x87_need_pre && x87_pre_fault) begin
                        ex_state <= EX_PM_WAIT;
                    end else if (x87_need_pre && x87_pre_irq_abort) begin
                        ex_state <= EX_IDLE;
                    end else if (x87_need_pre && !x87_pre_ready) begin
                    end else if (ex_run_needs_ld_w) begin
                        if (!e_vipt_ok) begin
                        end else if (e_seg_fault_r) begin
                            ex_state <= EX_PM_WAIT;
                        end else if (e_from_m_r) begin
                            if (e_m_ld_ws_fwd_r) begin
                                ex_state <= EX_EXEC_CORE;
                            end else if (e_m_ld_retry_r) begin
                            end else begin
                                ex_state <= EX_AUTH_RD;
                            end
                        end else if (dcache_e_vipt_retry) begin
                        end else if (e_run_ld_hit_c) begin
                            ex_state <= cur_is_load_to_sec ? EX_SEC_WR : EX_EXEC_CORE;
                        end else begin
                            ex_state <= EX_AUTH_RD;
                        end
                    end else if (cur_is_probe_w) begin
                        if (!e_vipt_ok) begin
                        end else if (!e_probe_w_fast_ok_w) begin
                            ex_state <= EX_AUTH_RD;
                        end else if (ret_fire_state_k) begin
                            ex_state <= ex_state_ret_normal_w;
                        end
                    end else if (cur_is_io_mem) begin
                        ex_state <= EX_AUTH_RD;
                    end else if ((ex_is_x87_prep_st_r || ex_x87_is_st32_r || (cur_is_store_mem && !ex_run_st_fault && !cur_is_multi_ex && !cur_is_latch_wb)) && !e_vipt_ok) begin
                    end else if (do_dispatch_fast_nr_w) begin
                        ex_state <= ex_disp_fast_st_w;
                    end else if (do_dispatch_store_nr_w) begin
                        ex_state <= e_seg_fault_r ? EX_PM_WAIT : (e_pre_st_hit_w ? EX_SEC_WR : EX_SEC_WAIT);
                    end else if (fast_gp_fault_c) begin
                        ex_state <= EX_PM_WAIT;
                    end else if (ret_fire_state_k) begin
                        ex_state <= ex_state_ret_normal_w;
                    end
                end
                EX_RMW_PROBE: begin
                    if (mmu_auth_done) ex_state <= mmu_auth_fault ? EX_PM_WAIT : EX_AUTH_RD;
                end
                EX_AUTH_RD: begin
                    if (mmu_auth_done) begin
                        if (mmu_auth_fault)
                            ex_state <= EX_PM_WAIT;
                        else if (cur_is_pure_load && (ex_load_fmt_r == 3'd0) && ex_uop.uop_end)
                            ex_state <= ex_state_ret_normal_w;
                        else
                            ex_state <= EX_EXEC_CORE;
                    end
                end
                EX_EXEC_CORE: begin
                    if (!x87_fast_m32_fire && !cur_is_pure_load && cur_is_store_mem &&
                        !cur_is_multi_ex && !cur_is_latch_wb && !e_vipt_ok) begin
                    end else if (do_dispatch_fast_nr_w) begin
                        ex_state <= ex_disp_fast_st_w;
                    end else if (do_dispatch_store_nr_w) begin
                        ex_state <= e_seg_fault_r ? EX_PM_WAIT : (e_pre_st_hit_w ? EX_SEC_WR : EX_SEC_WAIT);
                    end else if (!x87_fast_m32_fire && !cur_is_pure_load && fast_gp_fault_c) begin
                        ex_state <= EX_PM_WAIT;
                    end else if (ret_fire_state_k) begin
                        ex_state <= ex_state_ret_normal_w;
                    end
                end
                EX_AAM_DIV: begin
                    if (ret_fire_state_k) ex_state <= ex_state_ret_normal_w;
                end
                EX_SIDE_WAIT: begin
                    if (eu2_done && eu2_div_fault) begin
                        ex_state <= EX_PM_WAIT;
                    end else if (eu2_done && (cur_is_store_mem || (ex_uop.op == OP_CMPXCHG_STEP))) begin
                        ex_state <= EX_PRI_WR;
                    end else if (ret_fire_state_k) begin
                        ex_state <= ex_state_ret_normal_w;
                    end
                end
                EX_X87_WAIT: begin
                    if (xmem_req && mmu_auth_done && mmu_auth_fault) begin
                        ex_state <= EX_PM_WAIT;
                    end else if (x87_done && x87_irq_abort) begin
                        ex_state <= EX_IDLE;
                    end else if (x87_done && x87_fault) begin
                        ex_state <= EX_PM_WAIT;
                    end else if (x87_done && cur_is_store_mem && !x87_sup_mem_wr) begin
                        ex_state <= EX_PRI_WR;
                    end else if (ret_fire_state_k) begin
                        ex_state <= ex_state_ret_normal_w;
                    end
                end
                EX_PRI_WR: begin
                    if (pri_abs_chk_r) begin
                    end else if (pri_fault_r) begin
                        ex_state <= EX_PM_WAIT;
                    end else if (!cur_is_store_mem) begin
                        if (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI) ex_state <= EX_SEC_WR;
                        else if (ret_fire_state_k) ex_state <= ex_state_ret_normal_w;
                    end else if (!e_vipt_ok) begin
                    end else if (e_seg_fault_r) begin
                        ex_state <= EX_PM_WAIT;
                    end else if (e_pre_st_hit_w) begin
                        if (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI || cur_is_x87_st64 || e_st_split_r) ex_state <= EX_SEC_WR;
                        else if (ret_fire_state_k) ex_state <= ex_state_ret_normal_w;
                    end else if (!e_st_hold_ok_w) begin
                        ex_state <= EX_SEC_WAIT;
                    end
                end
                EX_SEC_WR: begin
                    if (!e_vipt_ok) begin
                    end else if (e_seg_fault_r) begin
                        ex_state <= EX_PM_WAIT;
                    end else if (e_pre_st_hit_w) begin
                        if (ret_fire_state_k) begin
                            if (!ex_uop.uop_end && rep_pipe_stay_pre_w)
                                ex_state <= e_vipt_hit_eff ? EX_SEC_WR : EX_MSROM_ADDR;
                            else
                                ex_state <= ex_state_ret_normal_w;
                        end
                    end else if (!(e_st_any_ok_r && !dr7_any_en_r)) begin
                        ex_state <= EX_SEC_WAIT;
                    end
                end
                EX_SEC_WAIT: begin
                    if (mmu_auth_done && mmu_auth_fault) begin
                        ex_state <= EX_PM_WAIT;
                    end else if (mmu_auth_done && !ex_sec_is_second_r &&
                                 (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI)) begin
                        ex_state <= EX_SEC_WR;
                    end else if (ret_fire_state_k) begin
                        ex_state <= ex_state_ret_normal_w;
                    end
                end
                EX_PM_WAIT: begin
                    if (pm_done && (pm_wait_mode_r != 2'd0 || pm_faulted)) begin
                        ex_state <= EX_IDLE;
                    end else if (pm_done && cur_is_store_mem) begin
                        ex_state <= EX_PRI_WR;
                    end else if (ret_fire_state_k) begin
                        ex_state <= ex_state_ret_normal_w;
                    end
                end
                EX_INTA_WAIT: begin
                    if (mmu_auth_done) ex_state <= EX_PM_WAIT;
                end
                EX_WBINVD_DRN: begin
                    if (ret_fire_state_k) ex_state <= ex_state_ret_normal_w;
                end
                default: ex_state <= EX_IDLE;
            endcase
        end
    end

    // Dedicated single-bit e_needs_vipt_probe_r FSM (moves off |asdata to |d and puts ex_vipt_hit at ONE final 3-LUT -> kills -1.053ns S04!)
    logic en_vp_set_nohit_c, en_vp_clr_nohit_c;
    always_comb begin
        en_vp_set_nohit_c = 1'b0;
        en_vp_clr_nohit_c = 1'b0;
        if (e_squash_w || ex_flush_pipe_r || a2_to_e_fault_fire || a2_to_e_msrom_fire) begin
            en_vp_clr_nohit_c = 1'b1;
        end else if (m_to_e_pre) begin
            en_vp_clr_nohit_c = 1'b1;
        end else if (load_sec_nohit_w) begin
            en_vp_set_nohit_c =  sec_need_probe_k;
            en_vp_clr_nohit_c = !sec_need_probe_k;
        end else if (do_leg_vipt_probe_w) begin
            en_vp_clr_nohit_c = 1'b1;
        end else if (ret_fire_state_k) begin
            if (!ex_uop.uop_end) begin
                en_vp_set_nohit_c = !rep_pipe_stay_pre_w && ms_next_need_probe_k;
                en_vp_clr_nohit_c =  rep_pipe_stay_pre_w || !ms_next_need_probe_k;
            end else begin
                en_vp_clr_nohit_c = 1'b1;
            end
        end else if (do_dispatch_fast_nr_w) begin
            if (!cur_is_multi_ex && cur_is_latch_wb) begin
                en_vp_set_nohit_c = cur_is_store_mem && !e_vipt_ok;
                en_vp_clr_nohit_c = !(cur_is_store_mem && !e_vipt_ok);
            end else begin
                en_vp_clr_nohit_c = 1'b1;
            end
        end else if (do_dispatch_store_nr_w) begin
            en_vp_clr_nohit_c = 1'b1;
        end else begin
            case (ex_state)
                EX_MSROM_ADDR: en_vp_clr_nohit_c = 1'b1;
                EX_MSROM_LAT: begin
                    en_vp_set_nohit_c =  uop_uses_vipt_fn(ms_uop_a);
                    en_vp_clr_nohit_c = !uop_uses_vipt_fn(ms_uop_a);
                end
                EX_RUN: begin
                    if (x87_fast_m32_fire)
                        ; // retires
                    else if (x87_need_pre && (x87_pre_noop_skip || x87_pre_fault || x87_pre_irq_abort))
                        en_vp_clr_nohit_c = 1'b1;
                    else if (x87_need_pre && !x87_pre_ready)
                        ; // hold
                    else if (ex_run_needs_ld_w) begin
                        if (e_vipt_ok && !e_seg_fault_r && (e_from_m_r ? (e_m_ld_retry_r && !e_m_ld_ws_fwd_r) : dcache_e_vipt_retry))
                            en_vp_set_nohit_c = 1'b1;
                    end else if (cur_is_probe_w) begin
                        if (e_vipt_ok && !e_probe_w_fast_ok_w) en_vp_clr_nohit_c = 1'b1;
                    end else if (cur_is_io_mem || fast_gp_fault_c) begin
                        en_vp_clr_nohit_c = 1'b1;
                    end
                end
                EX_RMW_PROBE: if (mmu_auth_done && mmu_auth_fault) en_vp_clr_nohit_c = 1'b1;
                EX_AUTH_RD: begin
                    if (mmu_auth_done) begin
                        en_vp_set_nohit_c = !mmu_auth_fault && !e_vipt_ok && cur_is_store_mem;
                        en_vp_clr_nohit_c =  mmu_auth_fault ||  e_vipt_ok || !cur_is_store_mem;
                    end
                end
                EX_EXEC_CORE: if (!ex_x87_fast_m32_ok_r && !cur_is_pure_load && fast_gp_fault_c) en_vp_clr_nohit_c = 1'b1;
                EX_SIDE_WAIT: begin
                    if (eu2_done) begin
                        if (eu2_div_fault)
                            en_vp_clr_nohit_c = 1'b1;
                        else if (cur_is_store_mem || (ex_uop.op == OP_CMPXCHG_STEP)) begin
                            en_vp_set_nohit_c = cur_is_store_mem && !e_vipt_ok;
                            en_vp_clr_nohit_c = !(cur_is_store_mem && !e_vipt_ok);
                        end
                    end
                end
                EX_X87_WAIT: begin
                    if (xmem_req && mmu_auth_done && mmu_auth_fault)
                        en_vp_clr_nohit_c = 1'b1;
                    else if (x87_done) begin
                        if (x87_irq_abort || x87_fault)
                            en_vp_clr_nohit_c = 1'b1;
                        else if (cur_is_store_mem && !x87_sup_mem_wr) begin
                            en_vp_set_nohit_c = !e_vipt_ok;
                            en_vp_clr_nohit_c =  e_vipt_ok;
                        end
                    end
                end
                EX_PRI_WR: begin
                    if (!pri_abs_chk_r && (pri_fault_r || (cur_is_store_mem && e_vipt_ok && (e_seg_fault_r || (!e_pre_st_hit_w && !e_st_hold_ok_w)))))
                        en_vp_clr_nohit_c = 1'b1;
                end
                EX_SEC_WR: begin
                    if (e_vipt_ok && (e_seg_fault_r || (!e_pre_st_hit_w && !(e_st_any_ok_r && !dr7_any_en_r))))
                        en_vp_clr_nohit_c = 1'b1;
                end
                EX_SEC_WAIT: if (mmu_auth_done && mmu_auth_fault) en_vp_clr_nohit_c = 1'b1;
                EX_PM_WAIT:  if (pm_done && !((pm_wait_mode_r != 2'd0) || pm_faulted) && cur_is_store_mem) en_vp_set_nohit_c = 1'b1;
                default:     en_vp_clr_nohit_c = 1'b1;
            endcase
        end
    end
    (* keep *) wire en_vp_nohit_k = en_vp_set_nohit_c || (e_needs_vipt_probe_r && !en_vp_clr_nohit_c);
    (* keep *) wire en_vp_onhit_k = !e_squash_w && load_sec_onhit_w && sec_need_probe_k;
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) e_needs_vipt_probe_r <= 1'b0;
        else          e_needs_vipt_probe_r <= en_vp_nohit_k || (en_vp_onhit_k && e_vipt_hit_eff);
    end

    // Main Sequential Execution & Pipeline Control FSM
    // =========================================================================
    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            for (int i = 0; i < 8; i++) gpr[i] <= 32'd0;
            gpr[2]         <= 32'h0000_0303;
            w0_v_r         <= 1'b0;
            w0_v_ga_r      <= 1'b0;
            w0_v_gb_r      <= 1'b0;
            w0_idx_r       <= 3'd0;
            w0_lanes_r     <= 3'd0;
            w0_vl_r        <= 3'd0;
            w0_m_r         <= 24'd0;
            EIP            <= 32'h0000_FFF0;
            EFLAGS         <= EFL_FIXED;
            fres_v_r       <= 1'b0;
            fres_v_cc_r    <= 1'b0;
            CR0            <= 32'h0000_0010;
            pe_novm_r      <= 1'b0;
            pm_not_cpl0_r  <= 1'b0;
            CR2            <= 32'd0;
            CR3            <= 32'd0;
            for (int i = 0; i < 4; i++) DR03[i] <= 32'd0;
            DR6            <= 32'hFFFF_0FF0;
            DR7            <= 32'h0000_0400;

            segs[ZSEG_CS]   <= '{sel: 16'hF000, base: 32'hFFFF_0000, limit_raw: 20'h0FFFF,
                                 flags: z486_make_seg_flags(4'hB, 1'b1, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1)};
            segs[ZSEG_ES]   <= '{sel: 16'h0000, base: 32'h0000_0000, limit_raw: 20'h0FFFF,
                                 flags: z486_make_seg_flags(4'h3, 1'b1, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1)};
            segs[ZSEG_SS]   <= '{sel: 16'h0000, base: 32'h0000_0000, limit_raw: 20'h0FFFF,
                                 flags: z486_make_seg_flags(4'h3, 1'b1, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1)};
            segs[ZSEG_DS]   <= '{sel: 16'h0000, base: 32'h0000_0000, limit_raw: 20'h0FFFF,
                                 flags: z486_make_seg_flags(4'h3, 1'b1, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1)};
            segs[ZSEG_FS]   <= '{sel: 16'h0000, base: 32'h0000_0000, limit_raw: 20'h0FFFF,
                                 flags: z486_make_seg_flags(4'h3, 1'b1, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1)};
            segs[ZSEG_GS]   <= '{sel: 16'h0000, base: 32'h0000_0000, limit_raw: 20'h0FFFF,
                                 flags: z486_make_seg_flags(4'h3, 1'b1, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1)};
            segs[ZSEG_TR]   <= '{sel: 16'h0000, base: 32'h0000_0000, limit_raw: 20'h0FFFF,
                                 flags: z486_make_seg_flags(4'hB, 1'b0, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1)};
            segs[ZSEG_LDTR] <= '{sel: 16'h0000, base: 32'h0000_0000, limit_raw: 20'h0FFFF,
                                 flags: z486_make_seg_flags(4'h2, 1'b0, 2'd0, 1'b1, 1'b0, 1'b0, 1'b0)};
            gdtr_base      <= 32'd0;
            gdtr_limit     <= 16'hFFFF;
            idtr_base      <= 32'd0;
            idtr_limit     <= 16'h03FF;
            cpl            <= 2'd0;
            halted         <= 1'b0;
            dbg_first_done <= 1'b0;
            debug_ip       <= 32'h0000_FFF0;
            triple_fault_r <= 1'b0;

            prot_alt       <= 1'b0;
            prot_alt2      <= 1'b0;
            inhibit_irq    <= 1'b0;
            inhibit_tf     <= 1'b0;
            nmi_prev       <= 1'b0;
            nmi_latched    <= 1'b0;
            nmi_blocked    <= 1'b0;

            macro_eip          <= 32'h0000_FFF0;
            rep_active         <= 1'b0;
            trap_armed         <= 1'b0;
            branched_this_insn <= 1'b0;

            // synthesis translate_off
            ex_state_ref_r     <= EX_IDLE;
            // synthesis translate_on
            ex_x87_reg_ok_r      <= 1'b0;
            ex_x87_fnstsw_ok_r   <= 1'b0;
            ex_x87_fast_m32_ok_r  <= 1'b0;
            ex_x87_fast_st32_ok_r <= 1'b0;
            ex_side_mul_cnt_r    <= 2'd0;
            cs_limit_max_r     <= 1'b0;
            cs_limit_ge64k_r   <= 1'b1;
            gpr4_hi14_all1_r   <= 1'b0;
            gpr4_wr_prev_r     <= 1'b0;
            aam_is_aad_r       <= 1'b0;
            ex_in_msrom        <= 1'b0;
            ex_first_uop       <= 1'b0;
            cur_uip            <= 11'd0;
            call_uip           <= 11'd0;
            ex_pred_taken      <= 1'b0;
            ex_vipt_launched   <= 1'b0;
            ex_vipt_match_r    <= 1'b0;
            use_ms_cand_r      <= 1'b0;
            ex_sp_delta_r      <= 6'sd0;
            ex_si_delta_r      <= 5'sd0;
            ecx_neg5_r         <= 5'd0;
            ecx_lo5_z_r        <= 1'b1;
            ecx_lo5_1_r        <= 1'b0;
            pf_hold_r          <= 1'b0;
            x87_st_commit_r    <= 1'b0;
            ex_di_delta_r      <= 5'sd0;
            a1_valid_r         <= 1'b0;
            m_valid_r          <= 1'b0;
            m_ld_pr_ok_r       <= 1'b0;
            e_from_m_r         <= 1'b0;
            e_leg_probed_r     <= 1'b0;
            e_m_ld_hit_r       <= 1'b0;
            e_m_ld_retry_r     <= 1'b0;
            e_m_ld_ws_fwd_r    <= 1'b0;
            e_res_valid_r      <= 1'b0;
            rep_ecx_eq1_r      <= 1'b0;
            rep_ecx_eq2_r      <= 1'b0;
            rep_ecx_ge3_r      <= 1'b0;
            rep_ecx_ge4_r      <= 1'b0;
            e_ld_pr_ok_r       <= 1'b0;
            ex_ga_w0_lat_r     <= 3'd0;
            ex_gb_w0_lat_r     <= 3'd0;
            dcache_drained_q   <= 1'b0;
            e_st_any_ok_r      <= 1'b0;
            e_st_split_r       <= 1'b0;
            e_st_split_hi_r    <= 1'b0;
            ws_valid_r         <= 1'b0;
            ws_is_vga_r        <= 1'b0;
            ws_prot_or_mmio_r  <= 1'b0;
            ex_fused_v_r       <= 1'b0;
            w_fused_v_r        <= 1'b0;
            e_rd_tlb_ok_r      <= 1'b0;
            e_probe_w_ok_r     <= 1'b0;
            e_is_vga_r         <= 1'b0;
            e_seg_fault_r      <= 1'b0;
            e_seg_herr_r       <= 1'b0;
            rep_es_valid_r     <= 1'b0;
            rep_ds_valid_r     <= 1'b0;
            rep_pipe_r         <= 1'b0;
            rep_esi_dirty_r    <= 1'b0;
            rep_dw2_r          <= 1'b0;
            ss_wr_valid_r      <= 1'b0;
            ea_wr_valid_r      <= 1'b0;
            ex_sec_from_mem_r  <= 1'b0;
            pri_sup_wb_r       <= 1'b0;
            pri_br_res_r       <= 1'b0;
            pri_br_taken_r     <= 1'b0;
            pri_upd_szp_r      <= 1'b0;
            pri_force_flush_r  <= 1'b0;
            pri_halted_next_r  <= 1'b0;
            pri_cmpxchg_eax_r  <= 1'b0;
            pri_fault_r        <= 1'b0;
            pri_abs_chk_r      <= 1'b0;
            cs_changed_r       <= 1'b0;
            cs32_now_r         <= 1'b0;
            ss_base_hi_p1_r    <= 16'h0001;
            tlb_inv_q          <= 1'b0;
            bp_chk_done_r      <= 1'b0;
            bp_chk_lin_v_r     <= 1'b0;
            bp_chk_any_hit_r   <= 1'b0;
            bp_chk_hit_r       <= 4'd0;
            aam_cnt            <= 4'd0;

            ex_auth_req_r      <= 1'b0;
            ex_sec_is_second_r <= 1'b0;
            pm_wait_mode_r     <= 2'd0;
            ex_need_cs_flush_r <= 1'b0;
            smc_pending_r      <= 1'b0;
            smc_squash_r       <= 1'b0;
            dr7_any_en_r       <= 1'b0;
            skid_valid         <= 1'b0;

            x87_start_r        <= 1'b0;
            x87_wait_r         <= 1'b0;
            pm_suop_r          <= 1'b0;
            pm_sexc_r          <= 1'b0;
            pm_sirq_r          <= 1'b0;
            pm_eherr_r         <= 1'b0;
            pm_etrap_r         <= 1'b0;
            pm_ubytes_r        <= 4'd0;
            pm_evec_r          <= 8'd0;
            pm_ivec_r          <= 8'd0;
            pm_ezero_r         <= 1'b0;
            pm_eerr_r          <= 16'd0;
            ex_flush_v_r       <= 1'b0;
            ex_flush_pipe_r    <= 1'b0;
            ex_flush_wd_r      <= 1'b0;
            ex_flush_rsb_keep_r <= 1'b0;
            ex_flush_rsb_sp_r  <= 2'd0;
            ex_flush_rsb_cnt_r <= 3'd0;
            ex_flush_eip_r     <= 32'h0000_FFF0;
            ex_br_v_r          <= 1'b0;
            tlb_fa_r           <= 1'b0;
            tlb_ip_r           <= 1'b0;
            dbg_dclr_r         <= 1'b0;

            i_issue            <= 1'b0;
            i_first            <= 1'b0;
            exc_notify_valid   <= 1'b0;
            exc_notify_vec     <= 8'd0;
            exc_notify_err     <= 16'd0;
            irq_notify_valid   <= 1'b0;
            irq_notify_vec     <= 8'd0;
            dpi_uop_valid      <= 1'b0;
            dpi_uop_uip        <= 11'd0;
            dpi_uop_end        <= 1'b0;
            dpi_uop_faulted    <= 1'b0;
            dpi_uop_fvec       <= 8'd0;
            dpi_insn_valid     <= 1'b0;
        end else begin
            logic do_dispatch_fast_nr, do_dispatch_store_nr, do_leg_vipt_probe, rep_ds_keep_c, rep_ds_page_ok_c, rep_st_dw2_load_c;
            logic [12:0] rep_ds_lin_lo_nxt_c, rep_ds_off_lo_nxt_c;
            logic load_cand_ex, load_cand_ex_addr, load_m_to_ex, load_sec_vipt, auth_ld_preload;
            logic [3:0] auth_mode;
            logic [2:0] pri_mode;
            logic [1:0] mem_val_mode;
            do_dispatch_fast_nr    = 1'b0;
            do_dispatch_store_nr   = 1'b0;
            do_leg_vipt_probe      = 1'b0;
            rep_ds_keep_c          = rep_ds_valid_r && !dr7_any_en_r && rep_active && !ex_flush_pipe_r;
            rep_ds_lin_lo_nxt_c    = rep_ds_next_lin_lo_r;
            rep_ds_off_lo_nxt_c    = rep_ds_next_off_lo_r;
            rep_ds_page_ok_c       = 1'b0;
            rep_st_dw2_load_c      = 1'b0;
            load_cand_ex           = 1'b0;
            load_cand_ex_addr      = 1'b0;
            load_m_to_ex           = 1'b0;
            load_sec_vipt          = 1'b0;
            auth_ld_preload        = 1'b0;
            auth_mode              = 4'd0;
            pri_mode               = 3'd0;
            mem_val_mode           = 2'd0;

            x87_start_r      <= 1'b0;
            pm_suop_r        <= 1'b0;
            pm_sexc_r        <= 1'b0;
            pm_sirq_r        <= 1'b0;
            ex_flush_v_r        <= 1'b0;
            ex_flush_pipe_r     <= 1'b0;
            ex_flush_wd_r       <= 1'b0;
            ex_flush_rsb_keep_r <= 1'b0;
            ex_br_v_r        <= 1'b0;
            w_fused_v_r      <= 1'b0;
            if (!((ex_state == EX_RUN) && x87_need_pre && !x87_pre_ready))
                e_res_valid_r <= 1'b0;
            tlb_fa_r         <= 1'b0;
            tlb_ip_r         <= 1'b0;
            dbg_dclr_r       <= 1'b0;
            i_issue          <= 1'b0;
            i_first          <= 1'b0;
            exc_notify_valid <= 1'b0;
            irq_notify_valid <= 1'b0;
            dpi_uop_valid    <= 1'b0;
            dpi_uop_faulted  <= 1'b0;
            dpi_insn_valid   <= 1'b0;
            ex_vipt_match_r  <= 1'b0;
            e_ld_pr_ok_r     <= 1'b0;

            if (eu2_start && ((ex_uop.op == OP_MUL) || (ex_uop.op == OP_IMUL))) begin
                ex_side_mul_cnt_r <= 2'd1;
            end else if (eu2_start && ((ex_uop.op == OP_BSF) || (ex_uop.op == OP_BSR))) begin
                ex_side_mul_cnt_r <= 2'd2;
            end else if (ex_side_mul_cnt_r != 2'd0) begin
                ex_side_mul_cnt_r <= ex_side_mul_cnt_r - 2'd1;
            end
            // synthesis translate_off
            if ((ex_state == EX_SIDE_WAIT) && (ex_side_mul_cnt_r == 2'd1) && (!eu2_done || eu2_div_fault)) begin
                $fatal(1, "z486: ex_side_mul_cnt_r==1 mismatch with eu2_done=%0b fault=%0b", eu2_done, eu2_div_fault);
            end
            // synthesis translate_on
            if (nmi && !nmi_prev) nmi_latched <= 1'b1;
            nmi_prev <= nmi;
            if (smc_hit_all || x87_st_commit_now) smc_pending_r <= 1'b1;
            pf_hold_r       <= halted || pm_busy || ex_need_cs_flush_r;
            x87_st_commit_r <= x87_st_commit_now;
            if (mmu_auth_cr2_we) CR2 <= mmu_auth_cr2_val;
            pe_novm_r      <= CR0[0] && !EFLAGS[EFL_BIT_VM];
            pm_not_cpl0_r  <= CR0[0] && ((cpl != 2'd0) || EFLAGS[EFL_BIT_VM]);
            dr7_any_en_r   <= (DR7[7:0] != 8'd0);
            dcache_drained_q <= dcache_stores_drained && !ws_valid_r && !e_pre_st_commit_now;
            if (e_pre_st_commit_now) begin
                ws_valid_r        <= 1'b1;
                ws_is_vga_r       <= e_is_vga_r;
                ws_prot_or_mmio_r <= e_st_uma_prot_w || e_st_sh_mbx_w || e_st_dev_mmio_w;
            end else if (ws_drain_now_w) begin
                ws_valid_r        <= 1'b0;
            end
            if (load_pref_en_w) begin
                ex_ga_w0_lat_r <= 3'd0;
                ex_gb_w0_lat_r <= 3'd0;
            end else if (w0_v_r) begin
                ex_ga_w0_lat_r <= ex_ga_w0_lat_r | ex_ga_w0_match_r;
                ex_gb_w0_lat_r <= ex_gb_w0_lat_r | ex_gb_w0_match_r;
            end
            tlb_inv_q      <= tlb_flush_all || tlb_invlpg_valid;
            cs_limit_max_r   <= segs[ZSEG_CS].flags[6] && (segs[ZSEG_CS].limit_raw == 20'hFFFFF);
            cs_limit_ge64k_r <= segs[ZSEG_CS].flags[6] || (&segs[ZSEG_CS].limit_raw[15:0]);
            ss_base_hi_p1_r  <= segs[ZSEG_SS].base[31:16] + 16'd1;
            gpr4_hi14_all1_r <= &gpr[4][15:2];
            gpr4_wr_prev_r   <= pm_gpr_mod[4] || (ret_fire && ptr_mod[4]) ||
                                (|pwh1_next_c[14:12]) || (w0_v_r && (w0_idx_r == 3'd4));
            if (tlb_flush_all || tlb_invlpg_valid || (ex_state == EX_PM_WAIT) || ex_seg_or_sys_op_r ||
                (ex_uop.op == OP_SEG_LOAD_RM) || (ex_uop.op == OP_FLAGS_CTL) || (ex_uop.op == OP_SYS_OP)) begin
                ss_wr_valid_r <= 1'b0;
                ea_wr_valid_r <= 1'b0;
            end
            if (!rep_active || ex_flush_pipe_r || (ex_state == EX_IDLE) ||
                ((ex_state == EX_PM_WAIT) && pm_wb_rollback_ptrs)) begin
                rep_esi_dirty_r <= 1'b0;
            end else if (ex_cmps_save_esi_w) begin
                rep_esi_dirty_r <= 1'b1;
            end else if (!e_squash_w && ret_fire &&
                         (ex_uop.uop_end || ((ex_uop.op == OP_CMP) && (ex_uop.addr_mode == ADDR_EDI)))) begin
                rep_esi_dirty_r <= 1'b0;
            end
            if (!rep_active || ex_flush_pipe_r || (ex_state == EX_PM_WAIT)) begin
                rep_es_valid_r <= 1'b0;
                rep_ds_valid_r <= 1'b0;
                rep_pipe_r     <= 1'b0;
                rep_dw2_r      <= 1'b0;
            end
            if (rep_run_preread_w) begin
                rep_ecx_eq1_r <= ecx16_1_w && (!ex_mar.asz32 || ecxhi_z_w);
                rep_ecx_eq2_r <= ecx16_2_w && (!ex_mar.asz32 || ecxhi_z_w);
                rep_ecx_ge3_r <= ecx_ge3_w;
                rep_ecx_ge4_r <= ecx_ge4_w;
            end

            // 1-Entry Fall-Through D2 Skid Queue Update & Flat 2-LUT Stage-A1 / Stage-M Valid Tracking
            // (severs pm_sexc_r/x87_pre_mem_wait/boundary_int 10-branch cascade -> kills -0.365ns S02 #1 & -0.558ns S04 #2!)
            if (ex_flush_pipe_r) begin
                skid_valid       <= 1'b0;
                bp_chk_done_r    <= 1'b0;
                bp_chk_lin_v_r   <= 1'b0;
                bp_chk_any_hit_r <= 1'b0;
            end else begin
                if (!skid_valid) begin
                    if (d2_valid && !d2_can_take) skid_valid <= 1'b1;
                end else if (d2_can_take) begin
                    skid_valid <= 1'b0;
                end
                if (a2_to_m_for_mv) begin
                    bp_chk_done_r    <= 1'b0;
                    bp_chk_lin_v_r   <= 1'b0;
                    bp_chk_any_hit_r <= 1'b0;
                end
            end

            // Sever jcc_or_ret_mispred_c from a1_valid_r / m_valid_r (27+ copies): mispredict sets ex_flush_pipe_r<=1 and
            // ex_state<=EX_IDLE on Cycle T, so pure-FF ex_flush_pipe_r clears A1/M cleanly on Cycle T+1 with 0 cycle cost!
            if (ex_flush_pipe_r || e_squash_w || (ex_state == EX_INTA_WAIT) ||
                ((ex_state == EX_PM_WAIT) && (pm_wait_mode_r != 2'd0))) begin
                a1_valid_r   <= 1'b0;
                m_valid_r    <= 1'b0;
                m_ld_pr_ok_r <= 1'b0;
            end else begin
                if (iq_to_a1_fire)      a1_valid_r <= 1'b1;
                else if (a1_take_w)     a1_valid_r <= 1'b0;
                if (a2_to_m_for_mv) begin
                    m_valid_r    <= 1'b1;
                    m_ld_pr_ok_r <= !e_owns_pr_w && !m_wants_pr_w && a2_wants_pr_w && dcache_vipt_probe_accepted;
                end else if (m_to_e_fire) begin
                    m_valid_r    <= 1'b0;
                    m_ld_pr_ok_r <= 1'b0;
                end else if (m_valid_r && m_is_ld_or_rmw) begin
                    m_ld_pr_ok_r <= !e_owns_pr_w && m_wants_pr_w && dcache_vipt_probe_accepted;
                end
            end

            // Stage-W Architectural GPR Commit:
            // - gpr[0,2,3,5] have no ptr_mod -> 100% SEVERED from ex_vipt_hit!
            // - gpr[1,4,6,7] (ECX/ESP/ESI/EDI) use 1-LUT CE (gpr_other_en_k || (gpr_ptr_pre_k && e_ld_hit_gate_gpr)) -> -3.2ns!
            for (int i = 0; i < 8; i++) begin
                if (i == 1 || i == 4 || i == 6 || i == 7) begin
                    logic [1:0]  pi;
                    logic        ptr_en_eff;
                    logic [7:0]  nxt_b0, nxt_b1;
                    logic [15:0] nxt_hi16;
                    pi         = (i == 1) ? 2'd0 : (i == 4) ? 2'd1 : (i == 6) ? 2'd2 : 2'd3;
                    ptr_en_eff = gpr_ptr_pre_k[pi] && e_ld_hit_gate_gpr;
                    nxt_b0     = pm_gpr_mod[i] ? pm_gpr_val_c[i][7:0]   : ptr_en_eff ? ptr_val_c[i][7:0]   : pwh1_next_c[3*i + 0] ? lw1_next_c[7:0]   : w0_val_r[7:0];
                    nxt_b1     = pm_gpr_mod[i] ? pm_gpr_val_c[i][15:8]  : ptr_en_eff ? ptr_val_c[i][15:8]  : pwh1_next_c[3*i + 1] ? lw1_next_c[15:8]  : w0_val_r[15:8];
                    nxt_hi16   = pm_gpr_mod[i] ? pm_gpr_val_c[i][31:16] : ptr_en_eff ? ptr_val_c[i][31:16] : pwh1_next_c[3*i + 2] ? lw1_next_c[31:16] : w0_val_r[31:16];
                    if (gpr_other_en_k[3*pi + 0] || ptr_en_eff) begin
                        gpr[i][7:0] <= nxt_b0;
                        if (i == 1) begin
                            ecx_neg5_r  <= 5'd0 - nxt_b0[4:0];
                            ecx_lo5_z_r <= (nxt_b0[4:0] == 5'd0);
                            ecx_lo5_1_r <= (nxt_b0[4:0] == 5'd1);
                        end
                    end
                    if (gpr_other_en_k[3*pi + 1] || ptr_en_eff) gpr[i][15:8]  <= nxt_b1;
                    if (gpr_other_en_k[3*pi + 2] || ptr_en_eff) gpr[i][31:16] <= nxt_hi16;
                end else if (pm_gpr_mod[i]) begin
                    gpr[i] <= pm_gpr_val_c[i];
                end else begin
                    if (pwh1_next_c[3*i + 0])       gpr[i][7:0]   <= lw1_next_c[7:0];
                    else if (w0_m_r[3*i + 0])       gpr[i][7:0]   <= w0_val_r[7:0];

                    if (pwh1_next_c[3*i + 1])       gpr[i][15:8]  <= lw1_next_c[15:8];
                    else if (w0_m_r[3*i + 1])       gpr[i][15:8]  <= w0_val_r[15:8];

                    if (pwh1_next_c[3*i + 2])       gpr[i][31:16] <= lw1_next_c[31:16];
                    else if (w0_m_r[3*i + 2])       gpr[i][31:16] <= w0_val_r[31:16];
                end
            end
            // w0_val_r & fres_r updated in reset-free always_ff above (kills asdata -0.35ns!)
            // Co-located fanout-1 |d-pin Stage-W valid drivers (100% severed from l1_cache ex_vipt_hit!)
            begin
                logic pm_w0_c, w0_base_c;
                pm_w0_c   = (ex_state == EX_PM_WAIT) && pm_wb_gpr_we;
                w0_base_c = pm_w0_c || w0_v_next_c;
                w0_v_r    <= w0_base_c;
                w0_v_ga_r <= w0_base_c;
                w0_v_gb_r <= w0_base_c;
            end
            if ((ex_state == EX_PM_WAIT) && pm_wb_gpr_we) begin
                // synthesis translate_off
                if (w0_v_next_c) $fatal(1, "z486: pm_wb_gpr_we collided with w0_v_next_c!");
                // synthesis translate_on
                w0_idx_r   <= pm_wb_gpr_idx;
                w0_lanes_r <= 3'b111;
                w0_vl_r    <= 3'b111;
                w0_m_r     <= (24'd7 << ({2'b00, pm_wb_gpr_idx} + {1'b0, pm_wb_gpr_idx, 1'b0}));
            end else begin
                w0_idx_r   <= w0_idx_next_c;
                w0_lanes_r <= w0_lanes_next_c;
                w0_vl_r    <= w0_v_next_c ? w0_lanes_next_c : 3'd0;
                w0_m_r     <= pwh0_next_c;
            end

            if (fres_v_r) begin
                EFLAGS      <= eflags_arch;
                fres_v_r    <= 1'b0;
                fres_v_cc_r <= 1'b0;
            end

            // Apply PM engine atomic writebacks whenever EX_PM_WAIT is active
            if (ex_state == EX_PM_WAIT) begin
                if (pm_wb_cpl_we)  cpl    <= pm_wb_cpl;
                if (pm_wb_eip_we)  EIP    <= pm_wb_eip;
                if (pm_wb_efl_we) begin
                    EFLAGS      <= pm_wb_efl;
                    fres_v_r    <= 1'b0;
                    fres_v_cc_r <= 1'b0;
                end
                if (pm_wb_cr0_ts)  CR0[3] <= 1'b1;
                if (pm_wb_cr3_we)  CR3    <= pm_wb_cr3;
                if (pm_wb_dr6_we)  DR6    <= DR6 | 32'h0000_8000;
                if (pm_wb_dr7_clr) DR7    <= DR7 & ~32'h0000_0055;
                for (int s = 0; s < 6; s++) begin
                    if (pm_wb_seg_null_mask[s]) begin
                        segs[s] <= '{sel: 16'd0, base: 32'd0, limit_raw: 20'hFFFFF,
                                     flags: z486_make_seg_flags(4'd0, 1'b0, 2'd0, 1'b1, 1'b0, 1'b0, 1'b0)};
                        if (s == ZSEG_SS) ss_base_hi_p1_r <= 16'h0001;
                    end
                end
                if (pm_wb_prot_we) begin
                    prot_alt  <= pm_wb_palt;
                    prot_alt2 <= pm_wb_palt2;
                end
                if (pm_halted_set)   halted         <= 1'b1;
                if (pm_triple_fault) triple_fault_r <= 1'b1;
                if (pm_exc_fire) begin
                    exc_notify_valid <= 1'b1;
                    exc_notify_vec   <= pm_exc_fire_vec;
                    exc_notify_err   <= pm_exc_fire_err;
                    dpi_uop_faulted  <= 1'b1;
                    dpi_uop_fvec     <= pm_exc_fire_vec;
                end
            end

            // -----------------------------------------------------------------
            // 1. State-Specific Non-Retire Transitions & Store SMC Side-Effects
            // -----------------------------------------------------------------
            if (e_squash_w) begin
                // 1-cycle pipelined live-SMC or Stage-W fused Jcc mispredict flush
                smc_squash_r         <= 1'b0;
                // synthesis translate_off
                ex_state_ref_r       <= EX_IDLE;
                // synthesis translate_on
                EFLAGS               <= eflags_arch;
                fres_v_r             <= 1'b0;
                fres_v_cc_r          <= 1'b0;
                ex_sp_delta_r        <= 6'sd0;
                ex_si_delta_r        <= 5'sd0;
                ex_di_delta_r        <= 5'sd0;
                inhibit_irq          <= 1'b0;
                inhibit_tf           <= 1'b0;
                rep_active           <= 1'b0;
                use_ms_cand_r        <= 1'b0;
                e_from_m_r           <= 1'b0;
                e_leg_probed_r       <= 1'b0;
                e_m_ld_hit_r         <= 1'b0;
                e_m_ld_retry_r       <= 1'b0;
                e_m_ld_ws_fwd_r      <= 1'b0;
                e_res_valid_r        <= 1'b0;
                ex_fused_v_r         <= 1'b0;
                pri_cmpxchg_eax_r    <= 1'b0;
                ex_flush_v_r         <= 1'b1;
                ex_flush_pipe_r      <= 1'b1;
                smc_pending_r        <= 1'b0;
                EIP                  <= ex_flush_eip_r;
                macro_eip            <= ex_flush_eip_r;
                ex_flush_wd_r        <= 1'b1;
                ex_flush_rsb_keep_r  <= 1'b0;
            end else case (ex_state)
                EX_IDLE: begin
                    pri_cmpxchg_eax_r <= 1'b0;
                    if (ex_flush_pipe_r) begin
                        // Allow 1 cycle for flush to clear D1/D2/A1/M and stale EX state from speculative mispred
                        e_from_m_r     <= 1'b0;
                        e_leg_probed_r <= 1'b0;
                        e_m_ld_hit_r   <= 1'b0;
                        e_m_ld_retry_r <= 1'b0;
                        e_res_valid_r  <= 1'b0;
                        ex_sp_delta_r  <= 6'sd0;
                        ex_si_delta_r  <= 5'sd0;
                        ex_di_delta_r  <= 5'sd0;
                    end else if (boundary_nmi) begin
                        bp_chk_done_r    <= 1'b0;
                        bp_chk_lin_v_r   <= 1'b0;
                        bp_chk_any_hit_r <= 1'b0;
                        e_from_m_r       <= 1'b0;
                        e_leg_probed_r   <= 1'b0;
                        e_m_ld_hit_r     <= 1'b0;
                        e_m_ld_retry_r   <= 1'b0;
                        halted           <= 1'b0;
                        nmi_latched      <= 1'b0;
                        nmi_blocked      <= 1'b1;
                        macro_eip        <= EIP;
                        pm_sirq_r        <= 1'b1;
                        pm_ivec_r        <= 8'd2;
                        pm_wait_mode_r   <= 2'd3;
                        irq_notify_valid <= 1'b1;
                        irq_notify_vec   <= 8'd2;
                        // synthesis translate_off
                        ex_state_ref_r   <= EX_PM_WAIT;
                        // synthesis translate_on
                    end else if (boundary_irq) begin
                        bp_chk_done_r    <= 1'b0;
                        bp_chk_lin_v_r   <= 1'b0;
                        bp_chk_any_hit_r <= 1'b0;
                        e_from_m_r      <= 1'b0;
                        e_leg_probed_r  <= 1'b0;
                        e_m_ld_hit_r    <= 1'b0;
                        e_m_ld_retry_r  <= 1'b0;
                        halted          <= 1'b0;
                        macro_eip       <= EIP;
                        auth_mode       = 4'd1;
                        // synthesis translate_off
                        ex_state_ref_r  <= EX_INTA_WAIT;
                        // synthesis translate_on
                    end else if (m_to_e_pre) begin
                        bp_chk_done_r    <= 1'b0;
                        bp_chk_lin_v_r   <= 1'b0;
                        bp_chk_any_hit_r <= 1'b0;
                        // synthesis translate_off
                        ex_state_ref_r <= EX_RUN;
                        // synthesis translate_on
                    end else if (a2_to_e_fault_fire) begin
                        bp_chk_done_r    <= 1'b0;
                        bp_chk_lin_v_r   <= 1'b0;
                        bp_chk_any_hit_r <= 1'b0;
                        // synthesis translate_off
                        ex_state_ref_r <= EX_PM_WAIT;
                        // synthesis translate_on
                    end else if (a2_to_e_msrom_fire) begin
                        bp_chk_done_r    <= 1'b0;
                        bp_chk_lin_v_r   <= 1'b0;
                        bp_chk_any_hit_r <= 1'b0;
                        // synthesis translate_off
                        ex_state_ref_r <= EX_MSROM_LAT;
                        // synthesis translate_on
                        use_ms_cand_r  <= 1'b1;
                    end else if (!ex_flush_pipe_r && !halted && !throttle_hold &&
                                 !(single_step && dbg_first_done) && !boundary_int &&
                                 !m_live_w && a1_live_w && bp_chk_req && !bp_chk_done_r) begin
                        if (EFLAGS[EFL_BIT_RF]) begin
                            bp_chk_hit_r     <= 4'd0;
                            bp_chk_any_hit_r <= 1'b0;
                            bp_chk_done_r    <= 1'b1;
                            bp_chk_lin_v_r   <= 1'b0;
                        end else if (!bp_chk_lin_v_r) begin
                            bp_chk_lin_v_r <= 1'b1;
                        end else begin
                            bp_chk_hit_r     <= bp_chk_match_w;
                            bp_chk_any_hit_r <= (bp_chk_match_w != 4'd0);
                            bp_chk_done_r    <= 1'b1;
                            bp_chk_lin_v_r   <= 1'b0;
                        end
                    end
                end

                EX_MSROM_ADDR: begin
                    e_from_m_r           <= 1'b0;
                    e_leg_probed_r       <= 1'b0;
                    e_m_ld_hit_r         <= 1'b0;
                    e_m_ld_retry_r       <= 1'b0;
                    rep_dw2_r            <= 1'b0;
                    use_ms_cand_r        <= 1'b1;
                    ex_sp_delta_r        <= 6'sd0;
                    ex_si_delta_r        <= 5'sd0;
                    ex_di_delta_r        <= 5'sd0;
                    // synthesis translate_off
                    ex_state_ref_r       <= EX_MSROM_LAT;
                    // synthesis translate_on
                end

                EX_MSROM_LAT: begin
                    e_from_m_r           <= 1'b0;
                    e_leg_probed_r       <= !uop_uses_vipt_fn(ms_uop_a);
                    e_m_ld_hit_r         <= 1'b0;
                    e_m_ld_retry_r       <= 1'b0;
                    ex_vipt_launched     <= 1'b0;
                    ex_vipt_match_r      <= d2_vipt_preread;
                    use_ms_cand_r        <= !ms_uop_a.uop_end;
                    load_cand_ex          = 1'b1;
                    load_cand_ex_addr     = 1'b1;
                    // synthesis translate_off
                    ex_state_ref_r       <= EX_RUN;
                    // synthesis translate_on
                end

                EX_RUN: begin
                    if (ex_first_uop) begin
                        i_first      <= 1'b1;
                        ex_first_uop <= 1'b0;
                    end

                    if (x87_fast_m32_fire) begin
                        // 1-cycle m32fp/i32 direct launch from Stage-M pre-resolved mem_val_r!
                    end else if (x87_need_pre && x87_pre_noop_skip) begin
                        logic [31:0] ne_n;
                        ne_n = cur_cs32_now ? cur_next_eip_raw : {16'd0, cur_next_eip_raw[15:0]};
                        EIP            <= ne_n;
                        EFLAGS         <= eflags_arch & ~(32'd1 << EFL_BIT_RF);
                        fres_v_r       <= 1'b0;
                        fres_v_cc_r    <= 1'b0;
                        dbg_first_done <= 1'b1;
                        debug_ip       <= ne_n;
                        dpi_uop_valid  <= 1'b1;
                        dpi_uop_uip    <= cur_uip;
                        dpi_uop_end    <= 1'b1;
                        dpi_insn_valid       <= 1'b1;
                        use_ms_cand_r        <= 1'b0;
                        e_from_m_r           <= 1'b0;
                        e_leg_probed_r       <= 1'b0;
                        e_m_ld_hit_r         <= 1'b0;
                        e_m_ld_retry_r       <= 1'b0;
                        ex_sp_delta_r        <= 6'sd0;
                        ex_si_delta_r        <= 5'sd0;
                        ex_di_delta_r        <= 5'sd0;
                        // synthesis translate_off
                        ex_state_ref_r       <= EX_IDLE;
                        // synthesis translate_on
                    end else if (x87_need_pre && x87_pre_fault) begin
                        start_fault0_task(x87_pre_vec, 1'b0);
                    end else if (x87_need_pre && x87_pre_irq_abort) begin
                        EIP            <= macro_eip;
                        ex_flush_v_r   <= 1'b1;
                        ex_flush_pipe_r <= 1'b1;
                        ex_flush_eip_r <= macro_eip;
                        use_ms_cand_r  <= 1'b0;
                        e_from_m_r           <= 1'b0;
                        e_leg_probed_r       <= 1'b0;
                        e_m_ld_hit_r         <= 1'b0;
                        e_m_ld_retry_r       <= 1'b0;
                        ex_sp_delta_r        <= 6'sd0;
                        ex_si_delta_r        <= 5'sd0;
                        ex_di_delta_r        <= 5'sd0;
                        // synthesis translate_off
                        ex_state_ref_r       <= EX_IDLE;
                        // synthesis translate_on
                    end else if (x87_need_pre && !x87_pre_ready) begin
                        // Hold in EX_RUN until x87 settles
                    end else if (ex_run_needs_ld_w) begin
                        if (!e_vipt_ok) begin
                            if (!vipt_owner_is_m) begin
                                do_leg_vipt_probe = 1'b1;
                            end
                        end else if (e_seg_fault_r) begin
                            start_fault_task(e_seg_vec_r, e_seg_herr_r, e_seg_err_r);
                        end else if (e_from_m_r) begin
                            auth_ld_preload = 1'b1;
                            if (e_m_ld_ws_fwd_r) begin
                                // 2-cycle W->E STLF for back-to-back dependent same-address RMW/load (zero LUTs on Stage-E ALU!):
                                mem_val_mode         = 2'd3;
                                e_m_ld_retry_r       <= 1'b0;
                                e_m_ld_ws_fwd_r      <= 1'b0;
                                ex_x87_fast_m32_ok_r <= ex_x87_is_m32_r && x87_fast_m32_ready;
                                // synthesis translate_off
                                ex_state_ref_r       <= EX_EXEC_CORE;
                                // synthesis translate_on
                            end else if (e_m_ld_retry_r) begin
                                // Transient Stage-M retry (missing preread, partial/RW/E->M store conflict): re-probe cleanly in E
                                e_from_m_r     <= 1'b0;
                                e_leg_probed_r <= 1'b0;
                                e_m_ld_retry_r <= 1'b0;
                                e_res_valid_r  <= 1'b0;
                            end else begin
                                if (cur_is_rmw) begin
                                    e_from_m_r     <= 1'b0;
                                    e_leg_probed_r <= 1'b0;
                                end
                                ex_auth_req_r        <= 1'b1;
                                // synthesis translate_off
                                ex_state_ref_r       <= EX_AUTH_RD;
                                // synthesis translate_on
                            end
                        end else begin
                            // Legacy / MSROM / retried load resolve in Stage E
                            auth_ld_preload      = 1'b1;
                            ex_x87_fast_m32_ok_r <= ex_x87_is_m32_r && x87_fast_m32_ready;
                            mem_val_mode          = 2'd1;
                            if (dcache_e_vipt_retry) begin
                                e_from_m_r           <= 1'b0;
                                e_leg_probed_r       <= 1'b0;
                                e_res_valid_r        <= 1'b0;
                            end else if (e_run_ld_hit_c) begin
                                if (cur_is_load_to_sec) begin
                                    if (rep_active && sec_is_st_edi_w) begin
                                        rep_ds_keep_c        = !e_is_vga_r && !dr7_any_en_r &&
                                                               ex_vipt_slim_pgoff_ok_r &&
                                                               !(CR0[18] && EFLAGS[EFL_BIT_AC] && (cpl == 2'd3));
                                        rep_ds_valid_r       <= rep_ds_keep_c;
                                        rep_ds_lin_lo_nxt_c   = {1'b0, cur_mem_lin[11:0]} + {9'd0, cur_bytes};
                                        rep_ds_off_lo_nxt_c   = {1'b0, cur_mem_off[11:0]} + {9'd0, cur_bytes};
                                    end
                                    pri_mode       = 3'd1;
                                    load_sec_vipt  = 1'b1;
                                    e_from_m_r     <= 1'b0;
                                    e_leg_probed_r <= 1'b0;
                                    // synthesis translate_off
                                    ex_state_ref_r <= EX_SEC_WR;
                                    // synthesis translate_on
                                end else begin
                                    if (rep_active && (ex_uop.addr_mode == ADDR_ESI)) begin
                                        rep_ds_valid_r <= !e_is_vga_r && !dr7_any_en_r &&
                                                          ex_vipt_slim_pgoff_ok_r &&
                                                          !(CR0[18] && EFLAGS[EFL_BIT_AC] && (cpl == 2'd3));
                                    end else if (rep_active && (ex_uop.addr_mode == ADDR_EDI) && (ex_vipt_seg_r == ZSEG_ES)) begin
                                        rep_es_valid_r <= !e_is_vga_r && !dr7_any_en_r &&
                                                          ex_vipt_slim_pgoff_ok_r &&
                                                          !(CR0[18] && EFLAGS[EFL_BIT_AC] && (cpl == 2'd3));
                                    end
                                    // synthesis translate_off
                                    ex_state_ref_r <= EX_EXEC_CORE;
                                    // synthesis translate_on
                                end
                            end else begin
                                if (cur_is_rmw) begin
                                    e_from_m_r     <= 1'b0;
                                    e_leg_probed_r <= 1'b0;
                                end
                                ex_auth_req_r        <= 1'b1;
                                // synthesis translate_off
                                ex_state_ref_r       <= EX_AUTH_RD;
                                // synthesis translate_on
                            end
                        end
                    end else if (cur_is_probe_w) begin
                        if (!e_vipt_ok) begin
                            if (!vipt_owner_is_m) do_leg_vipt_probe = 1'b1;
                        end else if (!e_probe_w_fast_ok_w) begin
                            auth_mode = 4'd3;
                            // synthesis translate_off
                            ex_state_ref_r <= EX_AUTH_RD;
                            // synthesis translate_on
                        end
                    end else if (cur_is_io_mem) begin
                        auth_mode = 4'd4;
                        // synthesis translate_off
                        ex_state_ref_r <= EX_AUTH_RD;
                        // synthesis translate_on
                    end else if ((ex_is_x87_prep_st_r || ex_x87_is_st32_r || (cur_is_store_mem && !ex_run_st_fault && !cur_is_multi_ex && !cur_is_latch_wb)) && !e_vipt_ok) begin
                        if (!vipt_owner_is_m) do_leg_vipt_probe = 1'b1;
                    end else if (!(ex_x87_reg_ok_r || ex_x87_fnstsw_ok_r || (e_m_ld_hit_r && cur_is_pure_load)) &&
                                 (cur_is_multi_ex || cur_is_latch_wb || (!cur_is_store_mem && ex_has_sec_wr_r))) begin
                        do_dispatch_fast_nr = 1'b1;
                    end else if (!(ex_x87_reg_ok_r || ex_x87_fnstsw_ok_r || (e_m_ld_hit_r && cur_is_pure_load)) &&
                                 cur_is_store_mem && !ex_run_st_fault &&
                                 (e_seg_fault_r || (e_pre_st_hit_w ? (ex_has_sec_wr_r || e_st_split_r) : !e_st_hold_ok_w))) begin
                        do_dispatch_store_nr = 1'b1;
                    end else if (fast_gp_fault_c) begin
                        start_fault0_task(8'd13, 1'b1);
                    end
                end

                EX_RMW_PROBE: begin
                    if (mmu_auth_done) begin
                        ex_auth_req_r <= 1'b0;
                        if (mmu_auth_fault) begin
                            start_fault_task(mmu_auth_fvec, mmu_auth_fherr, mmu_auth_ferr);
                        end else begin
                            auth_mode = 4'd5;
                            // synthesis translate_off
                            ex_state_ref_r <= EX_AUTH_RD;
                            // synthesis translate_on
                        end
                    end
                end

                EX_AUTH_RD: begin
                    if (mmu_auth_done) begin
                        ex_auth_req_r <= 1'b0;
                        if (mmu_auth_fault) begin
                            start_fault_task(mmu_auth_fvec, mmu_auth_fherr, mmu_auth_ferr);
                        end else if (cur_is_pure_load && (ex_load_fmt_r == 3'd0) && ex_uop.uop_end) begin
                            if (ex_first_uop) begin
                                i_first      <= 1'b1;
                                ex_first_uop <= 1'b0;
                            end
                        end else begin
                            mem_val_mode = 2'd2;
                            ex_x87_fast_m32_ok_r <= ex_x87_is_m32_r && x87_fast_m32_ready;
                            // synthesis translate_off
                            ex_state_ref_r       <= EX_EXEC_CORE;
                            // synthesis translate_on
                        end
                    end
                end

                EX_EXEC_CORE: begin
                    if (ex_first_uop) begin
                        i_first      <= 1'b1;
                        ex_first_uop <= 1'b0;
                    end
                    if (!ex_x87_fast_m32_ok_r && !cur_is_pure_load && cur_is_store_mem &&
                        !cur_is_multi_ex && !cur_is_latch_wb && !e_vipt_ok) begin
                        if (!vipt_owner_is_m) do_leg_vipt_probe = 1'b1;
                    end else if (!ex_x87_fast_m32_ok_r && !cur_is_pure_load &&
                                 (cur_is_multi_ex || cur_is_latch_wb || (!cur_is_store_mem && ex_has_sec_wr_r))) begin
                        do_dispatch_fast_nr = 1'b1;
                    end else if (!ex_x87_fast_m32_ok_r && !cur_is_pure_load &&
                                 cur_is_store_mem &&
                                 (e_seg_fault_r || (e_pre_st_hit_w ? (ex_has_sec_wr_r || e_st_split_r) : !e_st_hold_ok_w))) begin
                        do_dispatch_store_nr = 1'b1;
                    end else if (!ex_x87_fast_m32_ok_r && !cur_is_pure_load && fast_gp_fault_c) begin
                        start_fault0_task(8'd13, 1'b1);
                    end
                end

                EX_AAM_DIV: begin
                    if (aam_cnt != 4'd0) begin
                        aam_cnt <= aam_cnt - 4'd1;
                    end
                end

                EX_SIDE_WAIT: begin
                    if (eu2_done) begin
                        if (eu2_div_fault) begin
                            start_fault0_task(8'd0, 1'b0);
                        end else begin
                            if (cur_is_store_mem || (ex_uop.op == OP_CMPXCHG_STEP)) begin
                                pri_mode             = 3'd2;
                                e_leg_probed_r       <= cur_is_store_mem && e_vipt_ok;
                                e_from_m_r           <= 1'b0;
                                // synthesis translate_off
                                ex_state_ref_r       <= EX_PRI_WR;
                                // synthesis translate_on
                            end
                        end
                    end
                end

                EX_X87_WAIT: begin
                    if (xmem_req && mmu_auth_done && mmu_auth_fault) begin
                        start_fault_task(mmu_auth_fvec, mmu_auth_fherr, mmu_auth_ferr);
                    end else if (x87_done) begin
                        if (x87_irq_abort) begin
                            EIP            <= macro_eip;
                            ex_flush_v_r   <= 1'b1;
                            ex_flush_pipe_r <= 1'b1;
                            ex_flush_eip_r <= macro_eip;
                            use_ms_cand_r  <= 1'b0;
                            e_from_m_r     <= 1'b0;
                            e_leg_probed_r <= 1'b0;
                            ex_sp_delta_r  <= 6'sd0;
                            ex_si_delta_r  <= 5'sd0;
                            ex_di_delta_r  <= 5'sd0;
                            // synthesis translate_off
                            ex_state_ref_r <= EX_IDLE;
                            // synthesis translate_on
                        end else if (x87_fault) begin
                            start_fault0_task(x87_fvec, 1'b0);
                        end else begin
                            if (cur_is_store_mem && !x87_sup_mem_wr) begin
                                pri_mode             = 3'd3;
                                e_leg_probed_r       <= e_vipt_ok;
                                e_from_m_r           <= 1'b0;
                                // synthesis translate_off
                                ex_state_ref_r       <= EX_PRI_WR;
                                // synthesis translate_on
                            end
                        end
                    end
                end

                EX_PRI_WR: begin
                    if (pri_abs_chk_r) begin
                        logic signed [31:0] b_idx_s, b_lo_s, b_hi_s;
                        b_idx_s = (ex_sz_r == 2'd1) ? {{16{pri_res_r[15]}}, pri_res_r[15:0]} : pri_res_r;
                        b_lo_s  = (ex_sz_r == 2'd1) ? {{16{t[0][15]}}, t[0][15:0]}           : t[0];
                        b_hi_s  = (ex_sz_r == 2'd1) ? {{16{t[1][15]}}, t[1][15:0]}           : t[1];
                        pri_abs_chk_r <= 1'b0;
                        if ((ex_uop.op == OP_BOUND) ? ((b_idx_s < b_lo_s) || (b_idx_s > b_hi_s))
                                                    : (pri_br_tgt_r > cs_limit_r)) begin
                            pri_fault_r <= 1'b1;
                        end
                    end else if (pri_fault_r) begin
                        start_fault0_task(pri_fvec_r, pri_fherr_r);
                    end else if (!cur_is_store_mem) begin
                        if (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI) begin
                            load_sec_vipt  = 1'b1;
                            e_from_m_r     <= 1'b0;
                            e_leg_probed_r <= 1'b0;
                            // synthesis translate_off
                            ex_state_ref_r <= EX_SEC_WR;
                            // synthesis translate_on
                        end
                    end else if (!e_vipt_ok) begin
                        if (!vipt_owner_is_m) do_leg_vipt_probe = 1'b1;
                    end else if (e_seg_fault_r) begin
                        start_fault_task(e_seg_vec_r, e_seg_herr_r, e_seg_err_r);
                    end else if (e_pre_st_hit_w) begin
                        if (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI) begin
                            load_sec_vipt  = 1'b1;
                            e_from_m_r     <= 1'b0;
                            e_leg_probed_r <= 1'b0;
                            // synthesis translate_off
                            ex_state_ref_r <= EX_SEC_WR;
                            // synthesis translate_on
                        end else if (cur_is_x87_st64 || e_st_split_r) begin
                            // synthesis translate_off
                            ex_state_ref_r <= EX_SEC_WR;
                            // synthesis translate_on
                        end
                    end else if (!e_st_hold_ok_w) begin
                        auth_mode            = 4'd6;
                        ex_sec_is_second_r   <= 1'b0;
                        // synthesis translate_off
                        ex_state_ref_r       <= EX_SEC_WAIT;
                        // synthesis translate_on
                    end
                end

                EX_SEC_WR: begin
                    if (!e_vipt_ok) begin
                        if (!vipt_owner_is_m) begin
                            do_leg_vipt_probe = 1'b1;
                            if (rep_active && (ex_uop.sec_op == SEC_ST_EDI)) begin
                                logic       rp_en0_c;
                                logic [2:0] rp_b0_c;
                                rp_en0_c = rep_ds_keep_c && !rep_ds_next_lin_lo_r[12] && !rep_ds_next_off_lo_r[12] &&
                                           (rep_ds_next_off_lo_r[11:3] != 9'h1FF) && !EFLAGS[EFL_BIT_DF] &&
                                           d2_vipt_preread && dcache_vipt_probe_accepted;
                                rp_b0_c  = (rep_ds_next_lin_lo_r[1:0] == 2'b00) ? 3'd4 : cur_bytes[2:0];
                                rep_es_valid_r  <= !dr7_any_en_r && ex_vipt_slim_pgoff_ok_r;
                                rep_pipe_r      <= rp_en0_c;
                                ex_vipt_match_r <= rp_en0_c;
                                e_res_valid_r   <= rp_en0_c && ((rep_ds_next_lin_lo_r[5:2] != 4'b1111) || (({1'b0, rep_ds_next_lin_lo_r[1:0]} + {1'b0, rp_b0_c}) <= 4'd4));
                                rep_ecx_eq1_r   <= ecx16_1_w && (!ex_mar.asz32 || ecxhi_z_w);
                                rep_ecx_eq2_r   <= ecx16_2_w && (!ex_mar.asz32 || ecxhi_z_w);
                                rep_ecx_ge3_r   <= ecx_ge3_w;
                                rep_ecx_ge4_r   <= ecx_ge4_w;
                            end
                        end
                    end else if (e_seg_fault_r) begin
                        rep_es_valid_r <= 1'b0;
                        rep_pipe_r     <= 1'b0;
                        start_fault_task(e_seg_vec_r, e_seg_herr_r, e_seg_err_r);
                    end else if (e_pre_st_hit_w) begin
                        // Populate ss_wr_valid_r / ea_wr_valid_r on retire using REGISTERED e_probe_w_ok_r / e_phys_r / e_is_vga_r
                        // (severs z486_mmu_arb fast_wr_ok -> vipt_probe_w_ok_out from ss_wr_valid_r & ea_wr_valid_r -5.5ns S2!)
                        if (!e_probe_w_ok_r) rep_es_valid_r <= 1'b0;
                        if ((ex_uop.sec_op == SEC_PUSH) && !tlb_flush_all && !tlb_invlpg_valid) begin
                            ss_wr_valid_r   <= e_probe_w_ok_r && !dr7_any_en_r &&
                                               ex_vipt_slim_pgoff_ok_r &&
                                               !(CR0[18] && EFLAGS[EFL_BIT_AC] && (cpl == 2'd3));
                        end else if (sec_is_st_ea_w && !tlb_flush_all && !tlb_invlpg_valid) begin
                            ea_wr_valid_r   <= e_probe_w_ok_r && !dr7_any_en_r &&
                                               ex_vipt_slim_pgoff_ok_r &&
                                               !(CR0[18] && EFLAGS[EFL_BIT_AC] && (cpl == 2'd3));
                        end
                    end else begin
                        if (e_st_any_ok_r && !dr7_any_en_r) begin
                            if (rep_pipe_r) begin
                                logic       rp_hold_c;
                                logic [2:0] rp_hb_c;
                                rp_hold_c       = d2_vipt_preread && dcache_vipt_probe_accepted;
                                rp_hb_c         = (rep_ds_next_lin_lo_r[1:0] == 2'b00) ? 3'd4 : cur_bytes[2:0];
                                rep_pipe_r      <= rp_hold_c;
                                ex_vipt_match_r <= rp_hold_c;
                                e_res_valid_r   <= rp_hold_c && ((rep_ds_next_lin_lo_r[5:2] != 4'b1111) || (({1'b0, rep_ds_next_lin_lo_r[1:0]} + {1'b0, rp_hb_c}) <= 4'd4));
                            end
                        end else begin
                            rep_pipe_r           <= 1'b0;
                            rep_es_valid_r       <= 1'b0;
                            auth_mode            = 4'd7;
                            ex_sec_is_second_r   <= 1'b1;
                            // synthesis translate_off
                            ex_state_ref_r       <= EX_SEC_WAIT;
                            // synthesis translate_on
                        end
                    end
                end

                EX_SEC_WAIT: begin
                    if (mmu_auth_done) begin
                        ex_auth_req_r <= 1'b0;
                        if (mmu_auth_fault) begin
                            start_fault_task(mmu_auth_fvec, mmu_auth_fherr, mmu_auth_ferr);
                        end else begin
                            if (!ex_sec_is_second_r &&
                                (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI)) begin
                                rep_ds_keep_c      = 1'b0;
                                load_sec_vipt      = 1'b1;
                                e_from_m_r        <= 1'b0;
                                e_leg_probed_r    <= 1'b0;
                                // synthesis translate_off
                                ex_state_ref_r    <= EX_SEC_WR;
                                // synthesis translate_on
                            end
                        end
                    end
                end

                EX_PM_WAIT: begin
                    use_ms_cand_r <= 1'b0;
                    if (pm_done) begin
                        logic [31:0] pm_eip_now;
                        pm_eip_now = pm_wb_eip_we ? pm_wb_eip : EIP;
                        if (pm_wait_mode_r != 2'd0 || pm_faulted) begin
                            ex_flush_v_r   <= 1'b1;
                            ex_flush_pipe_r <= 1'b1;
                            ex_flush_eip_r <= pm_eip_now;
                            ex_flush_wd_r  <= smc_active_now;
                            smc_pending_r  <= 1'b0;
                            dbg_first_done <= 1'b1;
                            debug_ip       <= pm_eip_now;
                            if (pm_wait_mode_r == 2'd1 || pm_faulted) dpi_insn_valid <= 1'b1;
                            use_ms_cand_r  <= 1'b0;
                            e_from_m_r     <= 1'b0;
                            e_leg_probed_r <= 1'b0;
                            ex_sp_delta_r  <= 6'sd0;
                            ex_si_delta_r  <= 5'sd0;
                            ex_di_delta_r  <= 5'sd0;
                            // synthesis translate_off
                            ex_state_ref_r <= EX_IDLE;
                            // synthesis translate_on
                        end else begin
                            if (ex_uop.op == OP_FLAGS_CTL && ex_uop.imm15 == FCTL_IRET_COMMIT) begin
                                nmi_blocked <= 1'b0;
                            end
                            if (cur_is_store_mem) begin
                                pri_mode             = 3'd4;
                                e_from_m_r           <= 1'b0;
                                e_leg_probed_r       <= 1'b0;
                                // synthesis translate_off
                                ex_state_ref_r       <= EX_PRI_WR;
                                // synthesis translate_on
                            end
                        end
                    end
                end

                EX_INTA_WAIT: begin
                    if (mmu_auth_done) begin
                        ex_auth_req_r    <= 1'b0;
                        pm_sirq_r        <= 1'b1;
                        pm_ivec_r        <= mmu_auth_rdata64[7:0];
                        pm_wait_mode_r   <= 2'd3;
                        irq_notify_valid <= 1'b1;
                        irq_notify_vec   <= mmu_auth_rdata64[7:0];
                        // synthesis translate_off
                        ex_state_ref_r   <= EX_PM_WAIT;
                        // synthesis translate_on
                    end
                end

                EX_WBINVD_DRN: ;

                default: begin
                    use_ms_cand_r        <= 1'b0;
                    e_from_m_r           <= 1'b0;
                    e_leg_probed_r       <= 1'b0;
                    ex_sp_delta_r        <= 6'sd0;
                    ex_si_delta_r        <= 5'sd0;
                    ex_di_delta_r        <= 5'sd0;
                    // synthesis translate_off
                    ex_state_ref_r       <= EX_IDLE;
                    // synthesis translate_on
                end
            endcase

            // Shared single-port segment cache writeback (merges EX_PM_WAIT + OP_SEG_LOAD_RM)
            begin
                logic       pm_swe, rm_swe;
                logic [2:0] rm_sidx;
                rm_sidx = (ex_uop.dst >= REG_ES && ex_uop.dst <= REG_GS)
                        ? 3'(ex_uop.dst - REG_ES) : ex_mar.sreg_idx;
                pm_swe  = (ex_state == EX_PM_WAIT) && pm_wb_seg_we;
                rm_swe  = (ex_state != EX_PM_WAIT) && ret_fire_nomem && (ex_uop.op == OP_SEG_LOAD_RM);
                cs_changed_r <= (pm_swe && (pm_wb_seg_idx == ZSEG_CS)) || (rm_swe && (rm_sidx == ZSEG_CS));
                cs32_now_r   <= segs[ZSEG_CS].flags[7] && !(pe && vm);
                // ex_cs_meip_blk_r refreshed on cs_changed_r in reset-free always_ff above (-4.0ns, -30 ALMs!)
                for (int si = 0; si < 8; si++) begin
                    if (pm_swe && (pm_wb_seg_idx == 3'(si))) begin
                        segs[si] <= pm_wb_seg_val;
                        if (si == ZSEG_SS) ss_base_hi_p1_r <= pm_wb_seg_val.base[31:16] + 16'd1;
                    end else if (rm_swe && (rm_sidx == 3'(si))) begin
                        segs[si].sel  <= cur_src_a[15:0];
                        segs[si].base <= {12'd0, cur_src_a[15:0], 4'd0};
                        if (si == ZSEG_SS) ss_base_hi_p1_r <= {11'd0, ({1'b0, cur_src_a[15:12]} + 5'd1)};
                        if (vm) begin
                            segs[si].limit_raw <= 20'h0FFFF;
                            segs[si].flags     <= z486_make_seg_flags(4'h2, 1'b0, 2'd3, 1'b1, 1'b0, 1'b0, 1'b0);
                        end else if (si == ZSEG_CS) begin
                            if (!segs[ZSEG_CS].flags[8]) begin
                                segs[ZSEG_CS].limit_raw <= 20'h0FFFF;
                                segs[ZSEG_CS].flags     <= z486_make_seg_flags(4'hB, 1'b1, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1);
                            end else begin
                                segs[ZSEG_CS].flags[7]  <= 1'b0;
                            end
                        end else if (!segs[si].flags[8]) begin
                            segs[si].limit_raw <= 20'h0FFFF;
                            segs[si].flags     <= z486_make_seg_flags(4'h3, 1'b1, 2'd0, 1'b1, 1'b0, 1'b0, 1'b1);
                        end
                    end
                end
            end

            // Non-memory architectural side effects (decoupled from VIPT seg check / cache hit!)
            if (ret_fire_nomem) begin
                logic [31:0] ncr0_c;
                logic [2:0]  sidx_rm_c, cidx_c, inv_s_c;

                if (core_sti_inhibit_c) begin
                    inhibit_irq <= 1'b1;
                end
                // Pure-FF predecoded ex_dec_r.is_mov_to_dr severs ex_uop.imm15 -> DR03/DR6/DR7 (-0.935ns!)
                if (ex_dec_r.is_mov_to_dr) begin
                    case (ex_mar.reg_f)
                        3'd0, 3'd1, 3'd2, 3'd3: DR03[ex_mar.reg_f[1:0]] <= cur_src_a;
                        3'd4, 3'd6:             DR6                     <= cur_src_a;
                        default:                DR7                     <= cur_src_a;
                    endcase
                end
                case (ex_uop.op)
                    OP_SEG_LOAD_RM: begin
                        sidx_rm_c = (ex_uop.dst >= REG_ES && ex_uop.dst <= REG_GS)
                                  ? 3'(ex_uop.dst - REG_ES) : ex_mar.sreg_idx;
                        if (!vm && sidx_rm_c == ZSEG_CS) begin
                            ex_need_cs_flush_r <= 1'b1;
                        end
                    end
                    OP_DTBL_OP: begin
                        if (ex_uop.imm15 == DTBL_LGDT) begin
                            gdtr_limit <= cur_src_a[15:0];
                            gdtr_base  <= ex_mar.osz32 ? cur_src_b : {8'd0, cur_src_b[23:0]};
                        end else if (ex_uop.imm15 == DTBL_LIDT) begin
                            idtr_limit <= cur_src_a[15:0];
                            idtr_base  <= ex_mar.osz32 ? cur_src_b : {8'd0, cur_src_b[23:0]};
                        end
                    end
                    OP_SYS_OP: begin
                        cidx_c = ex_mar.reg_f;
                        case (ex_uop.imm15)
                            SYS_MOV_TO_CR: begin
                                if (cidx_c == 3'd0) begin
                                    ncr0_c = (cur_src_a & 32'hE005_003F) | 32'h0000_0010;
                                    if ((CR0[31] != ncr0_c[31]) || (CR0[16] != ncr0_c[16])) tlb_fa_r <= 1'b1;
                                    CR0 <= ncr0_c;
                                end else if (cidx_c == 3'd2) begin
                                    CR2 <= cur_src_a;
                                end else if (cidx_c == 3'd3) begin
                                    CR3      <= cur_src_a;
                                    tlb_fa_r <= 1'b1;
                                end
                            end
                            SYS_MOV_TO_DR: ;
                            SYS_LMSW: begin
                                CR0 <= (CR0 & ~32'h0000_000E) | {28'd0, cur_src_a[3:0]} | (CR0 & 32'd1) | 32'h0000_0010;
                            end
                            SYS_CLTS: CR0[3] <= 1'b0;
                            SYS_INVLPG: begin
                                tlb_ip_r     <= 1'b1;
                            end
                            SYS_HLT: halted <= 1'b1;
                            default: ;
                        endcase
                    end
                    default: ;
                endcase
            end

            // synthesis translate_off
            if ((do_dispatch_fast_nr || do_dispatch_store_nr) && ret_fire) begin
                $fatal(1, "z486: dispatch/ret_fire overlap fast=%0b store=%0b state=%0d",
                       do_dispatch_fast_nr, do_dispatch_store_nr, ex_state);
            end
            if (ex_uop.op == OP_BOUND && ((ex_sz_r == 2'd1) ? (cur_src_a[15:0] !== ga_byp_w[15:0]) : (cur_src_a !== ga_byp_w))) begin
                $fatal(1, "z486: OP_BOUND src_a mismatch cur=%h ga=%h", cur_src_a, ga_byp_w);
            end
            if (ex_uop.op == OP_BOUND && ((ex_sz_r == 2'd1) ? (cur_src_b[15:0] !== t[0][15:0]) : (cur_src_b !== t[0]))) begin
                $fatal(1, "z486: OP_BOUND src_b mismatch cur=%h t0=%h", cur_src_b, t[0]);
            end
            if (((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE)) &&
                (cs32_now_r !== (segs[ZSEG_CS].flags[7] && !(pe && vm)))) begin
                $fatal(1, "z486: cs32_now_r=%b != live=%b", cs32_now_r, segs[ZSEG_CS].flags[7] && !(pe && vm));
            end
            // synthesis translate_on

            // Non-GPR Internal Register Commit moved to reset-free always_ff above (304 FFs -> ~-230 ALMs!).
            if (!e_squash_w && !do_dispatch_fast_nr && !do_dispatch_store_nr && ret_fire_nold_k) begin
                // synthesis translate_off
                if (((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE)) && !ret_sup_wb &&
                    (ex_uop.mem_op != MEM_RMW) &&
                    ((ex_uop.dst >= REG_T1 && ex_uop.dst <= REG_TMP_SEL) ||
                     (ex_uop.dst == REG_DESC_LO) || (ex_uop.dst == REG_DESC_HI))) begin
                    $fatal(1, "z486: unexpected T1..DESC write in EX_RUN/CORE op=%0d dst=%0d", ex_uop.op, ex_uop.dst);
                end
                // synthesis translate_on
                // Populate ss_wr_*_r on MEM_PUSH commit in Stage E from REGISTERED e_probe_w_ok_r / e_phys_r
                // (severs Stage-M combinational m_raw_probe_ok / m_raw_phys from all 45 FFs of ss_wr_*_r!).
                if ((ex_uop.mem_op == MEM_PUSH) && !ex_seg_lin_r && (ex_eff_seg_r == ZSEG_SS) &&
                    e_vipt_ok && !e_seg_fault_r && e_pre_st_hit_w &&
                    !tlb_flush_all && !tlb_invlpg_valid && !ex_seg_or_sys_op_r) begin
                    ss_wr_valid_r  <= e_probe_w_ok_r && !dr7_any_en_r &&
                                      ex_vipt_slim_pgoff_ok_r &&
                                      !(CR0[18] && EFLAGS[EFL_BIT_AC] && (cpl == 2'd3));
                end
            end

            // -----------------------------------------------------------------
            // 2. Mutually Exclusive Non-Retire Dispatch vs Uop Commit
            //    (Independent ifs — already asserted mutually exclusive above!
            //     Severs do_dispatch_store_nr / mmu_dcache_busy_r from EX_X87_WAIT -0.859ns S05 #1!)
            // -----------------------------------------------------------------
            if (do_dispatch_fast_nr) begin
                e_m_ld_hit_r   <= 1'b0;
                e_m_ld_retry_r <= 1'b0;
                if (cur_is_eu2_op) begin
                    // eu2_inst starts combinationally on eu2_disp_now -> 0 dispatch bubble!
                    // synthesis translate_off
                    ex_state_ref_r <= EX_SIDE_WAIT;
                    // synthesis translate_on
                end else if (cur_is_x87_op) begin
                    x87_start_r         <= !x87_fast_st32_fire;
                    x87_wait_r          <= (ex_uop.op == OP_SYS_OP);
                    x87_prep_probe_ok_r <= (ex_state == EX_RUN) && (cur_is_x87_prep_st || ex_x87_is_st32_r) && e_probe_w_ok_r;
                    // synthesis translate_off
                    ex_state_ref_r      <= EX_X87_WAIT;
                    // synthesis translate_on
                end else if (cur_is_pm_op) begin
                    if (ex_uop.op == OP_EVENT_OP && ex_uop.imm15 == EVT_SW_INT_PREP) begin
                        trap_armed <= 1'b0;
                    end
                    pm_suop_r      <= 1'b1;
                    pm_ubytes_r    <= cur_bytes;
                    pm_wait_mode_r <= 2'd0;
                    // synthesis translate_off
                    ex_state_ref_r <= EX_PM_WAIT;
                    // synthesis translate_on
                end else if (cur_is_aam_op) begin
                    if (ex_uop.imm15 == BCD_AAD) begin
                        aam_is_aad_r <= 1'b1;
                        aam_cnt      <= 4'd8;
                        // synthesis translate_off
                        ex_state_ref_r <= EX_AAM_DIV;
                        // synthesis translate_on
                    end else if (ex_mar.imm[7:0] == 8'd0) begin
                        start_fault0_task(8'd0, 1'b0);
                    end else begin
                        aam_is_aad_r <= 1'b0;
                        aam_cnt      <= 4'd8;
                        // synthesis translate_off
                        ex_state_ref_r <= EX_AAM_DIV;
                        // synthesis translate_on
                    end
                end else if (cur_is_wbinvd) begin
                    ex_need_cs_flush_r <= 1'b1;
                    // synthesis translate_off
                    ex_state_ref_r     <= EX_WBINVD_DRN;
                    // synthesis translate_on
                end else if (cur_is_latch_wb) begin
                    pri_mode             = 3'd5;
                    ex_vipt_match_r      <= cur_is_store_mem;
                    e_leg_probed_r       <= e_vipt_ok && cur_is_store_mem;
                    e_from_m_r           <= 1'b0;
                    // synthesis translate_off
                    ex_state_ref_r       <= EX_PRI_WR;
                    // synthesis translate_on
                end else if (ex_uop.sec_op == SEC_PUSH || ex_uop.sec_op == SEC_ST_EDI) begin
                    if (sec_is_st_edi_w) begin
                        if ((cur_mem_lin[31:12] != rep_ds_lin_hi_r) || (cur_mem_off[31:12] != rep_ds_off_hi_r)) begin
                            rep_ds_valid_r <= 1'b0;
                            rep_ds_keep_c   = 1'b0;
                        end
                        rep_ds_lin_lo_nxt_c   = {1'b0, cur_mem_lin[11:0]} + {9'd0, cur_bytes};
                        rep_ds_off_lo_nxt_c   = {1'b0, cur_mem_off[11:0]} + {9'd0, cur_bytes};
                    end
                    pri_mode       = 3'd6;
                    load_sec_vipt  = 1'b1;
                    e_from_m_r     <= 1'b0;
                    e_leg_probed_r <= 1'b0;
                    // synthesis translate_off
                    ex_state_ref_r <= EX_SEC_WR;
                    // synthesis translate_on
                end
            end
            if (do_dispatch_store_nr) begin
                e_m_ld_hit_r   <= 1'b0;
                e_m_ld_retry_r <= 1'b0;
                pri_mode = 3'd6;
                if (e_seg_fault_r) begin
                    start_fault_task(e_seg_vec_r, e_seg_herr_r, e_seg_err_r);
                end else if (e_pre_st_hit_w) begin
                    if (!e_st_split_r) begin
                        load_sec_vipt  = 1'b1;
                        e_from_m_r     <= 1'b0;
                        e_leg_probed_r <= 1'b0;
                    end
                    // synthesis translate_off
                    ex_state_ref_r <= EX_SEC_WR;
                    // synthesis translate_on
                end else begin
                    auth_mode          = 4'd8;
                    ex_sec_is_second_r <= 1'b0;
                    // synthesis translate_off
                    ex_state_ref_r     <= EX_SEC_WAIT;
                    // synthesis translate_on
                end
            end
            if (ret_fire_state_k) begin
                pri_cmpxchg_eax_r <= 1'b0;
                // D. DPI-C uop retire tap
                if (w0_hit_ok_c) begin
                    dpi_uop_valid <= 1'b1;
                    dpi_uop_uip   <= cur_uip;
                    dpi_uop_end   <= ex_uop.uop_end;
                end

                // E. Next MSROM Uop vs Macro-Instruction Retirement / Back-to-Back D2 Issue
                if (!ex_uop.uop_end) begin
                    // synthesis translate_off
                    if (rep_pipe_stay_pre_w && !ms_can_stream)
                        $fatal(1, "z486: rep_pipe_stay_pre_w without ms_can_stream! ecx=%h eq1=%b eq2=%b dw2=%b",
                               gm[1], rep_ecx_eq1_r, rep_ecx_eq2_r, rep_dw2_r);
                    if (same_page_st_reuse_w && !ms_can_stream)
                        $fatal(1, "z486: same_page_st_reuse_w without ms_can_stream! uip=%0d", cur_uip);
                    // synthesis translate_on
                    if (ret_br_tk) begin
                        EIP                <= ret_br_tgt;
                        branched_this_insn <= 1'b1;
                    end
                    EFLAGS           <= ret_efl_final;
                    fres_v_r         <= ret_upd_szp;
                    fres_v_cc_r      <= ret_upd_szp;
                    call_uip         <= ret_next_call_uip;
                    cur_uip          <= ret_next_uip;
                    e_from_m_r       <= 1'b0;
                    e_m_ld_hit_r     <= 1'b0;
                    e_m_ld_retry_r   <= 1'b0;
                    load_cand_ex      = 1'b1;
                    if ((ex_state == EX_SEC_WR) && rep_pipe_r) begin
                        mem_val_mode      = 2'd1;
                        ex_sec_from_mem_r <= 1'b1;
                    end
                    // Decouple ALL 100+ address/control FFs (`ex_mem_off_r`, `ex_mem_lin_r`, `e_phys_r`, `load_cand_ex_addr`)
                    // from `ex_vipt_hit` on `rep_pipe_stay_pre_w` (cache miss re-fetches via EX_MSROM_ADDR; 0-cycle cost on hit!)
                    if (rep_pipe_stay_pre_w) begin
                        logic [12:0] rp_nxt_lin_lo_c, rp_nxt_off_lo_c;
                        logic        rp_nxt_ok_c, rp_en1_c, rp_hi_z_c, rp_sdw_ok_c;
                        logic [1:0]  rp_lo2_cur_c;
                        logic [2:0]  rp_b1_c;
                        rp_nxt_lin_lo_c      = {1'b0, rep_ds_next_lin_lo_r[11:0]} + {9'd0, movs_nxt_bytes_w};
                        rp_nxt_off_lo_c      = {1'b0, rep_ds_next_off_lo_r[11:0]} + {9'd0, movs_nxt_bytes_w};
                        rp_nxt_ok_c          = !rp_nxt_lin_lo_c[12] && !rp_nxt_off_lo_c[12] &&
                                               (rp_nxt_off_lo_c[11:3] != 9'h1FF) && !dr7_any_en_r;
                        rp_en1_c             = e_vipt_hit_eff && rp_nxt_ok_c && d2_vipt_preread && dcache_vipt_probe_accepted;
                        // movs_dw2_nxt_w adds 4 (leaves lo2==2'b00 unchanged -> always single-DW!); bypass Add75 for lo2/sdw (-2.5ns!)
                        rp_lo2_cur_c         = movs_dw2_nxt_w ? 2'b00 : (rep_ds_next_lin_lo_r[1:0] + cur_bytes[1:0]);
                        rp_b1_c              = (rp_lo2_cur_c == 2'b00) ? 3'd4 : cur_bytes[2:0];
                        rp_sdw_ok_c          = movs_dw2_nxt_w || (rp_nxt_lin_lo_c[5:2] != 4'b1111) || (({1'b0, rp_nxt_lin_lo_c[1:0]} + {1'b0, rp_b1_c}) <= 4'd4);
                        rp_hi_z_c            = !ex_mar.asz32 || (ecx_dec32_w[31:16] == 16'd0);
                        e_leg_probed_r       <= e_vipt_hit_eff;
                        e_seg_fault_r        <= 1'b0;
                        e_st_any_ok_r        <= 1'b1;
                        e_st_split_r         <= 1'b0;
                        e_st_split_hi_r      <= 1'b0;
                        e_is_vga_r           <=  rep_es_is_vga_r;
                        ex_vipt_launched     <= 1'b0;
                        rep_pipe_r           <= rp_en1_c;
                        rep_dw2_r            <= movs_dw2_nxt_w;
                        ex_vipt_match_r      <= rp_en1_c;
                        e_res_valid_r        <= rp_en1_c && rp_sdw_ok_c;
                        rep_ecx_eq1_r        <= rp_hi_z_c && (ecx_dec32_w[15:0] == 16'd1);
                        rep_ecx_eq2_r        <= rp_hi_z_c && (ecx_dec32_w[15:0] == 16'd2);
                        rep_ecx_ge3_r        <= !rp_hi_z_c || (ecx_dec32_w[15:2] != 14'd0) || (ecx_dec32_w[1:0] == 2'b11);
                        rep_ecx_ge4_r        <= !rp_hi_z_c || (ecx_dec32_w[15:2] != 14'd0);
                    end else begin
                        rep_pipe_r           <= 1'b0;
                        rep_dw2_r            <= st_dw2_nxt_w;
                        rep_st_dw2_load_c     = st_dw2_nxt_w;
                        e_leg_probed_r       <= ms_next_leg_probed_k;
                        e_st_split_r         <= same_page_st_reuse_w ? !st_reuse_align_ok_w : 1'b0;
                        e_st_split_hi_r      <= 1'b0;
                        e_ld_pr_ok_r         <= ms_can_stream && any_ld_reuse_w && d2_vipt_preread && dcache_vipt_probe_accepted;
                        e_res_valid_r        <= ms_can_stream && any_ld_reuse_w && d2_vipt_preread && dcache_vipt_probe_accepted;
                        if (cmps_es_reuse_w || cmps_ds_reuse_w) begin
                            e_rd_tlb_ok_r <= 1'b1;
                            e_is_vga_r    <= 1'b0;
                            e_seg_fault_r <= 1'b0;
                        end
                        ex_vipt_launched     <= 1'b0;
                        ex_vipt_match_r      <= !rep_pipe_active && ms_can_stream && d2_vipt_preread;
                        load_cand_ex_addr     = 1'b1;
                        if (!ms_can_stream) begin
                            ex_sp_delta_r <= 6'sd0;
                            ex_si_delta_r <= 5'sd0;
                            ex_di_delta_r <= 5'sd0;
                        end
                    end
                end else begin
                    rep_pipe_r     <= 1'b0;
                    rep_dw2_r      <= 1'b0;
                    e_st_split_r   <= 1'b0;
                    e_st_split_hi_r<= 1'b0;
                    EIP            <= ret_final_eip;
                    EFLAGS         <= ret_efl_final;
                    fres_v_r       <= ret_upd_szp;
                    fres_v_cc_r    <= ret_upd_szp;
                    if (w0_hit_ok_c) begin
                        dbg_first_done <= 1'b1;
                        dpi_insn_valid <= 1'b1;
                    end
                    debug_ip       <= ret_final_eip;

                    if (ret_br_res) begin
                        ex_br_v_r       <= 1'b1;
                    end

                    // Unconditionally preload ex_flush_eip_r on ret_fire (don't-care when ex_flush_v_r==0; severs smc_hit_all -> ex_flush_* -2.8ns!)
                    ex_flush_eip_r <= ret_final_eip;
                    if (ret_need_fl) begin
                        ex_flush_v_r        <= 1'b1;
                        ex_flush_pipe_r     <= 1'b1;
                        ex_flush_wd_r       <= 1'b0;
                        // Predecoded is_rsb_keep_br (ret_force_fl is always 0 on JCC/JMP/LOOP -> severs ex_uop.dst -0.899ns S05!)
                        ex_flush_rsb_keep_r <= !ex_need_cs_flush_r && !branched_this_insn && ex_dec_r.is_rsb_keep_br;
                        ex_flush_rsb_sp_r   <= ex_rsb_sp;
                        ex_flush_rsb_cnt_r  <= ex_rsb_cnt;
                    end
                    ex_need_cs_flush_r <= 1'b0;

                    if ((ret_take_tf || ret_take_db) && !single_step) begin
                        DR6            <= DR6 | (ret_take_db ? {28'd0, dbg_data_match} : 32'd0)
                                              | (ret_take_tf ? 32'h0000_4000 : 32'd0);
                        dbg_dclr_r     <= 1'b1;
                        pm_sexc_r      <= 1'b1;
                        pm_evec_r      <= 8'd1;
                        pm_eherr_r     <= 1'b0;
                        pm_etrap_r     <= 1'b1;
                        pm_wait_mode_r <= 2'd2;
                        e_from_m_r           <= 1'b0;
                        e_leg_probed_r       <= 1'b0;
                        e_m_ld_hit_r         <= 1'b0;
                        e_m_ld_retry_r       <= 1'b0;
                        ex_sp_delta_r        <= 6'sd0;
                        ex_si_delta_r        <= 5'sd0;
                        ex_di_delta_r        <= 5'sd0;
                    end else if (!m_to_e_pre) begin
                        e_from_m_r           <= 1'b0;
                        e_leg_probed_r       <= 1'b0;
                        e_m_ld_hit_r         <= 1'b0;
                        e_m_ld_retry_r       <= 1'b0;
                        ex_sp_delta_r        <= 6'sd0;
                        ex_si_delta_r        <= 5'sd0;
                        ex_di_delta_r        <= 5'sd0;
                    end
                end
            end

            // Decoupled use_ms_cand_r retire transition (ex_state now updated in dedicated single-case always_ff above!)
            if (!e_squash_w && !do_dispatch_fast_nr && !do_dispatch_store_nr && ret_fire_state_k) begin
                // synthesis translate_off
                if (!ex_uop.uop_end && rep_pipe_stay_pre_w) begin
                    ex_state_ref_r <= e_vipt_hit_eff ? EX_SEC_WR : EX_MSROM_ADDR;
                end else begin
                    case (ex_state_ret_code_k)
                        3'd1:    ex_state_ref_r <= EX_RUN;
                        3'd2:    ex_state_ref_r <= EX_MSROM_ADDR;
                        3'd4:    ex_state_ref_r <= EX_PM_WAIT;
                        default: ex_state_ref_r <= EX_IDLE;
                    endcase
                end
                // synthesis translate_on
                if (!ex_uop.uop_end) begin
                    use_ms_cand_r <= ms_can_stream && !ms_uop_a.uop_end;
                end else begin
                    use_ms_cand_r <= 1'b0;
                end
            end
            // synthesis translate_off
            if (ex_state !== ex_state_ref_r)
                $fatal(1, "z486: single-case ex_state=%0d != ref=%0d!", ex_state, ex_state_ref_r);
            // synthesis translate_on

            // Single consolidated legacy VIPT probe latch (collapses 3-LUT e_st_tlb_ok_r~4->~5->~12 cascade -> -1.8ns!)
            if (do_leg_vipt_probe) latch_leg_vipt_probe_ctrl_task();

            load_m_to_ex = m_to_e_fire;
            // synthesis translate_off
            if (e_can_chain_m && (!ret_fire || !ex_uop.uop_end ||
                                  (ret_need_fl && !smc_hit_all &&
                                   !((((ex_uop.op == OP_JCC_REL) && (ex_mar_cc_true != ex_pred_taken)) ||
                                      (((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE)) && (ex_uop.op == OP_RET_NEAR) &&
                                       ex_pred_taken && (ret_br_tgt_w != dbg_ex_pred_tgt_r))) &&
                                     !ret_force_fl && !ex_need_cs_flush_r && !branched_this_insn)) ||
                                  ((ret_take_tf || ret_take_db) && !single_step))) begin
                $fatal(1, "z486: e_can_chain_m invariant violated in state=%0d ret=%0b end=%0b fl=%0b smc=%0b tf=%0b db=%0b",
                       ex_state, ret_fire, ex_uop.uop_end, ret_need_fl, smc_hit_all, ret_take_tf, ret_take_db);
            end
            if ((m_to_e_fire || a2_to_e_msrom_fire || a2_to_e_fault_fire) &&
                !((!e_squash_w && (ex_state == EX_IDLE) && !ex_flush_v_r && !boundary_nmi && !boundary_irq) ||
                  (m_to_e_fire && ret_fire && ex_uop.uop_end && !((ret_take_tf || ret_take_db) && !single_step)))) begin
                $fatal(1, "z486: m_to_e_fire/a2_to_e_* outside EX_IDLE or ret_fire! state=%0d m=%0b ms=%0b flt=%0b",
                       ex_state, m_to_e_fire, a2_to_e_msrom_fire, a2_to_e_fault_fire);
            end
            // synthesis translate_on

            // Isolated EX_IDLE fetch/decode fault & MSROM entry from Stage A2 (`a1_r`)
            if (a2_to_e_bp_fire_w) begin
                DR6         <= DR6 | {28'd0, a2_bp_hit_m};
                EFLAGS      <= eflags_arch | (32'd1 << EFL_BIT_RF);
                fres_v_r    <= 1'b0;
                fres_v_cc_r <= 1'b0;
            end
            if (a2_to_e_fetch_pf_w) begin
                CR2 <= ibuf_pf_lin;
            end
            if (a2_to_e_fault_fire) begin
                e_from_m_r         <= 1'b0;
                e_leg_probed_r     <= 1'b0;
                e_m_ld_hit_r       <= 1'b0;
                e_m_ld_retry_r     <= 1'b0;
                e_m_ld_ws_fwd_r    <= 1'b0;
                ex_fused_v_r       <= 1'b0;
                rep_es_valid_r     <= 1'b0;
                trap_armed         <= EFLAGS[EFL_BIT_TF] && !inhibit_tf;
                inhibit_irq        <= 1'b0;
                inhibit_tf         <= 1'b0;
                branched_this_insn <= 1'b0;
                rep_active         <= 1'b0;
                rep_pipe_r         <= 1'b0;
                ex_need_cs_flush_r <= 1'b0;
                dbg_dclr_r         <= 1'b1;
                i_issue            <= 1'b1;
                start_fault_core_task(a2_fault_vec, a2_fault_herr, a2_fault_err);
            end

            if (a2_to_e_msrom_fire) begin
                e_from_m_r           <= 1'b0;
                e_leg_probed_r       <= 1'b0;
                e_m_ld_hit_r         <= 1'b0;
                e_m_ld_retry_r       <= 1'b0;
                e_m_ld_ws_fwd_r      <= 1'b0;
                ex_fused_v_r         <= 1'b0;
                rep_es_valid_r       <= 1'b0;
                trap_armed           <= EFLAGS[EFL_BIT_TF] && !inhibit_tf;
                inhibit_irq          <= (a1_r.disp_attr & DISP_FLAG_INHIBIT) != 6'd0;
                inhibit_tf           <= (a1_r.disp_attr & DISP_FLAG_INHIBIT) != 6'd0;
                branched_this_insn   <= 1'b0;
                rep_active           <= a1_r.is_rep_str;
                rep_pipe_r           <= 1'b0;
                ex_need_cs_flush_r   <= 1'b0;
                dbg_dclr_r           <= 1'b1;
                i_issue              <= 1'b1;
                ex_in_msrom          <= 1'b1;
                ex_first_uop         <= 1'b1;
                cur_uip              <= a2_msrom_entry;
            end

            // Unified authoritative MMU request & pri_*_r load ports (eliminates 9x77b + 7x140b priority muxes!)
            if (auth_mode != 4'd0) begin
                ex_auth_req_r    <= 1'b1;
            end
            // synthesis translate_off
            if ((do_dispatch_fast_nr !== do_dispatch_fast_nr_w) ||
                (do_dispatch_store_nr !== do_dispatch_store_nr_w) ||
                (do_leg_vipt_probe !== do_leg_vipt_probe_w) ||
                (load_sec_vipt !== load_sec_vipt_w) ||
                (auth_ld_preload !== auth_ld_preload_w) ||
                (auth_mode !== auth_mode_w) ||
                (mem_val_mode !== mem_val_mode_w) ||
                (rep_st_dw2_load_c !== rep_st_dw2_load_w))
                $fatal(1, "z486: extracted Stage-E control strobe mismatch! fast=%b/%b st=%b/%b leg=%b/%b sec=%b/%b auth=%0d/%0d mv=%0d/%0d",
                       do_dispatch_fast_nr, do_dispatch_fast_nr_w, do_dispatch_store_nr, do_dispatch_store_nr_w,
                       do_leg_vipt_probe, do_leg_vipt_probe_w, load_sec_vipt, load_sec_vipt_w,
                       auth_mode, auth_mode_w, mem_val_mode, mem_val_mode_w);
            // synthesis translate_on
            // Pure-FF pri_*_r control preload (wide pri_res_r, pri_efl_r, pri_br_tgt_r, ex_auth_wdata_r moved to reset-free always_ff!)
            if ((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE) ||
                (ex_state == EX_SIDE_WAIT) || (ex_state == EX_X87_WAIT) || (ex_state == EX_PM_WAIT)) begin
                logic pri_is_run_core_c, pri_is_latch_c, pri_is_fast_c, pri_is_ldsec_c;
                pri_is_run_core_c = (ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE);
                pri_is_ldsec_c    = (ex_state == EX_RUN) && cur_is_load_to_sec;
                pri_is_latch_c    = pri_is_run_core_c && !pri_is_ldsec_c && cur_is_latch_wb;
                pri_is_fast_c     = pri_is_run_core_c && !pri_is_ldsec_c && !cur_is_latch_wb;

                ex_sec_from_mem_r <= split_st_go_w ? 1'b0 : pri_is_ldsec_c;
                pri_cmpxchg_eax_r <= (ex_state == EX_SIDE_WAIT) && eu2_done && (ex_uop.op == OP_CMPXCHG_STEP) && !eu2_eflags_out[EFL_BIT_ZF];
                pri_fault_r       <= pri_is_latch_c && core_do_fault_c;
                pri_abs_chk_r     <= pri_is_latch_c &&
                                     ((ex_uop.op == OP_BOUND) ||
                                      (((ex_uop.op == OP_JMP_NEAR_ABS) || (ex_uop.op == OP_CALL_NEAR_ABS)) &&
                                       !(cs_limit_max_r || ((ex_sz_r == 2'd1) && cs_limit_ge64k_r))));
                pri_upd_szp_r     <= pri_is_latch_c ? latch_upd_szp_c :
                                     pri_is_fast_c  ? core_upd_szp_c  : 1'b0;
                if (ex_state == EX_SIDE_WAIT) begin
                    pri_sup_wb_r      <= ((ex_uop.op == OP_BSF || ex_uop.op == OP_BSR) && eu2_eflags_out[EFL_BIT_ZF]) ||
                                         ((ex_uop.op == OP_CMPXCHG_STEP) && ((ex_uop.mem_op == MEM_RMW) || !eu2_eflags_out[EFL_BIT_ZF]));
                    pri_br_res_r      <= 1'b0;
                    pri_br_taken_r    <= 1'b0;
                    pri_force_flush_r <= 1'b0;
                    pri_halted_next_r <= halted;
                end else if (ex_state == EX_X87_WAIT) begin
                    pri_sup_wb_r      <= (ex_uop.op == OP_SYS_OP);
                    pri_br_res_r      <= 1'b0;
                    pri_br_taken_r    <= 1'b0;
                    pri_force_flush_r <= 1'b0;
                    pri_halted_next_r <= halted;
                end else if (ex_state == EX_PM_WAIT) begin
                    pri_sup_wb_r      <= pm_sup_wb;
                    pri_br_res_r      <= pm_branched;
                    pri_br_taken_r    <= pm_branched;
                    pri_force_flush_r <= pm_branched;
                    pri_halted_next_r <= pm_halted_set ? 1'b1 : halted;
                end else if (pri_is_ldsec_c) begin
                    pri_sup_wb_r      <= 1'b0;
                    pri_br_res_r      <= 1'b0;
                    pri_br_taken_r    <= 1'b0;
                    pri_force_flush_r <= 1'b0;
                    pri_halted_next_r <= halted;
                end else if (pri_is_latch_c) begin
                    pri_sup_wb_r      <= latch_sup_wb_c;
                    pri_br_res_r      <= core_br_res_c;
                    pri_br_taken_r    <= core_br_tk_c;
                    pri_force_flush_r <= core_force_fl_c;
                    pri_halted_next_r <= core_hlt_next_c;
                end else begin
                    pri_sup_wb_r      <= core_sup_wb_c;
                    pri_br_res_r      <= core_br_res_c;
                    pri_br_taken_r    <= core_br_tk_c;
                    pri_force_flush_r <= core_force_fl_c;
                    pri_halted_next_r <= core_hlt_next_c;
                end
            end

            // Single unified candidate/secondary EX & Stage-M pipeline register load ports
            begin
                logic [2:0]  nxt_vseg;
                logic [31:0] nxt_off, nxt_lin;
                logic [3:0]  nxt_vbytes;
                logic        load_ex_vipt_pre, load_cand_addr_nold_c, rep_pipe_addr_nold_c, vipt_sel_m_c;
                vipt_sel_m_c          = !may_load_sec_w && m_valid_r;
                nxt_vseg              = may_load_sec_w ? sec_seg    : cand_sidx;
                nxt_off               = may_load_sec_w ? sec_off    : cand_off;
                nxt_lin               = may_load_sec_w ? sec_lin    : cand_lin_fast_w;
                nxt_vbytes            = may_load_sec_w ? cur_bytes  : cand_vipt_bytes;
                // Decouple ALL ex_mem_off/lin/vipt_* address loads from e_ld_hit_gate (l1d tag_way* & e_res_phys_r -> kills S2/S3/S5!)
                load_cand_addr_nold_c = !e_squash_w &&
                                        ((ex_state == EX_MSROM_LAT) ||
                                         (ret_fire_nold_k && !ex_uop.uop_end && !rep_pipe_stay_pre_w));
                rep_pipe_addr_nold_c  = !e_squash_w && ret_fire_nold_k && !ex_uop.uop_end && rep_pipe_stay_pre_w;
                load_ex_vipt_pre      = m_to_e_pre || load_cand_addr_nold_c || load_sec_vipt;

                // synthesis translate_off
                if (a2_to_m_fire && rep_dw2_r) begin
                    $fatal(1, "z486: a2_to_m_fire while rep_dw2_r=1!");
                end
                if (a2_to_m_fire && (m_vseg_c !== cand_sidx)) begin
                    $fatal(1, "z486: m_vseg_c=%0d != cand_sidx=%0d amode=%0d", m_vseg_c, cand_sidx, a1_r.fast_amode);
                end
                if (a1_live_w && !a2_any_fault) begin
                    logic [2:0] exp_def_seg_c;
                    exp_def_seg_c = (!a1_r.is_msrom && a1_r.fast_is_leave) ? ZSEG_SS :
                                    (!a1_r.is_msrom && a1_r.fast_is_edi)   ? ZSEG_ES : a1_r.mar.eff_data_seg;
                    if (a1_r.def_base !== segs[exp_def_seg_c].base)
                        $fatal(1, "z486: a1_r.def_base=%08h != segs[%0d].base=%08h",
                               a1_r.def_base, exp_def_seg_c, segs[exp_def_seg_c].base);
                end
                if (load_cand_ex && may_load_sec_w) begin
                    $fatal(1, "z486: load_cand_ex && may_load_sec_w in state=%0d!", ex_state);
                end
                if (load_cand_ex && load_m_to_ex) begin
                    $fatal(1, "z486: load_cand_ex && load_m_to_ex in state=%0d!", ex_state);
                end
                if (load_cand_ex && m_valid_r) begin
                    $fatal(1, "z486: load_cand_ex && m_valid_r in state=%0d!", ex_state);
                end
                if (load_sec_vipt && (!may_load_sec_w || load_m_to_ex)) begin
                    $fatal(1, "z486: bad load_sec_vipt in state=%0d!", ex_state);
                end
                if (load_ex_vipt_pre && e_ld_hit_gate && (vipt_sel_m_c !== m_to_e_pre)) begin
                    $fatal(1, "z486: vipt_sel_m_c=%0b != m_to_e_pre=%0b state=%0d", vipt_sel_m_c, m_to_e_pre, ex_state);
                end
                if ((ex_state == EX_RUN) && ex_auth_req_r) begin
                    $fatal(1, "z486: ex_auth_req_r=1 in EX_RUN!");
                end
                if (e_pre_st_req_w && (ex_state == EX_RUN) && !e_st_rmw_alu_w) begin
                    logic [31:0] fna_mask_c;
                    fna_mask_c = (ex_vipt_bytes_r == 4'd1) ? 32'h0000_00FF :
                                 (ex_vipt_bytes_r == 4'd2) ? 32'h0000_FFFF : 32'hFFFF_FFFF;
                    if (((e_pre_st_wdata_w ^ fast_non_alu_wdata_c) & fna_mask_c) !== 32'd0) begin
                        $fatal(1, "z486: e_pre_st_wdata_w=%h != fast_non_alu_wdata_c=%h mask=%h op=%0d mop=%0d",
                               e_pre_st_wdata_w, fast_non_alu_wdata_c, fna_mask_c, ex_uop.op, ex_uop.mem_op);
                    end
                end
                if ((m_to_e_pre || do_leg_vipt_probe) && ((!e_needs_vipt_probe_r) !== vipt_owner_is_m)) begin
                    $fatal(1, "z486: !e_needs_vipt_probe_r=%0b != vipt_owner_is_m=%0b state=%0d fl=%0b",
                           !e_needs_vipt_probe_r, vipt_owner_is_m, ex_state, ex_flush_pipe_r);
                end
                if (m_to_e_fire && !jcc_or_ret_mispred_c && w0_hit_ok_c &&
                    !(ret_fire && ex_uop.uop_end && smc_active_now) &&
                    (ex_state != EX_IDLE) && (m_r.macro_eip !== ret_final_eip)) begin
                    $fatal(1, "z486: chained m_r.macro_eip=%08h != ret_final_eip=%08h state=%0d op=%0d",
                           m_r.macro_eip, ret_final_eip, ex_state, ex_uop.op);
                end
                // synthesis translate_on

                // Fanout-split 1-LUT Stage-E issue latches directly gated by load_ex_hit_b/c/d (pure-FF `m_valid_r` select!)
                if (load_ex_hit_b) begin
                    ex_pred_taken     <= m_valid_r ? m_r.pred_taken : a1_r.pred_taken;
                end
                if (load_ex_hit_c) begin
                    macro_eip         <= m_valid_r ? m_r.macro_eip  : a1_r.macro_eip;
                end
                if (load_ex_hit_d) begin
                    EIP               <= m_valid_r ? m_r.macro_eip  : a1_r.macro_eip;
                end

                if (e_ld_hit_gate_b) begin
                    // Zero-adder 1-LUT signed string step lookup ({+1,+2,+4,-1,-2,-4}; deletes Add116 off auth_fault -> ex_di_delta_r!)
                    logic signed [4:0] m_str_step_c, cand_str_step_c;
                    logic              cand_str_is4_c;
                    m_str_step_c    = m_r.dec.bytes[2] ? (EFLAGS[EFL_BIT_DF] ? -5'sd4 : 5'sd4) :
                                      m_r.dec.bytes[1] ? (EFLAGS[EFL_BIT_DF] ? -5'sd2 : 5'sd2) :
                                                         (EFLAGS[EFL_BIT_DF] ? -5'sd1 : 5'sd1);
                    cand_str_is4_c  = cand_dec.bytes[2] ||
                                      ((ex_state != EX_MSROM_LAT) && !ms_uop_a.uop_end &&
                                       (rep_pipe_stay_pre_w ? movs_dw2_nxt_w : rep_st_dw2_load_c));
                    cand_str_step_c = cand_str_is4_c    ? (EFLAGS[EFL_BIT_DF] ? -5'sd4 : 5'sd4) :
                                      cand_dec.bytes[1] ? (EFLAGS[EFL_BIT_DF] ? -5'sd2 : 5'sd2) :
                                                          (EFLAGS[EFL_BIT_DF] ? -5'sd1 : 5'sd1);
                    if (m_to_e_pre) begin
                        ex_sp_delta_r <= m_r.e_sp_delta;
                        ex_si_delta_r <= m_r.dec.adv_esi ? m_str_step_c : 5'sd0;
                        ex_di_delta_r <= (m_r.dec.adv_edi || m_r.dec.sec_is_st_edi) ? m_str_step_c : 5'sd0;
                    end
                    if (load_cand_aux_pre && ((ex_state == EX_MSROM_LAT) || rep_pipe_stay_pre_w || ms_can_stream)) begin
                        ex_sp_delta_r <= cand_e_sp_delta;
                        ex_si_delta_r <= cand_dec.adv_esi ? cand_str_step_c : 5'sd0;
                        ex_di_delta_r <= (cand_dec.adv_edi || cand_dec.sec_is_st_edi) ? cand_str_step_c : 5'sd0;
                    end
                end

                if (e_ld_hit_gate) begin
                if (m_to_e_pre) begin
                    trap_armed           <= EFLAGS[EFL_BIT_TF] && !inhibit_tf;
                    inhibit_irq          <= m_r.inhibit_irq;
                    inhibit_tf           <= m_r.inhibit_irq;
                    branched_this_insn   <= 1'b0;
                    rep_active           <= 1'b0;
                    rep_pipe_r           <= 1'b0;
                    ex_need_cs_flush_r   <= 1'b0;
                    dbg_dclr_r           <= 1'b1;
                    i_issue              <= 1'b1;
                    ex_in_msrom          <= 1'b0;
                    ex_first_uop         <= 1'b1;
                    ex_vipt_launched     <= 1'b0;
                    cur_uip              <= 11'd0;

                    ex_x87_reg_ok_r      <= e_x87_in_flight
                                          ? ((m_r.dec.x87_is_cmd_reg || m_r.dec.x87_is_pop) && x87_fast_2slot_ready)
                                          : ((m_r.dec.x87_is_cmd_reg && x87_fast_reg_ready) ||
                                             (m_r.dec.x87_is_pop     && x87_fast_pop_ready));
                    ex_x87_fnstsw_ok_r   <= !e_x87_in_flight && m_r.dec.x87_is_fnstsw && x87_fast_fnstsw_ready;
                    ex_x87_fast_m32_ok_r  <= m_r.dec.x87_is_m32 &&
                                             (e_x87_in_flight ? x87_fast_2slot_ready : x87_fast_m32_ready);
                    ex_x87_fast_st32_ok_r <= m_r.dec.x87_is_st32 && m_raw_probe_ok &&
                                             (e_x87_in_flight ? x87_fast_2slot_ready : x87_fast_st32_ready);

                    e_from_m_r           <= 1'b1;
                    e_leg_probed_r       <= 1'b0;
                    e_m_ld_hit_r         <= m_ld_hit_eff_w;
                    e_m_ld_retry_r       <= m_ld_retry_eff_w;
                    e_m_ld_ws_fwd_r      <= e_rmw_to_m_ws_fwd_w;
                    ex_fused_v_r         <= 1'b0;
                    ex_fused_cc_r        <= 4'd0;
                    ex_fused_len0_r      <= 3'd0;
                    rep_es_valid_r       <= 1'b0;
                    rep_ds_valid_r       <= 1'b0;
                    e_ld_pr_ok_r         <= 1'b0;
                    e_st_any_ok_r        <= m_raw_st_any_ok;
                    e_st_split_r         <= m_raw_st_split;
                    e_st_split_hi_r      <= 1'b0;
                    e_rd_tlb_ok_r        <= m_raw_rd_tlb_ok;
                    e_probe_w_ok_r       <= m_raw_probe_ok;
                    e_is_vga_r           <= m_raw_is_vga;
                    e_seg_fault_r        <= m_raw_seg_fault;
                    e_seg_herr_r         <= m_r.seg_herr;
                    e_res_valid_r        <= 1'b0;

                    ex_side_mul_cnt_r    <= 2'd0;
                end else if (load_sec_vipt) begin
                        logic       rp_sec_arm_c;
                        logic [2:0] rp_sec_b_c;
                        // Uses module-level (* keep *) sec_reuse_any_k / sec_need_probe_k computed IN PARALLEL with ex_vipt_hit!
                        // synthesis translate_off
                        if (sec_reuse_w && (sec_lin[31:12] !== rep_es_lin_hi_r)) begin
                            $fatal(1, "z486: sec_reuse_w carry12 mismatch lin=%08h != hi=%05h", sec_lin, rep_es_lin_hi_r);
                        end
                        // synthesis translate_on
                        rp_sec_b_c      = (rep_ds_lin_lo_nxt_c[1:0] == 2'b00) ? 3'd4 : cur_bytes[2:0];
                        rp_sec_arm_c    = (ex_state == EX_RUN) && sec_reuse_w && rep_ds_keep_c &&
                                          !rep_ds_lin_lo_nxt_c[12] && !rep_ds_off_lo_nxt_c[12] &&
                                          (rep_ds_off_lo_nxt_c[11:3] != 9'h1FF) && !EFLAGS[EFL_BIT_DF] &&
                                          d2_vipt_preread && dcache_vipt_probe_accepted;
                        e_leg_probed_r  <= sec_reuse_any_k;
                        rep_pipe_r      <= rp_sec_arm_c;
                        if (sec_reuse_w)
                            ex_vipt_match_r <= rp_sec_arm_c;
                        if (rp_sec_arm_c)
                            e_res_valid_r   <= (rep_ds_lin_lo_nxt_c[5:2] != 4'b1111) || (({1'b0, rep_ds_lin_lo_nxt_c[1:0]} + {1'b0, rp_sec_b_c}) <= 4'd4);
                        // Unconditionally preload reuse regs (unused when e_leg_probed_r==0; cuts reuse_c off 36 FFs' ena!)
                        e_seg_fault_r  <= 1'b0;
                        e_st_any_ok_r  <= 1'b1;
                        e_st_split_r   <= 1'b0;
                        e_st_split_hi_r<= 1'b0;
                        e_is_vga_r     <= (ex_uop.sec_op == SEC_PUSH) ?  ss_wr_is_vga_r :
                                          sec_is_st_ea_w              ?  ea_wr_is_vga_r :  rep_es_is_vga_r;
                end
                end // if (e_ld_hit_gate)

            if (split_st_go_w) begin
                e_st_split_r      <= 1'b0;
                e_st_split_hi_r   <= 1'b1;
                ex_sec_from_mem_r <= 1'b0;
            end
            if (ex_flush_pipe_r || (ex_state == EX_MSROM_ADDR)) begin
                e_st_split_r      <= 1'b0;
                e_st_split_hi_r   <= 1'b0;
            end
                // synthesis translate_off
                if (load_cand_ex !== load_cand_dec_w) begin
                    $fatal(1, "z486: load_cand_ex=%0b != load_cand_dec_w=%0b in state=%0d",
                           load_cand_ex, load_cand_dec_w, ex_state);
                end
                // synthesis translate_on
                if (e_ld_hit_gate) begin
                    if (load_cand_dec_pre) begin
                        ex_x87_reg_ok_r       <= e_x87_in_flight
                                               ? ((cand_dec.x87_is_cmd_reg || cand_dec.x87_is_pop) && x87_fast_2slot_ready)
                                               : ((cand_dec.x87_is_cmd_reg && x87_fast_reg_ready) ||
                                                  (cand_dec.x87_is_pop     && x87_fast_pop_ready));
                        ex_x87_fnstsw_ok_r    <= !e_x87_in_flight && cand_dec.x87_is_fnstsw && x87_fast_fnstsw_ready;
                        ex_x87_fast_st32_ok_r <= 1'b0;
                    end
                end

                // Live-SMC retire registers smc_squash_r (1 FF) and aborts on Cycle T+1!
                begin
                    logic smc_ret_trig_c;
                    smc_ret_trig_c = !e_squash_w && !do_dispatch_fast_nr && !do_dispatch_store_nr &&
                                     ret_fire && ex_uop.uop_end &&
                                     !((ret_take_tf || ret_take_db) && !single_step) && smc_active_now;
                    smc_squash_r <= smc_ret_trig_c;
                    if (smc_ret_trig_c && m_to_e_pre) i_issue <= 1'b0;
                end
                if (jcc_or_ret_mispred_c) begin
                    i_issue              <= 1'b0;
                    inhibit_irq          <= 1'b0;
                    inhibit_tf           <= 1'b0;
                end
            end
        end
    end

    // synthesis translate_off
    z486_mar_t    dbg_a1_mar_r, dbg_m_mar_r, dbg_ex_mar_r;
    z486_uop_t    dbg_m_uop_r, dbg_ex_uop_r;
    z486_ea_ctl_t dbg_a1_ea_ctl_r, dbg_ex_ea_ctl_r;
    always_ff @(posedge clk) begin
        if (iq_to_a1_fire_a) begin
            dbg_a1_mar_r    <= iq_mar;
            dbg_a1_ea_ctl_r <= iq_ea_ctl_w;
        end
        if (a2_to_m_fire_a) begin
            dbg_m_mar_r      <= dbg_a1_mar_r;
            dbg_m_uop_r      <= a1_r.uop;
            dbg_m_pred_tgt_r <= a1_r.pred_tgt;
            dbg_m_rel_tgt_r  <= a1_r.rel_tgt;
        end
        if (load_ex_hit_a) begin
            dbg_ex_mar_r      <= m_valid_r ? dbg_m_mar_r      : dbg_a1_mar_r;
            dbg_ex_pred_tgt_r <= m_valid_r ? dbg_m_pred_tgt_r : a1_r.pred_tgt;
            if (m_valid_r) dbg_ex_rel_tgt_r <= dbg_m_rel_tgt_r;
            if (!m_valid_r) dbg_ex_ea_ctl_r <= dbg_a1_ea_ctl_r;
        end
        if (e_ld_hit_gate) begin
            if (m_to_e_pre)        dbg_ex_uop_r <= dbg_m_uop_r;
            if (load_cand_dec_pre) dbg_ex_uop_r <= ms_uop_a;
        end
        if (ex_io_rd_patch_w) dbg_ex_uop_r.src_a <= REG_MEM_VAL;
    end
    always_ff @(posedge clk) begin
        if (reset_n) begin
            logic e_res_sdw_ref;
            if ((ex_state == EX_RUN) && e_m_ld_hit_r && ex_x87_fast_m32_ok_r && !x87_pre_pass)
                $fatal(1, "z486: EX_RUN x87_fast_m32_fire without x87_pre_pass!");
            if (e_pre_rd_miss_req_w && (ex_vipt_bytes_r !== cur_load_bytes))
                $fatal(1, "z486: e_pre_rd_miss_req_w bytes mismatch vipt=%0d load=%0d", ex_vipt_bytes_r, cur_load_bytes);
            if (e_needs_vipt_probe_r && (mmu_auth_req || ex_auth_req_r))
                $fatal(1, "z486: e_needs_vipt_probe_r active during mmu_auth_req in state=%0d!", ex_state);
            if (a2_to_m_fire && (a1_r.uop.is_msrom || !a1_r.uop.uop_end))
                $fatal(1, "z486: a2_to_m_fire with MSROM/multi-uop is_msrom=%b end=%b!", a1_r.uop.is_msrom, a1_r.uop.uop_end);
            if (!e_squash_w && ret_fire_nold_k && (ex_uop.dst == REG_T0) && (ex_uop.mem_op != MEM_RMW) &&
                !((ex_state == EX_RUN) && ex_x87_is_cmd_reg_r) && (t0_sup_wb_c !== ret_sup_wb))
                $fatal(1, "z486: t0_sup_wb_c=%b != ret_sup_wb=%b state=%0d op=%0d", t0_sup_wb_c, ret_sup_wb, ex_state, ex_uop.op);
            if ((m_to_e_pre || (load_cand_dec_pre && ((ex_state == EX_MSROM_LAT) || ms_can_stream || rep_pipe_stay_pre_w))) &&
                !use_raw_gpr && ((iss_pwh1_dbg_c !== pwh1_next_c) || (iss_ptr_dbg_c !== gpr_ptr_pre_k)))
                $fatal(1, "z486: iss_pwh1/ptr mismatch pwh1=%h/%h ptr=%b/%b state=%0d",
                       iss_pwh1_dbg_c, pwh1_next_c, iss_ptr_dbg_c, gpr_ptr_pre_k, ex_state);
            if ((a2_to_m_fire || a2_to_e_msrom_fire || a2_to_e_fault_fire)) begin
                logic        ref_a2_nbp;
                logic [7:0]  ref_a2_fv;
                logic        ref_a2_fh;
                logic [15:0] ref_a2_fe;
                ref_a2_nbp = 1'b0; ref_a2_fv = 8'd0; ref_a2_fh = 1'b0; ref_a2_fe = 16'd0;
                if (a1_r.fetch_fkind == 2'd2) begin
                    ref_a2_nbp = 1'b1; ref_a2_fv = 8'd14; ref_a2_fh = 1'b1; ref_a2_fe = {13'd0, a1_r.fetch_pfcode};
                end else if (a1_r.fetch_fkind == 2'd1) begin
                    ref_a2_nbp = 1'b1; ref_a2_fv = 8'd13; ref_a2_fh = 1'b1;
                end else if ((a1_r.disp_attr & DISP_FLAG_UD) != 6'd0) begin
                    ref_a2_nbp = 1'b1; ref_a2_fv = 8'd6;
                end else if (a1_r.mar.lock_pfx && ((a1_r.disp_attr & DISP_FLAG_LOCK_OK) == 6'd0)) begin
                    ref_a2_nbp = 1'b1; ref_a2_fv = 8'd6;
                end else if (((a1_r.disp_attr & DISP_FLAG_PM_ONLY) != 6'd0) && !pe_novm_r) begin
                    ref_a2_nbp = 1'b1; ref_a2_fv = 8'd6;
                end else if (((a1_r.disp_attr & DISP_FLAG_CPL0) != 6'd0) && pm_not_cpl0_r) begin
                    ref_a2_nbp = 1'b1; ref_a2_fv = 8'd13; ref_a2_fh = 1'b1;
                end
                if ((a2_non_bp_fault !== ref_a2_nbp) ||
                    (!a2_bp_fault && ref_a2_nbp && ((a2_fault_vec !== ref_a2_fv) || (a2_fault_herr !== ref_a2_fh) || (a2_fault_err !== ref_a2_fe))))
                    $fatal(1, "z486: pre-registered a1_r.non_bp_fault mismatch!");
            end
            if ((a2_to_m_fire || a2_to_e_msrom_fire || a2_to_e_fault_fire) &&
                ((pe_novm_r !== (CR0[0] && !EFLAGS[EFL_BIT_VM])) ||
                 (pm_not_cpl0_r !== (CR0[0] && ((cpl != 2'd0) || EFLAGS[EFL_BIT_VM])))))
                $fatal(1, "z486: pe_novm_r/pm_not_cpl0_r stale at issue! pe_novm=%b pm_ncpl0=%b CR0=%h EFL=%h cpl=%d",
                       pe_novm_r, pm_not_cpl0_r, CR0, EFLAGS, cpl);
            if (a1_live_w && !a1_r.is_msrom && !a2_any_fault &&
                (ex_state != EX_INTA_WAIT) && !((ex_state == EX_PM_WAIT) && (pm_wait_mode_r != 2'd0)) &&
                ((a1_r.fast_amode == ADDR_EA) || a1_r.fast_is_pop_mem) &&
                (((e_agi_gpr_mask | m_agi_gpr_mask) & a1_r.ea_gmask) != 8'd0))
                $fatal(1, "z486: A1 EA hazard leaked into A2! e_m=%02h ea_gmask=%02h state=%0d",
                       (e_agi_gpr_mask | m_agi_gpr_mask), a1_r.ea_gmask, ex_state);
            if (ptr_mod[0] || ptr_mod[2] || ptr_mod[3] || ptr_mod[5])
                $fatal(1, "z486: unexpected ptr_mod on non-pointer GPR!");
            if (w0_vl_r !== (w0_v_r ? w0_lanes_r : 3'd0))
                $fatal(1, "z486: w0_vl_r=%b != ref", w0_vl_r);
            if (w0_v_r && (ex_state != EX_IDLE) && (ex_state != EX_MSROM_LAT) && (ex_state != EX_MSROM_ADDR) &&
                (ex_state != EX_PM_WAIT) && (ex_state != EX_INTA_WAIT) &&
                ((ex_ga_w0_match_r !== ((ex_sa_gpr_r && (w0_idx_r == ex_sa_idx_r)) ? w0_lanes_r : 3'd0)) ||
                 (ex_gb_w0_match_r !== (((ex_sb_sel_r == 2'd0) && (w0_idx_r == ex_sb_idx_r)) ? w0_lanes_r : 3'd0))))
                $fatal(1, "z486: ex_ga/gb_w0_match_r mismatch ga=%b gb=%b w0_idx=%0d lanes=%b sa=%0d sb=%0d",
                       ex_ga_w0_match_r, ex_gb_w0_match_r, w0_idx_r, w0_lanes_r, ex_sa_idx_r, ex_sb_idx_r);
            if (!e_squash_w && (ex_state != EX_IDLE) && (ex_state != EX_MSROM_LAT) && (ex_state != EX_MSROM_ADDR) &&
                (ex_state != EX_PM_WAIT) && (ex_state != EX_INTA_WAIT)) begin
                if (ex_sa_gpr_r && (ga_byp_w !== gm[ex_sa_idx_r]))
                    $fatal(1, "z486: ga_byp_w=%08h != gm[%0d]=%08h state=%0d", ga_byp_w, ex_sa_idx_r, gm[ex_sa_idx_r], ex_state);
                if ((ex_sb_sel_r == 2'd0) && (gb_byp_w !== gm[ex_sb_idx_r]))
                    $fatal(1, "z486: gb_byp_w=%08h != gm[%0d]=%08h state=%0d", gb_byp_w, ex_sb_idx_r, gm[ex_sb_idx_r], ex_state);
            end
            if (x87_pre_pass !== (!x87_need_pre || (x87_pre_ready && !x87_pre_fault && !x87_pre_irq_abort && !x87_pre_noop_skip)))
                $fatal(1, "z486: x87_pre_pass=%b != ref!", x87_pre_pass);
            if ((ret_fire_gpr_k !== ret_fire_nold_k) && ((pwh1_next_c != 24'd0) || ptr_mod[1] || ptr_mod[4] || ptr_mod[6] || ptr_mod[7]))
                $fatal(1, "z486: ret_fire_gpr_k=%b != ret_fire_nold_k=%b while GPR write active in state=%0d!",
                       ret_fire_gpr_k, ret_fire_nold_k, ex_state);
            if (!e_squash_w && (ex_state != EX_IDLE) && (ex_state != EX_MSROM_LAT) && (ex_state != EX_MSROM_ADDR) &&
                (ex_uop.flow_op == FLOW_JCC) && ex_dec_r.ucond_is_ecx && (w0_m_r[5:3] != 3'b000))
                $fatal(1, "z486: w0_m_r[5:3]=%b active during FLOW_JCC ucond_is_ecx!", w0_m_r[5:3]);
            if (split_st_go_w && e_st_rmw_alu_w)
                $fatal(1, "z486: split_st_go_w active on RMW ALU op!");
            if (ret_fire && !ex_uop.uop_end && (ex_uop.flow_op == FLOW_JCC) &&
                (ex_state == EX_EXEC_CORE) && (ex_uop.op == OP_CMP) &&
                (cmp_eq_live_w !== ((ex_sz_r == 2'd0) ? (cur_src_a[7:0]  == cur_src_b[7:0])  :
                                    (ex_sz_r == 2'd1) ? (cur_src_a[15:0] == cur_src_b[15:0]) :
                                                        (cur_src_a       == cur_src_b))))
                $fatal(1, "z486: cmp_eq_live_w=%b mismatch a=%08h/%08h b=%08h/%08h sz=%0d",
                       cmp_eq_live_w, cmp_live_a_w, cur_src_a, mem_val_r, cur_src_b, ex_sz_r);
            if ((a1_valid_r || use_ms_cand_r || (ex_state != EX_IDLE)) &&
                (ss_base_hi_p1_r !== (segs[ZSEG_SS].base[31:16] + 16'd1)))
                $fatal(1, "z486: ss_base_hi_p1_r=%04h != ref=%04h",
                       ss_base_hi_p1_r, segs[ZSEG_SS].base[31:16] + 16'd1);
            if (ret_fire && !ex_uop.uop_end && (ex_uop.flow_op == FLOW_JCC) &&
                (ret_jcc_taken !== eval_ucond_fn(ex_uop.ucond, jcc_efl, pe, pe && jcc_efl[EFL_BIT_VM], cpl,
                                                 ex_mar, segs[ZSEG_SS].flags[7], jcc_ecx_zero,
                                                 jcc_t0_zero, jcc_t0_neg, jcc_t0_bit0,
                                                 jcc_palt, jcc_palt2, jcc_irq_ev)))
                $fatal(1, "z486: ret_jcc_taken=%b != eval_ucond_fn ref for ucond=%0d!", ret_jcc_taken, ex_uop.ucond);
            if ((ex_state == EX_MSROM_LAT) || (!e_squash_w && ret_fire && !ex_uop.uop_end && ms_can_stream)) begin
                logic        ref_ms_slin, ref_ms_aesi, ref_ms_aedi;
                logic [2:0]  ref_ms_sidx;
                logic [31:0] ref_ms_off, ref_ms_lin, ref_ms_ea;
                if (ex_ms_def_base_r !== segs[ex_mar.eff_data_seg].base)
                    $fatal(1, "z486: ex_ms_def_base_r=%08h != segs[%0d].base=%08h",
                           ex_ms_def_base_r, ex_mar.eff_data_seg, segs[ex_mar.eff_data_seg].base);
                calc_uop_addr_fn(ms_uop_a, ex_mar, 1'b1,
                                 ms_uop_a.addr_mode, ms_uop_a.seg_sel, ms_uop_a.seg_sel,
                                 (ms_uop_a.mem_op == MEM_PUSH), (ms_uop_a.op == OP_LEAVE),
                                 gm, a2_ea_off_w, a2_ea_lin_w, a1_r.def_base, ex_ms_ea_off_r, ex_ms_ea_lin_r,
                                 fast_ptr_esi, fast_ptr_edi, segs,
                                 ((ex_state != EX_MSROM_LAT) && st_reuse_tmpa_w && (same_page_st_reuse_w || same_page_ld_reuse_w))
                                     ? (tmpa + {28'd0, cur_bytes}) : tmpa,
                                 ss_base_plus_sp_w, e_sp_delta_w,
                                 ref_ms_slin, ref_ms_sidx, ref_ms_off, ref_ms_lin, ref_ms_ea, ref_ms_aesi, ref_ms_aedi);
                if (uop_has_mem_addr_fn(ms_uop_a) &&
                    ((ms_slin_w !== ref_ms_slin) || (ms_sidx_w !== ref_ms_sidx) ||
                     (ms_off_w !== ref_ms_off) || (ms_lin_w !== ref_ms_lin)))
                    $fatal(1, "z486: ms_addr mismatch off=%08h/%08h lin=%08h/%08h amode=%0d",
                           ms_off_w, ref_ms_off, ms_lin_w, ref_ms_lin, ms_uop_a.addr_mode);
            end
            if (!e_squash_w && iq_to_a1_fire && a1_in_e_fwd_en_w &&
                !(w0_v_next_c && (w0_idx_next_c == ex_dst_idx_r) &&
                  ((a1_in_fwd_sz_w == 2'd0) ? w0_lanes_next_c[0] :
                   (a1_in_fwd_sz_w == 2'd1) ? (w0_lanes_next_c[1:0] == 2'b11) :
                                              (w0_lanes_next_c == 3'b111))))
                $fatal(1, "z486: a1_in_e_fwd_en_w fired without matching w0 writeback! v=%b idx=%0d/%0d lanes=%b sz=%0d state=%0d op=%0d",
                       w0_v_next_c, w0_idx_next_c, ex_dst_idx_r, w0_lanes_next_c, a1_in_fwd_sz_w, ex_state, ex_uop.op);
            if (a2_to_m_fire && (a1_r.uop.op == OP_LEA) && (a1_r.ea_sp_term19 !== 19'd0))
                $fatal(1, "z486: OP_LEA with nonzero a1_r.ea_sp_term19=%05h!", a1_r.ea_sp_term19);
            if (a2_to_m_fire && uop_has_mem_addr_fn(a1_r.uop) && (a1_r.uop.op != OP_LEA)) begin
                logic        ref_a2_slin, ref_a2_aesi, ref_a2_aedi;
                logic [2:0]  ref_a2_sidx;
                logic [31:0] ref_a2_off, ref_a2_lin, ref_a2_ea;
                calc_uop_addr_fn(a1_r.uop, a1_r.mar, 1'b0,
                                 a1_r.fast_amode, a2_fast_seg_sel, ms_uop_a.seg_sel,
                                 a1_r.fast_is_push, a1_r.fast_is_leave,
                                 gm, a2_ea_off_w, a2_ea_lin_w, a1_r.def_base, ex_ms_ea_off_r, ex_ms_ea_lin_r,
                                 fast_ptr_esi, fast_ptr_edi, segs,
                                 ((ex_state != EX_MSROM_LAT) && st_reuse_tmpa_w && (same_page_st_reuse_w || same_page_ld_reuse_w))
                                     ? (tmpa + {28'd0, cur_bytes}) : tmpa, ss_base_plus_sp_w,
                                 e_sp_delta_w + (m_valid_r ? m_r.sp_delta : 6'sd0),
                                 ref_a2_slin, ref_a2_sidx, ref_a2_off, ref_a2_lin, ref_a2_ea, ref_a2_aesi, ref_a2_aedi);
                if ((a2_slin_w !== ref_a2_slin) || (a2_sidx_w !== ref_a2_sidx) ||
                    (a2_off_w !== ref_a2_off) || (a2_lin_w !== ref_a2_lin))
                    $fatal(1, "z486: a2_addr mismatch off=%08h/%08h lin=%08h/%08h amode=%0d",
                           a2_off_w, ref_a2_off, a2_lin_w, ref_a2_lin, a1_r.fast_amode);
            end
            if (m_to_e_pre && m_uses_vipt_w) begin
                logic        ref_m_sf, ref_m_sh, ref_m_sdw;
                logic [7:0]  ref_m_sv;
                logic [15:0] ref_m_se;
                ref_m_sdw = m_r.vipt_bytes[3]
                          ? (!m_r.dec.is_x87_prep_st &&
                             !(m_mem_lin_r[11:3] == 9'h1FF && m_mem_lin_r[2:0] != 3'd0) &&
                             (m_mem_lin_r[1:0] == 2'b00) &&
                             ((m_is_store_w || m_r.dec.is_x87_prep_st) || (m_mem_lin_r[5:2] != 4'b1111)))
                          : ((m_is_store_w || m_r.dec.is_x87_prep_st)
                                ? (({1'b0, m_mem_lin_r[1:0]} + {1'b0, m_r.vipt_bytes[2:0]}) <= 4'd4)
                                : ((m_mem_lin_r[5:2] != 4'b1111) || (({1'b0, m_mem_lin_r[1:0]} + {1'b0, m_r.vipt_bytes[2:0]}) <= 4'd4)));
                check_segment_access(
                    m_r.dec.seg_lin, m_r.dec.eff_seg,
                    segs[m_r.dec.eff_seg].sel[15:2], segs[m_r.dec.eff_seg].flags, z486_seg_byte_limit(segs[m_r.dec.eff_seg]),
                    m_mem_lin_r[1:0], m_r.mem_off, m_r.vipt_bytes,
                    m_is_store_w || m_r.dec.is_x87_prep_st, m_is_sys_mem_w,
                    pe, pe && vm, cpl, CR0[18], EFLAGS[EFL_BIT_AC],
                    ref_m_sf, ref_m_sv, ref_m_sh, ref_m_se
                );
                if ((m_r.seg_fault !== ref_m_sf) || (m_r.single_dw !== ref_m_sdw) ||
                    (ref_m_sf && ((m_r.seg_vec !== ref_m_sv) || (m_r.seg_herr !== ref_m_sh) ||
                                  (ref_m_sh && (m_r.seg_err !== ref_m_se)))))
                    $fatal(1, "z486: precomputed m_r.seg_fault/single_dw mismatch sf=%b/%b sdw=%b/%b",
                           m_r.seg_fault, ref_m_sf, m_r.single_dw, ref_m_sdw);
            end
            if ((ex_state != EX_IDLE) && (ex_state != EX_MSROM_LAT) && (ex_state != EX_MSROM_ADDR) &&
                ex_dec_r.br_is_rel_ok &&
                ((ex_rel_tgt_r !== dbg_ex_rel_tgt_r) || (ex_rel_pred_eq_r !== (ex_rel_tgt_r == dbg_ex_pred_tgt_r))))
                $fatal(1, "z486: ex_rel_pred_eq_r=%b != ref (rel=%08h/%08h pred=%08h taken=%b op=%0d m_eq=%b) state=%0d",
                       ex_rel_pred_eq_r, ex_rel_tgt_r, dbg_ex_rel_tgt_r, dbg_ex_pred_tgt_r, ex_pred_taken, ex_uop.op, m_r.rel_pred_eq, ex_state);
            if (use_ms_cand_r && ((ex_state == EX_MSROM_LAT) || (ret_fire && !ex_uop.uop_end)) &&
                (ms_uop_a.addr_mode == ADDR_EA) && uop_has_mem_addr_fn(ms_uop_a)) begin
                logic [31:0] ref_ms_bs, ref_ms_ix, ref_ms_off32, ref_ms_off, ref_ms_lin;
                ref_ms_bs    = (!ex_mar.moffs && dbg_ex_ea_ctl_r.bs_en) ? gm[dbg_ex_ea_ctl_r.bs_idx] : 32'd0;
                ref_ms_ix    = (!ex_mar.moffs && dbg_ex_ea_ctl_r.ix_en) ? (gm[dbg_ex_ea_ctl_r.ix_idx] << dbg_ex_ea_ctl_r.sc) : 32'd0;
                ref_ms_off32 = dbg_ex_mar_r.disp + ref_ms_bs + ref_ms_ix;
                ref_ms_off   = ex_mar.asz32 ? ref_ms_off32 : {16'd0, ref_ms_off32[15:0]};
                ref_ms_lin   = segs[ex_mar.eff_data_seg].base + ref_ms_off;
                if ((ex_ms_ea_off_r !== ref_ms_off) || (ex_ms_ea_lin_r !== ref_ms_lin))
                    $fatal(1, "z486: ex_ms_ea mismatch off=%08h/%08h lin=%08h/%08h uip=%0d",
                           ex_ms_ea_off_r, ref_ms_off, ex_ms_ea_lin_r, ref_ms_lin, cur_uip);
            end
            if (ret_fire && (ex_uop.dst == REG_T0) && lw0_sel_sh_c)
                $fatal(1, "z486: cur_is_fast_shift targeted REG_T0!");
            e_res_sdw_ref = ((ex_state != EX_SEC_WR) && cur_is_rmw)
                          ? (({1'b0, e_res_phys_ref[1:0]} + {1'b0, e_res_bytes_ref[2:0]}) <= 4'd4)
                          : (e_res_bytes_ref[3]
                             ? ((e_res_phys_ref[1:0] == 2'b00) && (e_res_phys_ref[5:2] != 4'b1111))
                             : ((e_res_phys_ref[5:2] != 4'b1111) || (({1'b0, e_res_phys_ref[1:0]} + {1'b0, e_res_bytes_ref[2:0]}) <= 4'd4)));
            if (e_res_valid_r !== (e_res_valid_ref && e_res_sdw_ref))
                $fatal(1, "z486: e_res_valid_r=%b != ref=%b (sdw=%b) state=%0d rep_pipe=%b",
                       e_res_valid_r, e_res_valid_ref, e_res_sdw_ref, ex_state, rep_pipe_r);
            if (e_res_valid_r && (e_res_phys_r !== e_res_phys_ref))
                $fatal(1, "z486: e_res_phys_r=%08h != ref=%08h state=%0d", e_res_phys_r, e_res_phys_ref, ex_state);
            if (e_res_valid_r && (e_res_be_r !== e_res_be_ref))
                $fatal(1, "z486: e_res_be_r=%h != ref=%h state=%0d", e_res_be_r, e_res_be_ref, ex_state);
            if (e_needs_vipt_probe_r !== e_needs_vipt_probe)
                $fatal(1, "z486: e_needs_vipt_probe_r=%b != ref=%b state=%0d ev=%b uses=%b st=%b",
                       e_needs_vipt_probe_r, e_needs_vipt_probe, ex_state, e_vipt_ok, cur_uses_vipt, cur_is_store_mem);
            if (rep_pipe_r && (ex_state == EX_SEC_WR)) begin
                if (rep_ecx_eq1_r !== (ecx16_1_w && (!ex_mar.asz32 || ecxhi_z_w)))
                    $fatal(1, "z486: rep_ecx_eq1_r=%b != ref ecx=%08h", rep_ecx_eq1_r, gm[1]);
                if (rep_ecx_eq2_r !== (ecx16_2_w && (!ex_mar.asz32 || ecxhi_z_w)))
                    $fatal(1, "z486: rep_ecx_eq2_r=%b != ref ecx=%08h", rep_ecx_eq2_r, gm[1]);
                if (rep_ecx_ge3_r !== ecx_ge3_w)
                    $fatal(1, "z486: rep_ecx_ge3_r=%b != ref=%b ecx=%08h", rep_ecx_ge3_r, ecx_ge3_w, gm[1]);
                if (rep_ecx_ge4_r !== ecx_ge4_w)
                    $fatal(1, "z486: rep_ecx_ge4_r=%b != ref=%b ecx=%08h", rep_ecx_ge4_r, ecx_ge4_w, gm[1]);
            end
        end
    end
    // synthesis translate_on

    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (reset_n && (ex_state != EX_PM_WAIT) && (ex_state != EX_INTA_WAIT) && (ex_state != EX_MSROM_ADDR)) begin
            logic ref_umc;
            ref_umc = (ex_state == EX_MSROM_LAT) ||
                      ((ex_state != EX_IDLE) && (ex_state != EX_MSROM_ADDR) && !ex_uop.uop_end);
            if (use_ms_cand_r !== ref_umc) begin
                $fatal(1, "z486: use_ms_cand_r=%0d != ref=%0d in state=%0d uop_end=%0d",
                       use_ms_cand_r, ref_umc, ex_state, ex_uop.uop_end);
            end
        end
        if (reset_n && (ex_state != EX_IDLE) && (ex_state != EX_MSROM_ADDR) && (ex_state != EX_MSROM_LAT)) begin
            if ((dbg_ex_uop_r.mem_op == MEM_PUSH) && (dbg_ex_uop_r.sz_mode != SZ_OPSZ)) begin
                $fatal(1, "z486: MEM_PUSH with non-OPSZ sz_mode=%0d", dbg_ex_uop_r.sz_mode);
            end
            if (((dbg_ex_uop_r.mem_op != MEM_NONE && dbg_ex_uop_r.mem_op != MEM_IO_RD && dbg_ex_uop_r.mem_op != MEM_IO_WR &&
                  (dbg_ex_uop_r.addr_mode == ADDR_EA || dbg_ex_uop_r.addr_mode == ADDR_ESI || dbg_ex_uop_r.addr_mode == ADDR_EBX_AL)) ||
                 (dbg_ex_uop_r.op == OP_X87_DISPATCH && ex_mar.mod != 2'd3) ||
                 dbg_ex_uop_r.op == OP_LEA || dbg_ex_uop_r.op == OP_EA_CALC || dbg_ex_uop_r.op == OP_BT_EA) &&
                (dbg_ex_uop_r.seg_sel != SEG_DEFAULT)) begin
                $fatal(1, "z486: EA/ESI/EBX_AL with non-default seg_sel=%0d", dbg_ex_uop_r.seg_sel);
            end
        end
        if (reset_n && (ex_state != EX_IDLE) && (ex_state != EX_MSROM_ADDR) && (ex_state != EX_MSROM_LAT) &&
            (ex_state != EX_PM_WAIT) && (ex_state != EX_INTA_WAIT)) begin
            logic [31:0] ref_sa, ref_sb;
            logic [2:0]  ref_sidx, ref_sb_idx_u;
            logic        ref_sb_gpr, ref_sb_hi8_u;
            ref_sidx = (dbg_ex_uop_r.src_a == REG_MAR_SREG) ? ex_mar.sreg_idx : 3'(dbg_ex_uop_r.src_a - REG_ES);
            decode_reg_dst_fn(eff_src_b_code_fn(dbg_ex_uop_r), (ex_sz_r == 2'd0), ex_mar, ref_sb_gpr, ref_sb_idx_u, ref_sb_hi8_u);
            ref_sa = read_src_a_fn(ex_sa_gpr_r, ex_sa_idx_r, ex_sa_hi8_r, ex_sa_sz_r,
                                   dbg_ex_uop_r.src_a, mem_val_r, ex_uop.imm15,
                                   dbg_ex_mar_r, gm, segs[ref_sidx].sel, t, tmpa, tmp_sel,
                                   macro_eip, cur_next_eip_raw, cur_cs32_now, CR0);
            ref_sb = read_src_b_fn(ref_sb_gpr, ex_sb_idx_r, ex_sb_hi8_r, ex_sz_r,
                                   eff_src_b_code_fn(dbg_ex_uop_r), mem_val_r, ex_uop.imm15,
                                   dbg_ex_mar_r, gm, t, cur_next_eip_raw, cur_cs32_now, EFLAGS[EFL_BIT_DF]);
            if (ex_next_eip_raw_r !== (macro_eip + {28'd0, ex_mar.insn_len})) begin
                $fatal(1, "z486: ex_next_eip_raw_r=%h != macro_eip+len=%h state=%0d",
                       ex_next_eip_raw_r, macro_eip + {28'd0, ex_mar.insn_len}, ex_state);
            end
            if (!cs_changed_r && (ex_cs_meip_blk_r !== (segs[ZSEG_CS].base[31:5] + macro_eip[31:5]))) begin
                $fatal(1, "z486: ex_cs_meip_blk_r=%h != cs+meip=%h state=%0d",
                       ex_cs_meip_blk_r, segs[ZSEG_CS].base[31:5] + macro_eip[31:5], ex_state);
            end
            if (ret_fire && ((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE)) &&
                !cur_is_fast_shift && !cur_is_pure_load && !x87_fast_reg_fire && !x87_fast_fnstsw_fire && !x87_fast_m32_fire &&
                (core_fast_efl_c !== core_efl_c)) begin
                $fatal(1, "z486: core_fast_efl_c=%h != core_efl_c=%h op=%0d imm=%0d", core_fast_efl_c, core_efl_c, ex_uop.op, ex_uop.imm15);
            end
            if (((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE)) && (ex_uop.op == OP_RET_NEAR) && !cur_is_latch_wb &&
                !((cs_limit == 32'hFFFF_FFFF) || (!ex_mar.osz32 && (cs_limit >= 32'h0000_FFFF)))) begin
                $fatal(1, "z486: fast RET_NEAR with insufficient cs_limit=%h osz32=%0b", cs_limit, ex_mar.osz32);
            end
            if (((ex_state == EX_PRI_WR) || (ex_state == EX_SEC_WR) || (ex_state == EX_SEC_WAIT)) &&
                pri_br_res_r && pri_br_taken_r && !pri_fault_r && !pri_force_flush_r &&
                (pri_br_tgt_eq_r !== (pri_br_tgt_r == dbg_ex_pred_tgt_r))) begin
                $fatal(1, "z486: pri_br_tgt_eq_r=%0d != (pri_br_tgt_r==dbg_ex_pred_tgt_r) state=%0d", pri_br_tgt_eq_r, ex_state);
            end
            if (use_raw_gpr && (ex_state != EX_MSROM_ADDR) && ((ex_sp_delta_r != 6'sd0) || (ex_si_delta_r != 5'sd0) || (ex_di_delta_r != 5'sd0))) begin
                $fatal(1, "z486: ex_sp/si/di_delta_r nonzero (%0d/%0d/%0d) in use_raw_gpr state=%0d",
                       ex_sp_delta_r, ex_si_delta_r, ex_di_delta_r, ex_state);
            end
            if (d2_vipt_preread && (d2_vipt_s_k == 2'd1) && (a1_r.fast_is_push || (!use_ms_cand_r && (a2_stk_pr_lo12_w !== a2_stk_lin_w[11:0])))) begin
                $fatal(1, "z486: a2_stk_pr_lo12_w=%03h != a2_stk_lin_w[11:0]=%03h push=%0b umc=%0b",
                       a2_stk_pr_lo12_w, a2_stk_lin_w[11:0], a1_r.fast_is_push, use_ms_cand_r);
            end
            if (use_ms_cand_r && a2_to_m_for_mv) begin
                $fatal(1, "z486: use_ms_cand_r && a2_to_m_for_mv simultaneously active!");
            end
            if ((ecx_neg5_r !== (5'd0 - gpr[1][4:0])) || (ecx_lo5_z_r !== (gpr[1][4:0] == 5'd0)) || (ecx_lo5_1_r !== (gpr[1][4:0] == 5'd1))) begin
                $fatal(1, "z486: ecx_neg5/z/1=%02h/%b/%b != gpr[1]=%08h", ecx_neg5_r, ecx_lo5_z_r, ecx_lo5_1_r, gpr[1]);
            end
            if (e_can_chain_st_c && ((ex_uop.op == OP_JCC_REL) || (ex_uop.op == OP_RET_NEAR))) begin
                $fatal(1, "z486: JCC/RET unexpectedly in e_can_chain_st_c!");
            end
            if (ret_fire_state_k && ex_uop.uop_end && ((m_to_e_nost_c || m_to_e_st_c) !== m_to_e_pre)) begin
                $fatal(1, "z486: m_to_e_nost|st != m_to_e_pre on ret_fire_state_k!");
            end
            if (mmu_auth_req) begin
                logic [2:0] ref_auth_seg;
                ref_auth_seg = (ex_state == EX_PM_WAIT) ? pm_mem_seg : (ex_state == EX_X87_WAIT) ? xmem_seg : ex_auth_seg_r;
                if (mmu_auth_seg !== ref_auth_seg)
                    $fatal(1, "z486: mmu_auth_seg=%0d != ref=%0d state=%0d side_req=%0b", mmu_auth_seg, ref_auth_seg, ex_state, side_auth_req_r);
            end
            if (iq_to_a1_raw_w && !e_squash_w && a1_in_e_fwd_en_w && !e_w0_ea_fwd_ok_w) begin
                $fatal(1, "z486: a1_in_e_fwd_en_w=1 while e_w0_ea_fwd_ok_w=0! dst=%0d wb_msk=%02h ea_msk=%02h state=%0d",
                       ex_dst_idx_r, ex_wb_non_ptr_mask_r, iq_ea_gpr_mask, ex_state);
            end
            if (!use_raw_gpr && (ex_state != EX_INTA_WAIT) && !((ex_state == EX_PM_WAIT) && (pm_wait_mode_r != 2'd0))) begin
                logic signed [5:0] ref_sp_d;
                logic signed [4:0] ref_si_d, ref_di_d;
                if (ex_uop.sec_op == SEC_PUSH || ex_uop.mem_op == MEM_PUSH) ref_sp_d = -$signed({2'b00, cur_bytes});
                else if (ex_uop.mem_op == MEM_POP)                          ref_sp_d = $signed({2'b00, cur_bytes});
                else if (!ex_in_msrom && sp_imm8_track_ok_fn(ex_uop, ex_mar, cur_stack32)) ref_sp_d = sp_imm8_delta_fn(ex_mar);
                else                                                        ref_sp_d = 6'sd0;
                ref_si_d = ex_adv_esi_r ? $signed(st_d_esi_c) : 5'sd0;
                ref_di_d = (ex_adv_edi_r || sec_is_st_edi_w) ? $signed(st_d_edi_c) : 5'sd0;
                if ((ex_sp_delta_r !== ref_sp_d) || (ex_si_delta_r !== ref_si_d) || (ex_di_delta_r !== ref_di_d)) begin
                    $fatal(1, "z486: ex_sp/si/di_delta_r=%0d/%0d/%0d != ref=%0d/%0d/%0d state=%0d",
                           ex_sp_delta_r, ex_si_delta_r, ex_di_delta_r, ref_sp_d, ref_si_d, ref_di_d, ex_state);
                end
            end
            if ((ex_state != EX_PRI_WR) && (ex_state != EX_SEC_WR) && (ex_state != EX_SEC_WAIT) && pri_cmpxchg_eax_r) begin
                $fatal(1, "z486: pri_cmpxchg_eax_r=1 outside PRI/SEC states (state=%0d)", ex_state);
            end
            if (((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE)) && (ex_uop.op == OP_SYS_OP) &&
                (ex_uop.imm15 >= SYS_CPUID_EAX) && (ex_uop.imm15 <= SYS_CPUID_EDX) &&
                (t0_is_zero_r !== (t[0] == 32'd0))) begin
                $fatal(1, "z486: t0_is_zero_r=%b != (t[0]==0) t[0]=%h", t0_is_zero_r, t[0]);
            end
            if ((ex_state != EX_IDLE) && (ex_state != EX_PM_WAIT) && (ex_state != EX_INTA_WAIT) && !cs_changed_r &&
                (use_ms_cand_r || sec_is_st_ea_w) &&
                (ex_ms_def_base_r !== segs[ex_mar.eff_data_seg].base)) begin
                $fatal(1, "z486: ex_ms_def_base_r=%08h != segs[%0d].base=%08h state=%0d",
                       ex_ms_def_base_r, ex_mar.eff_data_seg, segs[ex_mar.eff_data_seg].base, ex_state);
            end
            if (((cur_src_a !== ref_sa) &&
                 !(ex_uop.op == OP_JCC_REL || ex_uop.op == OP_JMP_REL || ex_uop.op == OP_CALL_REL || ex_uop.op == OP_LOOP || ex_uop.op == OP_LEA)) ||
                ((cur_src_b !== ref_sb) &&
                 !(ex_uop.op == OP_JCC_REL || ex_uop.op == OP_JMP_REL || ex_uop.op == OP_CALL_REL || ex_uop.op == OP_CALL_NEAR_ABS || ex_uop.op == OP_LOOP || ex_uop.op == OP_LEA))) begin
                $fatal(1, "z486: src mismatch sa=%h (ref %h) sb=%h (ref %h) op=%0d sa_code=%0d sb_code=%0d",
                       cur_src_a, ref_sa, cur_src_b, ref_sb, ex_uop.op, dbg_ex_uop_r.src_a, eff_src_b_code_fn(dbg_ex_uop_r));
            end
            if (((ex_state == EX_RUN && !x87_need_pre && !ex_run_needs_ld_w &&
                  !cur_is_probe_w && !cur_is_io_mem && !cur_is_fast_shift && !x87_fast_reg_fire && !x87_fast_fnstsw_fire && !x87_fast_m32_fire && !(cur_is_pure_load && e_m_ld_hit_r)) ||
                 (ex_state == EX_EXEC_CORE && !x87_fast_m32_fire && !cur_is_pure_load)) &&
                !cur_is_multi_ex && !cur_is_latch_wb) begin
                if (fast_gp_fault_c !== core_do_fault_c) begin
                    $fatal(1, "z486: fast_gp_fault_c=%0d != core_do_fault_c=%0d op=%0d imm=%0h",
                           fast_gp_fault_c, core_do_fault_c, ex_uop.op, ex_uop.imm15);
                end
                if (!fast_gp_fault_c && !ex_fused_v_r &&
                    ((fast_br_res_c !== core_br_res_c) || (fast_br_tk_c !== core_br_tk_c) ||
                     (fast_br_ind_c !== core_br_ind_c) || (fast_br_tk_c && (fast_br_tgt_c !== core_br_tgt_c)) ||
                     (fast_force_fl_c !== core_force_fl_c) || (core_hlt_next_c !== halted))) begin
                    $fatal(1, "z486: fast_br/fl mismatch op=%0d imm=%0h", ex_uop.op, ex_uop.imm15);
                end
            end
        end
        if (reset_n && a1_live_w && !a1_r.is_msrom && !a2_any_fault) begin
            if ((a1_r.uop.mem_op != MEM_NONE && a1_r.uop.mem_op != MEM_IO_RD && a1_r.uop.mem_op != MEM_IO_WR) &&
                (a1_r.fast_amode !== a1_r.uop.addr_mode)) begin
                $fatal(1, "z486: a1_r.fast_amode=%0d != uop.addr_mode=%0d 0f=%0d opc=%02h mod=%0d reg=%0d",
                       a1_r.fast_amode, a1_r.uop.addr_mode, a1_r.mar.pfx_0f, a1_r.mar.opcode,
                       a1_r.mar.mod, a1_r.mar.reg_f);
            end
            if ((a1_r.uop.mem_op != MEM_NONE && a1_r.uop.mem_op != MEM_IO_RD && a1_r.uop.mem_op != MEM_IO_WR) &&
                (a2_fast_seg_sel !== a1_r.uop.seg_sel)) begin
                $fatal(1, "z486: a2_fast_seg_sel=%0d != uop.seg_sel=%0d 0f=%0d opc=%02h",
                       a2_fast_seg_sel, a1_r.uop.seg_sel, a1_r.mar.pfx_0f, a1_r.mar.opcode);
            end
            if (a1_r.fast_is_push !== (a1_r.uop.mem_op == MEM_PUSH)) begin
                $fatal(1, "z486: a1_r.fast_is_push=%0d != MEM_PUSH 0f=%0d opc=%02h",
                       a1_r.fast_is_push, a1_r.mar.pfx_0f, a1_r.mar.opcode);
            end
            if (a1_r.fast_is_leave !== (a1_r.uop.op == OP_LEAVE)) begin
                $fatal(1, "z486: a1_r.fast_is_leave=%0d != OP_LEAVE 0f=%0d opc=%02h",
                       a1_r.fast_is_leave, a1_r.mar.pfx_0f, a1_r.mar.opcode);
            end
            if (a1_r.fast_uses_vipt !== uop_uses_vipt_fn(a1_r.uop)) begin
                $fatal(1, "z486: a1_r.fast_uses_vipt=%0d != uop=%0d 0f=%0d opc=%02h",
                       a1_r.fast_uses_vipt, uop_uses_vipt_fn(a1_r.uop), a1_r.mar.pfx_0f, a1_r.mar.opcode);
            end
            if (a2_non_ea_gmask !== ((a1_r.fast_amode == ADDR_EA) ? 8'd0 :
                                     a1_r.fast_is_pop_mem         ? 8'h10 :
                                     uop_addr_gpr_mask_fn(a1_r.uop, dbg_a1_mar_r, dbg_a1_ea_ctl_r, a1_r.fast_amode, a1_r.fast_is_leave))) begin
                $fatal(1, "z486: a2_non_ea_gmask=%02h != uop=%02h 0f=%0d opc=%02h",
                       a2_non_ea_gmask, uop_addr_gpr_mask_fn(a1_r.uop, dbg_a1_mar_r, dbg_a1_ea_ctl_r, a1_r.fast_amode, a1_r.fast_is_leave),
                       a1_r.mar.pfx_0f, a1_r.mar.opcode);
            end
        end
        if (reset_n && (ex_state == EX_SIDE_WAIT) && eu2_done && !eu2_div_fault && !eu2_eflags_we && (eu2_eflags_out !== eflags_arch)) begin
            $fatal(1, "z486: eu2_eflags_out=%h != eflags_arch=%h when !eu2_eflags_we!", eu2_eflags_out, eflags_arch);
        end
        if (reset_n && (ex_state == EX_RUN) && cur_is_fast_shift && !fsh_cnt_zero_c && (fast_sh_efl_c[EFL_BIT_CF] !== dbg_fast_sh_cf_ref)) begin
            $fatal(1, "z486: fast_sh CF=%b != ref=%b sz=%0d right=%b rcnt=%0d idx=%0d z=%b",
                   fast_sh_efl_c[EFL_BIT_CF], dbg_fast_sh_cf_ref, ex_fsh_sz_r, ex_fsh_right_r,
                   ex_dec_r.fsh_imm_rcnt, ex_dec_r.fsh_cf_idx, ex_dec_r.fsh_cf_zero);
        end
        if (reset_n && vipt_owner_is_m && e_needs_vipt_probe) begin
            $fatal(1, "z486: vipt_owner_is_m conflict with E in state=%0d e_from_m_r=%0d", ex_state, e_from_m_r);
        end
        if (reset_n && dcache_wr_ready && (e_pre_st_hit_w !== (e_pre_st_hit_mmu_w && e_st_any_ok_r))) begin
            $fatal(1, "z486: e_pre_st_hit_w=%b != mmu=%b && any=%b", e_pre_st_hit_w, e_pre_st_hit_mmu_w, e_st_any_ok_r);
        end
        if (reset_n && e_pre_st_commit_now && ws_valid_r && !ws_drain_now_w) begin
            $fatal(1, "z486: ws_valid_r overwritten without draining!");
        end
        if (reset_n && fast_store_valid && !fast_store_accepted) begin
            $fatal(1, "z486: fast_store_valid not accepted by l1_cache!");
        end
        if (reset_n && ((ex_state == EX_RUN) || (ex_state == EX_EXEC_CORE)) &&
            (ex_uop.op == OP_FLAGS_CTL) && ((ex_uop.imm15 == FCTL_POPF_COMMIT) || (ex_uop.imm15 == FCTL_IRET_COMMIT)) &&
            ex_sa_gpr_r) begin
            $fatal(1, "z486: POPF/IRET_COMMIT with GPR src_a!");
        end
        if (reset_n && ret_fire && !ret_sup_wb && (ex_uop.dst == REG_T0) && cur_is_fast_shift) begin
            $fatal(1, "z486: fast_shift targeting REG_T0!");
        end
        if (reset_n && a1_live_w && !a1_r.is_msrom && !a2_any_fault && !a1_r.uop.eu_sel[1] &&
            ((a1_r.uop.dst >= REG_T1 && a1_r.uop.dst <= REG_TMP_SEL) ||
             (a1_r.uop.dst == REG_DESC_LO) || (a1_r.uop.dst == REG_DESC_HI))) begin
            $fatal(1, "z486: single-uop ROM targeting temp dst=%0d!", a1_r.uop.dst);
        end
        if (reset_n && !vipt_owner_is_m && !rep_pipe_vipt_en && e_needs_vipt_probe) begin
            if (ex_vipt_seg_r != ((ex_state == EX_SEC_WR) ? sec_seg : cur_eff_seg)) begin
                $fatal(1, "z486: ex_vipt_seg_r=%0d != expected=%0d in state=%0d",
                       ex_vipt_seg_r, (ex_state == EX_SEC_WR) ? sec_seg : cur_eff_seg, ex_state);
            end
            if ((ex_vipt_ssel_hi_r  !== segs[ex_vipt_seg_r].sel[15:2]) ||
                (ex_vipt_sflags_r   !== segs[ex_vipt_seg_r].flags)     ||
                (ex_vipt_slim_eff_r !== (segs[ex_vipt_seg_r].flags[6] ? {segs[ex_vipt_seg_r].limit_raw, 12'hFFF}
                                                                      : {12'h000, segs[ex_vipt_seg_r].limit_raw}))) begin
                $fatal(1, "z486: ex_vipt_s* mismatch for seg=%0d in state=%0d", ex_vipt_seg_r, ex_state);
            end
        end
        if (reset_n && vipt_active_w && ((vipt_owner_is_m ? m_r.vipt_bytes : ex_vipt_bytes) == 4'd0)) begin
            $fatal(1, "z486: vipt_bytes==0 while vipt_active_w (owner_m=%b) in state=%0d!", vipt_owner_is_m, ex_state);
        end
        if (reset_n && rep_pipe_r && rep_pfn_diff_r && (rep_ds_pfn_r == rep_es_pfn_r)) begin
            $fatal(1, "z486: rep_pfn_diff_r=1 while rep_ds_pfn_r==rep_es_pfn_r (%05h)!", rep_ds_pfn_r);
        end
        if (reset_n && rep_pipe_r &&
            !((ex_state == EX_SEC_WR) && e_vipt_ok && rep_active && rep_ds_valid_r && !dr7_any_en_r &&
              !rep_ds_next_lin_lo_r[12] && !rep_ds_next_off_lo_r[12] && (rep_ds_next_off_lo_r[11:3] != 9'h1FF) &&
              (ex_uop.sec_op == SEC_ST_EDI) && !EFLAGS[EFL_BIT_DF])) begin
            $fatal(1, "z486: rep_pipe_r=1 invariant violated in state=%0d e_vipt_ok=%0b rep=%0b sec=%0d lin_lo=%04x off_lo=%04x",
                   ex_state, e_vipt_ok, rep_active, ex_uop.sec_op, rep_ds_next_lin_lo_r, rep_ds_next_off_lo_r);
        end
    end
    // synthesis translate_on


    // =========================================================================
    // Hardware Debugger Tap (`hw_dbg_*`)
    // =========================================================================
    generate
        if (ENABLE_HW_DEBUG) begin : gen_hw_dbg
            logic [31:0] hw_dbg_mux;
            always_comb begin
                case (hw_dbg_sel)
                    5'h00: hw_dbg_mux = EAX;
                    5'h01: hw_dbg_mux = ECX;
                    5'h02: hw_dbg_mux = EDX;
                    5'h03: hw_dbg_mux = EBX;
                    5'h04: hw_dbg_mux = ESP;
                    5'h05: hw_dbg_mux = EBP;
                    5'h06: hw_dbg_mux = ESI;
                    5'h07: hw_dbg_mux = EDI;
                    5'h08: hw_dbg_mux = EIP;
                    5'h09: hw_dbg_mux = eflags_arch;
                    5'h0A: hw_dbg_mux = {CS, ES};
                    5'h0B: hw_dbg_mux = {DS, SS};
                    5'h0C: hw_dbg_mux = {GS, FS};
                    5'h0D: hw_dbg_mux = segs[ZSEG_CS].base;
                    5'h0E: hw_dbg_mux = CR0;
                    5'h0F: hw_dbg_mux = CR2;
                    5'h10: hw_dbg_mux = CR3;
                    5'h11: hw_dbg_mux = DR6;
                    5'h12: hw_dbg_mux = DR7;
                    5'h13: hw_dbg_mux = {irq_notify_vec, exc_notify_vec,
                                         x87_ferr, x87_busy, nmi_latched, intr,
                                         triple_fault_r, pm_busy, ex_in_msrom, dpi_uop_faulted,
                                         halted, vm, segs[ZSEG_CS].flags[7], segs[ZSEG_SS].flags[7],
                                         CR0[31], pe, cpl};
                    5'h14: hw_dbg_mux = {ex_mar.opcode, d2_mar.opcode, 5'd0, cur_uip};
                    5'h15: hw_dbg_mux = {12'd0, ex_state, ibuf_count,
                                         d2_valid, d2_ready, throttle_hold, rep_active,
                                         i_issue, i_first, eu2_busy, x87_busy, pm_busy, 1'b0};
                    5'h16: hw_dbg_mux = {16'd0, dcache_wr_ready, dcache_vipt_probe_ready, fast_store_valid,
                                         e_vipt_ok, mmu_auth_req, mmu_auth_done, mmu_auth_fault,
                                         dcache_req_valid, dcache_req_accepted, dcache_req_complete,
                                         dcache_read_complete, io, write, ready, valid, inta};
                    5'h17: hw_dbg_mux = {16'd0, icache_req_complete, icache_req_accepted, icache_req_valid,
                                         pf_ic_req, pf_ic_done, pf_ic_pfault, walk_biu_pending,
                                         dcache_stores_drained, smc_pending_r, ex_flush_v_r,
                                         ex_br_v_r, ex_br_tk_r, cache_off_req, fast_off_req, 2'd0};
                    5'h18: hw_dbg_mux = dbg_x87_state;
                    default: hw_dbg_mux = 32'd0;
                endcase
            end
            assign hw_dbg_data         = hw_dbg_mux;
            assign hw_dbg_issue_valid  = i_issue;
            assign hw_dbg_issue_eip    = macro_eip;
            assign hw_dbg_issue_cs     = CS;
            assign hw_dbg_uip          = {1'b0, cur_uip};
            assign hw_dbg_event_valid  = irq_notify_valid;
            assign hw_dbg_event_vector = irq_notify_vec;
            assign hw_dbg_exc_valid    = exc_notify_valid;
            assign hw_dbg_exc_vector   = exc_notify_vec;
            assign hw_dbg_halted       = halted;
            assign hw_dbg_fetch_valid  = pf_ic_done;
            assign hw_dbg_fetch_eip    = d1_eip_w;
        end else begin : gen_no_hw_dbg
            assign hw_dbg_data         = 32'd0;
            assign hw_dbg_issue_valid  = 1'b0;
            assign hw_dbg_issue_eip    = 32'd0;
            assign hw_dbg_issue_cs     = 16'd0;
            assign hw_dbg_uip          = 12'd0;
            assign hw_dbg_event_valid  = 1'b0;
            assign hw_dbg_event_vector = 8'd0;
            assign hw_dbg_exc_valid    = 1'b0;
            assign hw_dbg_exc_vector   = 8'd0;
            assign hw_dbg_halted       = 1'b0;
            assign hw_dbg_fetch_valid  = 1'b0;
            assign hw_dbg_fetch_eip    = 32'd0;
        end
    endgenerate

    // synthesis translate_off
    // Co-simulation taps for z486_MiSTer/z486_mister_sim.sv (sampled on !clk_sys before rising edge)
    wire        cosim_zf_now        = (ex_sz_r == 2'd0) ? (fres_next_c[7:0]  == 8'd0)  :
                                      (ex_sz_r == 2'd1) ? (fres_next_c[15:0] == 16'd0) :
                                                          (fres_next_c       == 32'd0);
    wire        cosim_sf_now        = (ex_sz_r == 2'd0) ? fres_next_c[7]  :
                                      (ex_sz_r == 2'd1) ? fres_next_c[15] : fres_next_c[31];
    wire        cosim_pf_now        = ~(^fres_next_c[7:0]);
    wire [31:0] cosim_ret_efl_now   = ret_upd_szp
                                    ? ((ret_efl_final & ~32'h0000_00C4) |
                                       (cosim_zf_now ? 32'h40 : 32'd0) |
                                       (cosim_sf_now ? 32'h80 : 32'd0) |
                                       (cosim_pf_now ? 32'h04 : 32'd0))
                                    : ret_efl_final;
    logic [31:0] cosim_ecx_ret_c;
    always_comb begin
        cosim_ecx_ret_c = ptr_mod[1] ? ecx_dec_asz_w : gm[1];
        if (pwh1_next_c[3]) cosim_ecx_ret_c[7:0]   = lw1_next_c[7:0];
        if (pwh1_next_c[4]) cosim_ecx_ret_c[15:8]  = lw1_next_c[15:8];
        if (pwh1_next_c[5]) cosim_ecx_ret_c[31:16] = lw1_next_c[31:16];
        if (pwh0_next_c[3]) cosim_ecx_ret_c[7:0]   = lw0_next_c[7:0];
        if (pwh0_next_c[4]) cosim_ecx_ret_c[15:8]  = lw0_next_c[15:8];
        if (pwh0_next_c[5]) cosim_ecx_ret_c[31:16] = lw0_next_c[31:16];
    end
    wire        cosim_fused_issue_now = 1'b0;
    wire [31:0] cosim_fused_eip_now   = 32'd0;
    wire        cosim_can_chain_now = ret_fire && w0_hit_ok_c && !smc_active_now && ex_uop.uop_end && !ret_need_fl &&
                                      !((ret_take_tf || ret_take_db) && !single_step);
    wire        cosim_m_issue_now   = m_to_e_fire && ((ex_state == EX_IDLE) || cosim_can_chain_now);
    wire        cosim_a2_issue_now  = !m_to_e_fire && (a2_to_e_msrom_fire || a2_to_e_fault_fire) &&
                                      (a1_r.fetch_fkind == 2'd0) && !a2_bp_fault &&
                                      (ex_state == EX_IDLE);
    wire        cosim_issue_now     = cosim_m_issue_now || cosim_a2_issue_now;
    wire [31:0] cosim_issue_eip_now = cosim_m_issue_now ? m_r.macro_eip : a1_r.macro_eip;
    wire [15:0] cosim_issue_cs_now  = CS;
    wire [31:0] cosim_eflags_now    = (ex_state == EX_IDLE) ? eflags_arch : cosim_ret_efl_now;
    wire [31:0] cosim_ecx_now       = pm_gpr_mod[1] ? pm_gpr_val_c[1] : (ret_fire ? cosim_ecx_ret_c : gm[1]);
    wire        cosim_rpti_now      = ((ex_state == EX_RUN) && x87_need_pre && x87_pre_irq_abort) ||
                                      ((ex_state == EX_X87_WAIT) && x87_done && x87_irq_abort);
    // synthesis translate_on

endmodule
