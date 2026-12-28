//
// z486x Unified Segment Check, 2-Cycle VIPT Finalizer, TLB/Page-Walker & Multi-Dword/IO/INTA Arbitrator
// Strictly honors the AGENTS.md 2-cycle VIPT lookup (D2) / finalize (EX1) boundary.
//
`include "z486_platform.svh"
`include "z486_types.svh"

module z486_mmu_arb (
    input  logic              clk,
    input  logic              reset_n,

    // Architectural mode & control registers
    input  logic              a20_enable,
    input  logic              pe,
    input  logic              vm,
    input  logic [1:0]        cpl,
    input  logic [31:0]       cr0,
    input  logic [31:0]       cr3,
    input  z486_seg_t        segs [0:7],

    // Hardware data watchpoints (DR0..DR3, DR7)
    input  logic [31:0]       dr0,
    input  logic [31:0]       dr1,
    input  logic [31:0]       dr2,
    input  logic [31:0]       dr3,
    input  logic [31:0]       dr7,
    input  logic              dbg_data_clear,
    output logic [3:0]        dbg_data_match_out,
    output logic              dbg_data_trap_hit_out,

    // TLB maintenance
    input  logic              tlb_flush_all,
    input  logic              tlb_invlpg_valid,
    input  logic [31:0]       tlb_invlpg_lin,

    // Stage 1 (D2) VIPT Preread Lookup (12-bit page offset ONLY for L1D RAMs; async MLAB D-TLB uses Stage-M FF!)
    input  logic              d2_vipt_preread,
    input  logic [11:0]       d2_vipt_lo12_in,
    output logic              d2_vipt_ready,

    // Stage 2 (M / EX) VIPT Fast-Path Finalize (1-cycle aligned load / posted store)
    input  logic              e_needs_vipt_probe_in,
    input  logic              ex_vipt_active,
    input  logic              ex_vipt_load_req,
    input  logic              ex_vipt_match_in,
    input  logic              ex_vipt_is_write,
    input  logic              ex_vipt_supervisor,
    input  logic              ex_vipt_seg_linear,
    input  logic [2:0]        ex_vipt_seg,
    input  logic [13:0]       ex_vipt_ssel_hi_in,
    input  logic [15:0]       ex_vipt_sflags_in,
    input  logic [31:0]       ex_vipt_slim_eff_in,
    input  logic [31:0]       ex_vipt_off,
    input  logic [31:0]       ex_vipt_lin_in,
    input  logic [19:0]       m_vipt_tlb_vpn_in,
    input  logic  [7:0]       m_l0_raddr_in,
    input  logic [19:0]       ex_vipt_tlb_vpn_in,
    input  logic [3:0]        ex_vipt_bytes,      // 1, 2, 4
    input  logic              rep_vipt_pfn_valid,
    input  logic [19:0]       rep_vipt_pfn,
    // Pure-FF Stage-E VIPT load resolve inputs (severs fast_tlb completely from l1_cache -> -7.0ns!)
    input  logic              e_res_valid_in,
    input  logic              e_res_valid_raw_in,
    input  logic [31:0]       e_res_phys_in,
    input  logic  [3:0]       e_res_be_in,
    input  logic              m_res_valid_in,
    input  logic  [3:0]       m_res_be_in,
    output logic              ex_vipt_hit,
    output logic              ex_vipt_split_lo_hit,
    output logic              vipt_probe_match_out,
    output logic              vipt_probe_w_ok_out,
    output logic              vipt_rd_tlb_ok_out,
    output logic              vipt_ram_rd_ok_out,
    output logic              vipt_wr_tlb_ok_out,
    output logic              vipt_ram_wr_ok_out,
    output logic              vipt_vga_wr_ok_out,
    output logic [31:0]       vipt_phys_out,
    output logic              vipt_is_vga_out,
    output logic              vipt_single_dw_out,
    output logic [31:0]       ex_vipt_rdata,
    output logic              ex_vipt_seg_fault,
    output logic [7:0]        ex_vipt_seg_vec,
    output logic              ex_vipt_seg_has_err,
    output logic [15:0]       ex_vipt_seg_err,

    // Pre-translated Stage-W fast store drain & Stage-E read-miss launch
    input  logic              e_pre_st_req,
    input  logic              e_pre_rd_miss_req,
    input  logic              e_pre_st_tlb_ok,
    input  logic              e_pre_st_vga_ok,
    input  logic              e_pre_rd_tlb_ok,
    input  logic              e_pre_is_vga,
    input  logic [31:0]       e_pre_lin,
    input  logic [31:0]       e_pre_phys,
    input  logic [3:0]        e_pre_bytes,
    input  logic [31:0]       e_pre_st_phys,
    input  logic [3:0]        e_pre_st_be,
    input  logic [31:0]       e_pre_wdata,
    output logic              e_pre_st_hit,
    output logic              mmu_dcache_busy_out,
    output logic              dr7_any_data_out,

    // Authoritative Demand Port (unaligned, split-page, VIPT miss, RMW, PROBE_W, IO, INTA, PM, X87)
    input  logic              auth_req,
    input  z486_auth_kind_t  auth_kind,
    input  logic              auth_supervisor,
    input  logic              auth_seg_linear,
    input  logic [2:0]        auth_seg,
    input  logic [31:0]       auth_off,
    input  logic [31:0]       auth_lin_in,
    input  logic [3:0]        auth_bytes,         // 1..10
    input  logic [63:0]       auth_wdata64,
    (* maxfan = 8 *) output logic auth_done,
    output logic              auth_fault,
    output logic [7:0]        auth_fault_vec,
    output logic              auth_fault_has_err,
    output logic [15:0]       auth_fault_err,
    output logic              auth_cr2_we,
    output logic [31:0]       auth_cr2_val,
    output logic [63:0]       auth_rdata64,
    output logic [31:0]       auth_lin_out,

    // Instruction Prefetch Line Port (from z486_btb_pf)
    input  logic              pf_ic_req,
    input  logic [31:0]       pf_ic_lin,
    output logic              pf_ic_accepted,
    output logic              pf_ic_done,
    output logic              pf_ic_pfault,
    output logic [2:0]        pf_ic_pfcode,
    output logic [127:0]      pf_ic_line,

    // Co-simulation tap
    output logic              walk_biu_pending,

    // Memory / Cache Unit Interface (`memory.sv`)
    output logic              dcache_req_valid,
    output logic [31:0]       dcache_req_phys_addr_raw,
    output logic [11:0]       dcache_req_preread_offset,
    output logic              dcache_req_preread_priority,
    output logic              dcache_req_write,
    output logic [3:0]        dcache_req_be,
    output logic [31:0]       dcache_req_wdata,
    output logic [31:0]       dcache_direct_wdata,
    output logic              dcache_req_is_io,
    output logic              dcache_req_is_inta,
    output logic              dcache_req_is_vga_mem,
    input  logic              dcache_req_accepted,
    input  logic              dcache_req_complete,
    input  logic              dcache_read_complete,
    input  logic [31:0]       dcache_rdata,

    output logic              fast_store_valid,
    output logic [31:0]       fast_store_phys_addr_raw,
    output logic [3:0]        fast_store_be,
    output logic [31:0]       fast_store_wdata,
    input  logic              dcache_wr_ready,

    output logic              dcache_vipt_probe_valid,
    output logic [11:0]       dcache_vipt_probe_offset,
    input  logic              dcache_vipt_probe_ready,
    input  logic              dcache_vipt_probe_accepted,
    output logic              dcache_vipt_resolve_valid,
    output logic [31:0]       dcache_vipt_resolve_phys_addr_raw,
    output logic  [3:0]       dcache_vipt_resolve_be,
    input  logic              dcache_vipt_resolve_hit,
    input  logic [31:0]       dcache_vipt_resolve_data,

    output logic              icache_req_valid,
    output logic [31:0]       icache_req_phys_addr_raw,
    input  logic              icache_req_accepted,
    input  logic              icache_req_complete,
    input  logic [127:0]      icache_rdata
);

    wire cr0_pg = cr0[31];
    wire cr0_am = cr0[18];
    wire cr0_wp = cr0[16];

    // check_segment_access is defined in z486_types.svh (shared with Stage A2->M precompute)

    // Note: EFLAGS.AC is passed in cr0_ac_unused? Let's expose eflags_ac cleanly via cr0[19] or dedicated wire:
    // Actually cr0 bit 19 is reserved=0 on 486, so top-level can pass (cr0 | {12'd0, efl_ac, 19'd0}) OR let's check cr0[19]!
    wire efl_ac_in = cr0[19];

    // -------------------------------------------------------------------------
    // Serialized 1-DR/cycle Interval Data Watchpoint Matcher (only runs in
    // MS_DBG_CHK when dr7_any_data_r==1 -> 1 comparator instead of 8!)
    // -------------------------------------------------------------------------
    wire [3:0] dr7_en_mask = { |dr7[7:6], |dr7[5:4], |dr7[3:2], |dr7[1:0] };
    logic [3:0] dbg_match_r;
    logic       dbg_trap_r;
    logic       dr7_any_data_r;
    logic [1:0] dbg_idx_r;

    // -------------------------------------------------------------------------
    // Authoritative 32-entry 4-way TLB + 256-entry VIPT Sidecar TLB + Page Walker
    // -------------------------------------------------------------------------
    logic [31:0] tlb_lin_addr;
    logic [19:0] tlb_next_vpn;
    wire         tlb_hit;
    wire  [31:0] tlb_phys_addr;
    wire         tlb_writable;
    wire         tlb_user;
    wire         tlb_dirty;
    wire         tlb_is_vga_mem;

    wire         vipt_tlb_hit;
    wire  [31:0] vipt_tlb_phys;
    wire         vipt_tlb_writable;
    wire         vipt_tlb_user;
    wire         vipt_tlb_dirty;
    wire         vipt_tlb_is_vga;

    wire         vipt_refill_valid;
    logic        pw_walk_req;
    logic        pw_is_write;
    logic [1:0]  pw_cpl;
    wire         pw_done;
    wire         pw_fault;
    wire  [2:0]  pw_fault_code;
    wire  [19:0] pw_pfn;
    wire         pw_writable, pw_user, pw_dirty;
    wire         pw_mem_rd, pw_mem_wr;
    wire  [31:0] pw_mem_addr, pw_mem_wdata;
    logic        pw_mem_ready;

    logic        vipt_dcache_ok_r;
    wire         vipt_probe_match   = vipt_dcache_ok_r && ex_vipt_match_in;

    paging_tlb u_tlb (
        .clk                  (clk),
        .reset_n              (reset_n),
        .next_vpn             (tlb_next_vpn),
        .linear_addr          (tlb_lin_addr),
        .hit                  (tlb_hit),
        .physical_addr        (tlb_phys_addr),
        .writable             (tlb_writable),
        .user                 (tlb_user),
        .dirty                (tlb_dirty),
        .is_vga_mem           (tlb_is_vga_mem),
        .vipt_preread         (1'b0),
        .vipt_preread_index   (8'd0),
        .vipt_resolve_valid   (1'b1),
        .vipt_resolve_linear  (ex_vipt_lin_in),
        .vipt_hit             (vipt_tlb_hit),
        .vipt_physical_addr   (vipt_tlb_phys),
        .vipt_writable        (vipt_tlb_writable),
        .vipt_user            (vipt_tlb_user),
        .vipt_dirty           (vipt_tlb_dirty),
        .vipt_is_vga_mem      (vipt_tlb_is_vga),
        .vipt_refill_valid    (vipt_refill_valid),
        .vipt_refill_vpn      (tlb_lin_addr[31:12]),
        .vipt_refill_pfn      (tlb_phys_addr[31:12]),
        .vipt_refill_writable (tlb_writable),
        .vipt_refill_user     (tlb_user),
        .vipt_refill_dirty    (tlb_dirty),
        .update_valid         (pw_done && !pw_fault),
        .update_vpn           (tlb_lin_addr[31:12]),
        .update_pfn           (pw_pfn),
        .update_writable      (pw_writable),
        .update_user          (pw_user),
        .update_dirty         (pw_dirty),
        .invalidate_all       (tlb_flush_all),
        .invalidate_page      (tlb_invlpg_valid),
        .invalidate_vpn       (tlb_invlpg_lin[31:12])
    );

    paging_walker u_walker (
        .clk             (clk),
        .reset_n         (reset_n),
        .walk_request    (pw_walk_req),
        .linear_addr     (tlb_lin_addr),
        .is_write        (pw_is_write),
        .cpl             (pw_cpl),
        .cr3             (cr3),
        .wp_enable       (cr0_wp),
        .walk_done       (pw_done),
        .walk_fault      (pw_fault),
        .fault_code      (pw_fault_code),
        .result_pfn      (pw_pfn),
        .result_writable (pw_writable),
        .result_user     (pw_user),
        .result_dirty    (pw_dirty),
        .mem_rd          (pw_mem_rd),
        .mem_wr          (pw_mem_wr),
        .mem_addr        (pw_mem_addr),
        .mem_wdata       (pw_mem_wdata),
        .mem_data        (dcache_rdata),
        .mem_ready       (pw_mem_ready),
        .mem_rd_ready    (dcache_read_complete)
    );

    // -------------------------------------------------------------------------
    // Stage 1 (D2) & Stage 2 (EX1) VIPT Fast Path
    // -------------------------------------------------------------------------
    assign d2_vipt_ready            = dcache_vipt_probe_ready;
    assign dcache_vipt_probe_valid  = d2_vipt_preread;
    assign dcache_vipt_probe_offset = d2_vipt_lo12_in;

    // 256-entry direct-mapped 1-M10K synchronous Stage-M L0 D-TLB (4-bit epoch valid in M10K bits [39:36] -> 0 valid FFs!)
    // + 2-entry pure-FF Stage-E fast L0 D-TLB for cold legacy/MSROM/REP probes (-90 ALMs, 0% hot IPC impact!)
    `Z486_BLOCK_RAM_NO_RW_CHECK logic [39:0] m_l0_tlb [0:255];
    logic [3:0]  m_l0_epoch_r;
    logic        m_l0_dirty_r;
    logic        m_l0_init_done;
    logic [7:0]  m_l0_init_idx;
    logic [39:0] m_l0_q;
    logic        m_l0_rw_haz_q;

    localparam int FAST_TLB_N = 2;
    logic [FAST_TLB_N-1:0] fast_tlb_v;
    logic [19:0] fast_tlb_vpn [0:FAST_TLB_N-1];
    logic [19:0] fast_tlb_pfn [0:FAST_TLB_N-1];
    logic [FAST_TLB_N-1:0] fast_tlb_u;
    logic [FAST_TLB_N-1:0] fast_tlb_w;
    logic [FAST_TLB_N-1:0] fast_tlb_d;
    logic [FAST_TLB_N-1:0] fast_tlb_vga;
    logic        fast_tlb_lru;
    // 1-cycle pipelined fast_tlb / m_l0_tlb refill registers (severs u_tlb -> auth_p0_perm_ok from fast_tlb FFs!)
    logic        ft_refill_pend_r;
    logic [19:0] ft_refill_vpn_r;
    logic [19:0] ft_refill_pfn_r;
    logic        ft_refill_u_r;
    logic        ft_refill_w_r;
    logic        ft_refill_d_r;
    logic        ft_refill_vga_r;
    logic        ft_refill_touch_r;
    logic        ft_refill_idx_r;

    // 2-entry hot ITLB + 1-cycle direct L1 I-cache fast path (decoupled from demand mstate!)
    logic [1:0]  itlb_v;
    logic [19:0] itlb_vpn [0:1];
    logic [19:0] itlb_pfn [0:1];
    logic        itlb_u   [0:1];
    logic        itlb_repl;
    logic        ic_fast_busy;

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            vipt_dcache_ok_r <= 1'b0;
        end else if (d2_vipt_preread) begin
            vipt_dcache_ok_r <= dcache_vipt_probe_accepted;
        end else begin
            vipt_dcache_ok_r <= 1'b0;
        end
    end

    // Register slow cross-chip ps2.a20_enable locally inside MMU (changes only on rare port 64h/92h write!)
    // Dedicated preserved copy for ex_vipt_lin_a20 kills 2.461ns cross-chip IC on Stage 8.26 S04 #3 e_res_valid_r!
    logic        a20_enable_r;
    (* preserve, altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) logic a20_en_vipt_r;
    wire [31:0] ex_vipt_lin        = ex_vipt_lin_in;
    assign      vipt_probe_match_out = vipt_probe_match;
    wire [31:0] ex_vipt_lin_a20    = a20_en_vipt_r ? ex_vipt_lin : (ex_vipt_lin & ~32'h0010_0000);
    wire        ex_vipt_single_dw  = ex_vipt_bytes[3]
                                   ? (ex_vipt_is_write ? ((ex_vipt_lin[1:0] == 2'b00) && !(ex_vipt_lin[11:3] == 9'h1FF && ex_vipt_lin[2:0] != 3'd0))
                                                       : ((ex_vipt_lin[1:0] == 2'b00) && (ex_vipt_lin[5:2] != 4'b1111)))
                                   : (({1'b0, ex_vipt_lin[1:0]} + {1'b0, ex_vipt_bytes[2:0]}) <= 4'd4);
    wire        ex_vipt_user_m     = !ex_vipt_supervisor && (cpl == 2'd3);
    wire        ex_vipt_need_w     = ex_vipt_is_write;

    typedef enum logic [3:0] {
        MS_IDLE        = 4'd0,
        MS_CHK_P0      = 4'd1,
        MS_WALK_P0     = 4'd2,
        MS_CHK_P1      = 4'd3,
        MS_WALK_P1     = 4'd4,
        MS_CHUNK_REQ   = 4'd5,
        MS_CHUNK_WAIT  = 4'd6,
        MS_DBG_CHK     = 4'd7,
        MS_INTA_1      = 4'd8,
        MS_INTA_2      = 4'd9,
        MS_IC_CHK      = 4'd10,
        MS_IC_WALK     = 4'd11,
        MS_IC_REQ      = 4'd12,
        MS_IC_WAIT     = 4'd13,
        MS_CHUNK_FIN   = 4'd14,
        MS_SEG_CHK     = 4'd15
    } mstate_t;

    mstate_t mstate;

    // Dedicated CSA Segment Checkers (100% separate auth vs ex_vipt; auth pipelined across MS_IDLE -> MS_SEG_CHK -> MS_CHK_P0
    // -> severs ex_state.EX_PM_WAIT -> segs[] -> LessThan3 -> auth_seg_vec_r -0.704ns S05 #1 / -0.268ns S03 #1!)
    z486_seg_t aseg_v_c;
    always_comb begin
        case (auth_seg)
            3'd0:    aseg_v_c = segs[0];
            3'd1:    aseg_v_c = segs[1];
            3'd2:    aseg_v_c = segs[2];
            3'd4:    aseg_v_c = segs[4];
            3'd5:    aseg_v_c = segs[5];
            default: aseg_v_c = segs[3];
        endcase
    end
    wire [31:0]  aseg_lim_eff_w = aseg_v_c.flags[6] ? {aseg_v_c.limit_raw, 12'hFFF}
                                                    : {12'h000, aseg_v_c.limit_raw};
    logic [31:0] aoff_r;
    logic [13:0] aseg_sel_hi_r;
    logic [15:0] aseg_flags_r;
    logic [31:0] aseg_lim_eff_r;
    logic        auth_seg_fault_w, auth_seg_herr_w;
    logic [7:0]  auth_seg_vec_w;
    logic [15:0] auth_seg_err_w;
    logic        vipt_seg_fault, vipt_seg_herr;
    logic [7:0]  vipt_seg_vec;
    logic [15:0] vipt_seg_err;

    (* altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) logic        auth_seg_fault_r;
    logic        auth_seg_herr_r;
    (* altera_attribute = "-name PHYSICAL_SYNTHESIS_REGISTER_RETIMING OFF" *) logic [7:0]  auth_seg_vec_r;
    logic [15:0] auth_seg_err_r;

    always_comb begin
        check_segment_access(
            aseg_lin_r,
            aseg_r,
            aseg_sel_hi_r,
            aseg_flags_r,
            aseg_lim_eff_r,
            alin_r[1:0],
            aoff_r,
            abytes_r,
            (akind_r == AUTH_WR || akind_r == AUTH_PROBE_W),
            asup_r,
            pe, pe && vm, cpl, cr0_am, efl_ac_in,
            auth_seg_fault_w, auth_seg_vec_w, auth_seg_herr_w, auth_seg_err_w
        );
        check_segment_access(
            ex_vipt_seg_linear,
            ex_vipt_seg,
            ex_vipt_ssel_hi_in,
            ex_vipt_sflags_in,
            ex_vipt_slim_eff_in,
            ex_vipt_lin[1:0],
            ex_vipt_off,
            ex_vipt_bytes,
            ex_vipt_need_w,
            ex_vipt_supervisor,
            pe, pe && vm, cpl, cr0_am, efl_ac_in,
            vipt_seg_fault, vipt_seg_vec, vipt_seg_herr, vipt_seg_err
        );
    end
    wire auth_seg_fault = auth_seg_fault_r;
    wire [7:0] auth_seg_vec = auth_seg_vec_r;
    wire auth_seg_herr  = auth_seg_herr_r;
    wire [15:0] auth_seg_err = auth_seg_err_r;

    assign ex_vipt_seg_fault   = ex_vipt_active && vipt_seg_fault;
    assign ex_vipt_seg_vec     = vipt_seg_vec;
    assign ex_vipt_seg_has_err = vipt_seg_herr;
    assign ex_vipt_seg_err     = vipt_seg_err;

    // Stage-M 256-entry 1-M10K L0 D-TLB decode (registered m_l0_q -> ONE 3-LUT res_phys_hi_w + 4-LUT 12b tag + 4b epoch!)
    wire  [3:0] m_l0_ep_q  = m_l0_q[39:36];
    wire [11:0] m_l0_tag_q = m_l0_q[35:24];
    wire [19:0] m_l0_pfn_q = m_l0_q[23:4];
    wire        m_l0_u_q   = m_l0_q[3];
    wire        m_l0_w_q   = m_l0_q[2];
    wire        m_l0_d_q   = m_l0_q[1];
    wire        m_l0_vga_q = m_l0_q[0];
    (* keep *) wire [3:0] m_l0_eq4 = {
        (m_l0_tag_q[11:9] == m_vipt_tlb_vpn_in[19:17]),
        (m_l0_tag_q[8:6]  == m_vipt_tlb_vpn_in[16:14]),
        (m_l0_tag_q[5:3]  == m_vipt_tlb_vpn_in[13:11]),
        (m_l0_tag_q[2:0]  == m_vipt_tlb_vpn_in[10:8])
    };
    wire m_l0_v_m_w     = m_l0_init_done && !m_l0_rw_haz_q && (m_l0_ep_q == m_l0_epoch_r);
    (* keep *) wire m_l0_hit_w = m_l0_v_m_w && (&m_l0_eq4);
    wire m_l0_rd_ok_w   = m_l0_hit_w && (!ex_vipt_user_m || m_l0_u_q);
    wire m_l0_ramr_ok_w = m_l0_rd_ok_w && !m_l0_vga_q;
    wire m_l0_wr_ok_w   = m_l0_rd_ok_w && m_l0_d_q && (!(ex_vipt_user_m || cr0_wp) || m_l0_w_q);
    wire m_l0_ramw_ok_w = m_l0_wr_ok_w && !m_l0_vga_q;
    wire m_l0_vgaw_ok_w = m_l0_wr_ok_w &&  m_l0_vga_q;

    // 4-entry pure-FF Stage-E fast D-TLB lookup (only for Stage-E legacy/MSROM/REP probes!)
    (* keep *) wire [FAST_TLB_N-1:0] fast_e_lo, fast_e_hi;
    (* keep, maxfan = 10 *) wire [FAST_TLB_N-1:0] fast_e_hit_k;
    genvar fi;
    generate
        for (fi = 0; fi < FAST_TLB_N; fi++) begin : gen_fast_tlb_cmp
            (* keep *) wire [5:0] eq6_e = {
                (fast_tlb_vpn[fi][17:15] == ex_vipt_tlb_vpn_in[17:15]),
                (fast_tlb_vpn[fi][14:12] == ex_vipt_tlb_vpn_in[14:12]),
                (fast_tlb_vpn[fi][11:9]  == ex_vipt_tlb_vpn_in[11:9]),
                (fast_tlb_vpn[fi][8:6]   == ex_vipt_tlb_vpn_in[8:6]),
                (fast_tlb_vpn[fi][5:3]   == ex_vipt_tlb_vpn_in[5:3]),
                (fast_tlb_vpn[fi][2:0]   == ex_vipt_tlb_vpn_in[2:0])
            };
            assign fast_e_lo[fi]    = &eq6_e;
            assign fast_e_hi[fi]    = fast_tlb_v[fi] && (fast_tlb_vpn[fi][19:18] == ex_vipt_tlb_vpn_in[19:18]);
            assign fast_e_hit_k[fi] = fast_e_lo[fi] & fast_e_hi[fi];
        end
    endgenerate
    reg [FAST_TLB_N-1:0] ft_touch_h_r;
    reg                  ft_touch_pend_r;
    always_ff @(posedge clk) begin
        if (ex_vipt_active && cr0_pg && e_needs_vipt_probe_in)
            ft_touch_h_r <= fast_e_hit_k;
    end
    wire [19:0] fast_e_pfn_w  = ({20{fast_e_hit_k[0]}} & fast_tlb_pfn[0]) |
                                ({20{fast_e_hit_k[1]}} & fast_tlb_pfn[1]);

    wire [FAST_TLB_N-1:0] ft_vga_perm  = fast_tlb_vga;
    wire [FAST_TLB_N-1:0] ft_rd_perm   = (ex_vipt_user_m ? fast_tlb_u : {FAST_TLB_N{1'b1}});
    wire [FAST_TLB_N-1:0] ft_ramr_perm = ft_rd_perm & ~fast_tlb_vga;
    wire [FAST_TLB_N-1:0] ft_wr_base   = ft_rd_perm & fast_tlb_d &
                                         ((ex_vipt_user_m || cr0_wp) ? fast_tlb_w : {FAST_TLB_N{1'b1}});
    wire [FAST_TLB_N-1:0] ft_wr_perm   = ft_wr_base;
    wire [FAST_TLB_N-1:0] ft_ramw_perm = ft_wr_base & ~fast_tlb_vga;
    wire [FAST_TLB_N-1:0] ft_vgaw_perm = ft_wr_base &  fast_tlb_vga;
    wire        fast_e_vga_w   = |(fast_e_hit_k & ft_vga_perm);
    wire        fast_e_rd_ok   = |(fast_e_hit_k & ft_rd_perm);
    wire        fast_e_ramr_ok = |(fast_e_hit_k & ft_ramr_perm);
    wire        fast_e_wr_ok   = |(fast_e_hit_k & ft_wr_perm);
    wire        fast_e_ramw_ok = |(fast_e_hit_k & ft_ramw_perm);
    wire        fast_e_vgaw_ok = |(fast_e_hit_k & ft_vgaw_perm);

    wire        fast_tlb_vga_w = e_needs_vipt_probe_in ? fast_e_vga_w   : (m_l0_hit_w && m_l0_vga_q);
    wire        fast_rd_ok     = e_needs_vipt_probe_in ? fast_e_rd_ok   : m_l0_rd_ok_w;
    wire        fast_ramr_ok   = e_needs_vipt_probe_in ? fast_e_ramr_ok : m_l0_ramr_ok_w;
    wire        fast_wr_ok     = e_needs_vipt_probe_in ? fast_e_wr_ok   : m_l0_wr_ok_w;
    wire        fast_ramw_ok   = e_needs_vipt_probe_in ? fast_e_ramw_ok : m_l0_ramw_ok_w;
    wire        fast_vgaw_ok   = e_needs_vipt_probe_in ? fast_e_vgaw_ok : m_l0_vgaw_ok_w;
    wire        fast_tlb_ok    = ex_vipt_need_w ? fast_wr_ok : fast_rd_ok;
    wire [19:0] sel_vpn_w      = e_needs_vipt_probe_in ? ex_vipt_tlb_vpn_in : m_vipt_tlb_vpn_in;
    wire [19:0] fast_pfn_sel   = e_needs_vipt_probe_in ? fast_e_pfn_w       : m_l0_pfn_q;

    wire        ex_tlb_ok   = !cr0_pg ? 1'b1 : fast_tlb_ok;
    wire [31:0] ex_phys_raw = {!cr0_pg ? sel_vpn_w : fast_pfn_sel, ex_vipt_lin[11:0]};
    wire        ex_is_vga   = !cr0_pg ? z486_pkg::is_device_page(ex_vipt_lin_a20[31:12]) : fast_tlb_vga_w;
    wire        ex_load_vga = ex_is_vga;

    // Stage-E legacy/REP resolve (e_res_valid_in) or Stage-M macro resolve (m_res_valid_in):
    // When !e_res_valid_in && m_res_valid_in, z486 guarantees e_needs_vipt_probe_r == 0 (100% Stage-M!),
    // so res_phys_hi_w is ONE 3-input LUT directly from registered M10K m_l0_pfn_q (-3.3ns & -450 ALMs!).
    wire e_pre_rd_miss_launch  = !auth_done && !e_pre_st_req && e_pre_rd_miss_req && !dr7_any_data_r && e_pre_rd_tlb_ok;
    wire fast_rd_miss_launch   = e_pre_rd_miss_launch;
    wire m_ramr_ok_w           = !cr0_pg ? !z486_pkg::is_device_page(ex_vipt_lin_a20[31:12]) : m_l0_ramr_ok_w;
    wire m_res_go_w            = !dr7_any_data_r && !e_res_valid_in && m_res_valid_in && m_ramr_ok_w;
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (reset_n && !e_res_valid_in && m_res_valid_in && e_needs_vipt_probe_in)
            $fatal(1, "z486_mmu_arb: m_res_valid_in=1 while e_needs_vipt_probe_in=1!");
    end
    // synthesis translate_on
    // Use pure-FF e_res_valid_raw_in (e_res_valid_r) for address mux (severs smc_squash_r -> mem_val_r -1.096ns!)
    (* keep *) wire [19:0] res_direct_pfn_w = e_res_valid_raw_in ? e_res_phys_in[31:12] : m_vipt_tlb_vpn_in;
    (* keep *) wire        res_use_ft_w     = !e_res_valid_raw_in && cr0_pg;

    wire [19:0] res_phys_hi_w = res_use_ft_w ? m_l0_pfn_q : res_direct_pfn_w;
    assign dcache_vipt_resolve_valid         = (!dr7_any_data_r && e_res_valid_in) || m_res_go_w;
    assign dcache_vipt_resolve_phys_addr_raw = {
        res_phys_hi_w,
        e_res_valid_raw_in ? e_res_phys_in[11:0] : ex_vipt_lin[11:0]
    };
    assign dcache_vipt_resolve_be            = e_res_valid_in ? e_res_be_in   : m_res_be_in;

    assign vipt_rd_tlb_ok_out = !cr0_pg || fast_rd_ok;
    assign vipt_ram_rd_ok_out = !cr0_pg ? !z486_pkg::is_device_page(ex_vipt_lin_a20[31:12]) : fast_ramr_ok;
    assign vipt_wr_tlb_ok_out = !cr0_pg || fast_wr_ok;
    assign vipt_ram_wr_ok_out = !cr0_pg ? !z486_pkg::is_device_page(ex_vipt_lin_a20[31:12]) : fast_ramw_ok;
    assign vipt_vga_wr_ok_out = !cr0_pg ?  z486_pkg::is_device_page(ex_vipt_lin_a20[31:12]) : fast_vgaw_ok;
    assign vipt_phys_out      = ex_phys_raw;
    assign vipt_is_vga_out    = ex_is_vga;
    assign vipt_single_dw_out = ex_vipt_single_dw;

    logic [3:0] e_pre_store_be;
    always_comb begin
        case (e_pre_bytes)
            4'd1:    e_pre_store_be = 4'h1 << e_pre_lin[1:0];
            4'd2:    e_pre_store_be = 4'h3 << e_pre_lin[1:0];
            default: e_pre_store_be = 4'hF;
        endcase
    end

    // Pre-registered 1-bit FFs mmu_dcache_busy_r & dcache_chunk_pr_prio_r
    // (severs mstate & akind_r from e_pre_st_hit AND from dcache_req_preread_priority -> L1D M10Ks!)
    reg mmu_dcache_busy_r;
    reg dcache_chunk_pr_prio_r;
    function automatic logic mstate_is_dcache_busy_fn(input mstate_t st);
        mstate_is_dcache_busy_fn = (st == MS_WALK_P0) || (st == MS_WALK_P1) || (st == MS_IC_WALK) ||
                                   (st == MS_CHUNK_REQ) || (st == MS_CHUNK_WAIT) || (st == MS_DBG_CHK) ||
                                   (st == MS_INTA_1) || (st == MS_INTA_2);
    endfunction
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (reset_n && (mmu_dcache_busy_r !== mstate_is_dcache_busy_fn(mstate)))
            $fatal(1, "mmu_dcache_busy_r mismatch: r=%b mstate=%0d", mmu_dcache_busy_r, mstate);
        if (reset_n && (dcache_chunk_pr_prio_r !== ((mstate == MS_CHUNK_REQ) && !chunk_is_io)))
            $fatal(1, "dcache_chunk_pr_prio_r mismatch: r=%b mstate=%0d akind=%0d", dcache_chunk_pr_prio_r, mstate, akind_r);
    end
    // synthesis translate_on

    // Pure-FF Stage-W fast store drain into L1D (DR7 & TLB/VGA already checked on Stage-E enqueue!)
    wire e_pre_st_ready_c           = !mmu_dcache_busy_r && dcache_wr_ready;
    assign e_pre_st_hit             = !dr7_any_data_r && !mmu_dcache_busy_r &&
                                      (e_pre_st_tlb_ok || e_pre_st_vga_ok) && dcache_wr_ready;
    assign mmu_dcache_busy_out      = mmu_dcache_busy_r;
    assign dr7_any_data_out         = dr7_any_data_r;
    assign vipt_probe_w_ok_out      = !dr7_any_data_r && !ex_vipt_seg_fault && ex_vipt_single_dw && vipt_wr_tlb_ok_out;
    assign fast_store_valid         = e_pre_st_req && e_pre_st_ready_c;
    assign fast_store_phys_addr_raw = e_pre_st_phys;
    assign fast_store_be            = e_pre_st_be;
    // Flat 1-LUT 4:1 byte mux off pure-FF Stage-W ws_data_r / ws_phys_r[1:0] (kills ex_dec_r.sa_sel -> l1_cache|w_data_r!)
    always_comb begin
        case (e_pre_st_phys[1:0])
            2'd0:    fast_store_wdata = e_pre_wdata;
            2'd1:    fast_store_wdata = {e_pre_wdata[23:0], 8'd0};
            2'd2:    fast_store_wdata = {e_pre_wdata[15:0], 16'd0};
            default: fast_store_wdata = {e_pre_wdata[7:0],  24'd0};
        endcase
    end

    assign ex_vipt_hit          = dcache_vipt_resolve_hit;
    assign ex_vipt_split_lo_hit = 1'b0;
    assign ex_vipt_rdata        = dcache_vipt_resolve_data;

    // -------------------------------------------------------------------------
    // Authoritative Demand & Prefetch Arbitrator State Machine
    // -------------------------------------------------------------------------
    z486_auth_kind_t akind_r;
    logic             asup_r, aseg_lin_r;
    logic [2:0]       aseg_r;
    logic [31:0]      alin_r;
    logic [3:0]       abytes_r, aidx_r, achunk_r;
    logic [63:0]      awdata_r, ardata_r;
    logic             asplit_r;
    logic [19:0]      p0_pfn_r, p1_pfn_r, ic_pfn_r;
    logic             p0_vga_r, p1_vga_r;
    logic             req_accepted_r;
    logic             walk_req_acc_r;
    logic             pf_ic_done_r, pf_ic_pfault_r;
    logic [2:0]       pf_ic_pfcode_r;
    logic [27:0]      alin_hi_p1_r;
    assign auth_rdata64 = ardata_r;

    // Single-DR/cycle Data Watchpoint Matcher (evaluated in MS_DBG_CHK when dr7_any_data_r==1)
    wire [31:0] dbg_cur_dr   = (dbg_idx_r == 2'd0) ? dr0 :
                               (dbg_idx_r == 2'd1) ? dr1 :
                               (dbg_idx_r == 2'd2) ? dr2 : dr3;
    wire [1:0]  dbg_cur_rw   = (dbg_idx_r == 2'd0) ? dr7[17:16] :
                               (dbg_idx_r == 2'd1) ? dr7[21:20] :
                               (dbg_idx_r == 2'd2) ? dr7[25:24] : dr7[29:28];
    wire [1:0]  dbg_cur_dlen = (dbg_idx_r == 2'd0) ? dr7[19:18] :
                               (dbg_idx_r == 2'd1) ? dr7[23:22] :
                               (dbg_idx_r == 2'd2) ? dr7[27:26] : dr7[31:30];
    wire [4:0]  dbg_acc_lo5  = {1'b0, alin_r[3:0]};
    wire [4:0]  dbg_acc_hi5  = {1'b0, alin_r[3:0]} + {1'b0, (abytes_r == 4'd0) ? 4'd0 : (abytes_r - 4'd1)};
    wire [1:0]  dbg_lo2      = (dbg_cur_dlen == 2'd0) ? dbg_cur_dr[1:0] :
                               (dbg_cur_dlen == 2'd1) ? {dbg_cur_dr[1], 1'b0} : 2'b00;
    wire [1:0]  dbg_sz_m1    = (dbg_cur_dlen == 2'd0) ? 2'd0 :
                               (dbg_cur_dlen == 2'd1) ? 2'd1 : 2'd3;
    wire [3:0]  dbg_wp_lo4   = {dbg_cur_dr[3:2], dbg_lo2};
    wire [3:0]  dbg_wp_hi4   = {dbg_cur_dr[3:2], dbg_lo2 | dbg_sz_m1};
    // Pre-registered alin_hi_p1_r removes 28-bit carry chain from MS_DBG_CHK (-2.5ns off S4 #2!)
    (* keep *) wire dbg_hi_eq0 = (dbg_cur_dr[31:4] == alin_r[31:4]);
    (* keep *) wire dbg_hi_eq1 = (alin_r[31:4] != 28'hFFF_FFFF) && dbg_acc_hi5[4] &&
                                 (dbg_cur_dr[31:4] == alin_hi_p1_r);
    wire        dbg_rw_ok    = (dbg_cur_rw == 2'd3) || ((dbg_cur_rw == 2'd1) && (akind_r == AUTH_WR));
    wire        dbg_cur_hit  = (dr7 != 32'd0) && dbg_rw_ok &&
                               ((dbg_hi_eq0 && (dbg_acc_lo5 <= {1'b0, dbg_wp_hi4}) && (dbg_acc_hi5 >= {1'b0, dbg_wp_lo4})) ||
                                (dbg_hi_eq1 && (dbg_acc_hi5[3:0] >= dbg_wp_lo4)));
    assign dbg_data_match_out    = dbg_match_r;
    assign dbg_data_trap_hit_out = dbg_trap_r;

    assign walk_biu_pending = (pw_mem_rd || pw_mem_wr);
    assign auth_lin_out     = alin_r;

    wire auth_is_wr  = (akind_r == AUTH_WR) || (akind_r == AUTH_PROBE_W);
    wire auth_user_m = !asup_r && (cpl == 2'd3);

    // 1-Cycle ITLB Lookup & Direct L1 I-Cache Fast Path (2-LUT 18b + 1-LUT 2b+perm cuts icache req_line_r -0.5ns!)
    (* keep *) wire itlb_h0_lo    = (itlb_vpn[0][17:0] == pf_ic_lin[29:12]);
    (* keep *) wire itlb_h1_lo    = (itlb_vpn[1][17:0] == pf_ic_lin[29:12]);
    wire        itlb_h0_hi        = itlb_v[0] && (itlb_vpn[0][19:18] == pf_ic_lin[31:30]);
    wire        itlb_h1_hi        = itlb_v[1] && (itlb_vpn[1][19:18] == pf_ic_lin[31:30]);
    wire        itlb_h0           = itlb_h0_lo && itlb_h0_hi;
    wire        itlb_h1           = itlb_h1_lo && itlb_h1_hi;
    wire        itlb_u_ok0        = itlb_h0_hi && (!(cpl == 2'd3) || itlb_u[0]);
    wire        itlb_u_ok1        = itlb_h1_hi && (!(cpl == 2'd3) || itlb_u[1]);
    wire [19:0] itlb_hit_pfn      = itlb_h0 ? itlb_pfn[0] : itlb_pfn[1];
    wire        ic_fast_hit       = !cr0_pg || (itlb_h0_lo && itlb_u_ok0) || (itlb_h1_lo && itlb_u_ok1);
    wire [31:0] ic_fast_phys      = !cr0_pg ? pf_ic_lin : {itlb_hit_pfn, pf_ic_lin[11:0]};
    wire        ic_fast_can_issue = pf_ic_req && ic_fast_hit && !ic_fast_busy &&
                                    (mstate != MS_IC_REQ) && (mstate != MS_IC_WAIT);
    wire        ic_fast_done      = ic_fast_busy && icache_req_complete;
    wire        ic_slow_done      = ((mstate == MS_IC_WAIT) || ((mstate == MS_IC_REQ) && icache_req_accepted)) &&
                                    icache_req_complete;

    assign pf_ic_accepted = ic_fast_can_issue ? icache_req_accepted
                                              : (!ic_fast_hit && !ic_fast_busy &&
                                                 (mstate == MS_IDLE) && !(auth_req && !auth_done) &&
                                                 !fast_rd_miss_launch && pf_ic_req);
    // l1_icache serves pf_ic exclusively with registered resp_valid_r -> severs mstate decode from prefetch|q_data!
    assign pf_ic_done     = icache_req_complete || pf_ic_done_r;
    assign pf_ic_pfault   = icache_req_complete ? 1'b0 : pf_ic_pfault_r;
    // synthesis translate_off
    always_ff @(posedge clk) begin
        if (reset_n && (icache_req_complete !== (ic_fast_done || ic_slow_done)))
            $fatal(1, "z486_mmu_arb: icache_req_complete=%b != fast(%b)||slow(%b) mstate=%0d",
                   icache_req_complete, ic_fast_done, ic_slow_done, mstate);
    end
    // synthesis translate_on
    assign pf_ic_pfcode   = pf_ic_pfcode_r;
    assign pf_ic_line     = icache_rdata;

    // Pure registered TLB lookup address (maxfan=32 breaks fo=284 -> u_tlb -> auth_fault_err -2.20ns!)
    (* maxfan = 32 *) logic [31:0] tlb_lin_addr_r;
    assign tlb_lin_addr = tlb_lin_addr_r;
    assign auth_cr2_val = tlb_lin_addr_r;
    wire tlb_p1_adv_w = ((mstate == MS_CHK_P0) && !auth_seg_fault && cr0_pg && tlb_hit && auth_p0_perm_ok && !(auth_is_wr && !tlb_dirty) && asplit_r) ||
                        ((mstate == MS_WALK_P0) && pw_done && !pw_fault && asplit_r);
    wire tlb_load_auth_w = (mstate == MS_IDLE) && !e_pre_st_req && auth_req && !auth_done &&
                           (auth_kind != AUTH_IO_RD) && (auth_kind != AUTH_IO_WR) && (auth_kind != AUTH_INTA);
    wire tlb_load_ic_w   = (mstate == MS_IDLE) && !(!e_pre_st_req && auth_req && !auth_done);
    assign tlb_next_vpn = tlb_load_auth_w ? auth_lin_in[31:12] :
                          tlb_load_ic_w   ? pf_ic_lin[31:12]   :
                          tlb_p1_adv_w    ? (alin_r[31:12] + 20'd1) :
                                            tlb_lin_addr_r[31:12];
    wire auth_p0_perm_ok = (!auth_user_m || tlb_user) &&
                           (!auth_is_wr || (!(auth_user_m || cr0_wp) || tlb_writable));
    assign vipt_refill_valid = (mstate == MS_CHK_P0) && !auth_seg_fault && cr0_pg &&
                               tlb_hit && auth_p0_perm_ok && !(auth_is_wr && !tlb_dirty);

    wire chunk_is_io = (akind_r == AUTH_IO_RD) || (akind_r == AUTH_IO_WR);
    wire chunk_is_wr = (akind_r == AUTH_WR)    || (akind_r == AUTH_IO_WR);

    // Pure registered chunk linear address & remaining byte count (deletes 32b alin_r+aidx_r, 20b page cmp, & abytes_r-aidx_r before l1_cache -> -2.5ns!)
    logic [31:0] acur_lin_r;
    logic  [3:0] arem_b_r;
    logic        acur_p1_r;

    // Current chunk physical address, byte enables & single shared 64-bit read-merge shifter
    logic [31:0] cur_chunk_lin, cur_chunk_phys;
    logic        cur_chunk_vga;
    logic [2:0]  cur_chunk_len;
    logic [3:0]  cur_chunk_be;
    logic [31:0] cur_chunk_wdata;
    logic [63:0] chunk_rd_merged;

    always_comb begin
        logic [2:0]  max_in_dw, rem_b, rd_len;
        logic [31:0] sh_rd;
        logic [63:0] m64;
        cur_chunk_lin = acur_lin_r;
        if (!acur_p1_r) begin
            cur_chunk_phys = {p0_pfn_r, cur_chunk_lin[11:0]};
            cur_chunk_vga  = p0_vga_r;
        end else begin
            cur_chunk_phys = {p1_pfn_r, cur_chunk_lin[11:0]};
            cur_chunk_vga  = p1_vga_r;
        end

        max_in_dw = 3'd4 - {1'b0, cur_chunk_lin[1:0]};
        rem_b     = (arem_b_r > 4'd4) ? 3'd4 : arem_b_r[2:0];
        cur_chunk_len = (rem_b < max_in_dw) ? rem_b : max_in_dw;
        case (cur_chunk_len)
            3'd1:    cur_chunk_be = 4'h1 << cur_chunk_lin[1:0];
            3'd2:    cur_chunk_be = 4'h3 << cur_chunk_lin[1:0];
            3'd3:    cur_chunk_be = 4'h7 << cur_chunk_lin[1:0];
            default: cur_chunk_be = 4'hF;
        endcase
        begin
            logic [63:0] awdata_sh_c;
            awdata_sh_c     = awdata_r >> {aidx_r[2:0], 3'b000};
            cur_chunk_wdata = awdata_sh_c[31:0] << {cur_chunk_lin[1:0], 3'b000};
        end

        rd_len = (mstate == MS_CHUNK_WAIT) ? achunk_r[2:0] : cur_chunk_len;
        sh_rd  = dcache_rdata >> {cur_chunk_lin[1:0], 3'b000};
        m64    = (rd_len == 3'd1) ? 64'hFF :
                 (rd_len == 3'd2) ? 64'hFFFF :
                 (rd_len == 3'd3) ? 64'hFFFFFF : 64'hFFFF_FFFF;
        chunk_rd_merged = ardata_r | (({32'd0, sh_rd} & m64) << {aidx_r[2:0], 3'b000});
    end

    // Drive `dcache_req_*`, `icache_req_*`, and `pw_mem_ready`
    wire [31:0] pw_addr_a20 = a20_enable_r ? pw_mem_addr : (pw_mem_addr & ~32'h0010_0000);

    always_comb begin
        dcache_req_valid            = 1'b0;
        dcache_req_phys_addr_raw    = 32'd0;
        dcache_req_preread_offset   = 12'd0;
        dcache_req_preread_priority = ((pw_mem_rd || pw_mem_wr) && !walk_req_acc_r) || dcache_chunk_pr_prio_r;
        dcache_req_write            = 1'b0;
        dcache_req_be               = 4'hF;
        dcache_req_wdata            = 32'd0;
        dcache_req_is_io            = 1'b0;
        dcache_req_is_inta          = 1'b0;
        dcache_req_is_vga_mem       = 1'b0;
        icache_req_valid            = ic_fast_can_issue || (mstate == MS_IC_REQ);
        // Pure-FF select (severs 20-bit ITLB hit ic_fast_can_issue from all 32 L1I data M10K portbaddr!)
        icache_req_phys_addr_raw    = (mstate == MS_IC_REQ) ? {ic_pfn_r, tlb_lin_addr_r[11:0]} : ic_fast_phys;
        pw_mem_ready                = 1'b0;

        if (pw_mem_rd || pw_mem_wr) begin
            dcache_req_valid            = !walk_req_acc_r;
            dcache_req_phys_addr_raw    = pw_mem_addr;
            dcache_req_preread_offset   = pw_mem_addr[11:0];
            dcache_req_write            = pw_mem_wr;
            dcache_req_be               = 4'hF;
            dcache_req_wdata            = pw_mem_wdata;
            dcache_req_is_vga_mem       = 1'b0;
            pw_mem_ready                = pw_mem_wr ? dcache_req_complete : dcache_read_complete;
        end else begin
            case (mstate)
                MS_CHUNK_REQ: begin
                    dcache_req_valid            = 1'b1;
                    dcache_req_phys_addr_raw    = chunk_is_io ? {16'd0, cur_chunk_lin[15:0]} : cur_chunk_phys;
                    dcache_req_preread_offset   = cur_chunk_phys[11:0];
                    dcache_req_write            = chunk_is_wr;
                    dcache_req_be               = cur_chunk_be;
                    dcache_req_wdata            = cur_chunk_wdata;
                    dcache_req_is_io            = chunk_is_io;
                    dcache_req_is_vga_mem       = !chunk_is_io && cur_chunk_vga;
                end
                MS_INTA_1: begin
                    dcache_req_valid         = !req_accepted_r;
                    dcache_req_phys_addr_raw = 32'h0000_0004;
                    dcache_req_be            = 4'h1;
                    dcache_req_is_inta       = 1'b1;
                end
                MS_INTA_2: begin
                    dcache_req_valid         = !req_accepted_r;
                    dcache_req_phys_addr_raw = 32'h0000_0000;
                    dcache_req_be            = 4'h1;
                    dcache_req_is_inta       = 1'b1;
                end
                default: ;
            endcase
        end
    end
    assign dcache_direct_wdata = dcache_req_wdata;

    task automatic set_mstate_t(input mstate_t nxt);
        begin
            mstate                 <= nxt;
            mmu_dcache_busy_r      <= mstate_is_dcache_busy_fn(nxt);
            dcache_chunk_pr_prio_r <= (nxt == MS_CHUNK_REQ);
        end
    endtask

    // Shared combinational refill / ITLB / auth segment decode for reset-free data FFs (~690 FFs -> ~-200 ALMs!)
    wire ft_tlb_active_c = !(tlb_flush_all || tlb_invlpg_valid || !cr0_pg);
    wire ft_cap_p0_c     = (mstate == MS_CHK_P0) && !auth_seg_fault && tlb_hit && auth_p0_perm_ok && !(auth_is_wr && !tlb_dirty);
    wire ft_cap_wk_c     = (mstate == MS_WALK_P0) && pw_done && !pw_fault;
    wire ft_cap_en_c     = ft_tlb_active_c && (ft_cap_p0_c || ft_cap_wk_c);
    logic [FAST_TLB_N-1:0] ft_match_c;
    logic                  ft_victim_c, ft_upd_idx_c;
    always_comb begin
        for (int k = 0; k < FAST_TLB_N; k++)
            ft_match_c[k] = fast_tlb_v[k] && (fast_tlb_vpn[k] == ft_refill_vpn_r);
        ft_victim_c  = !fast_tlb_v[0] ? 1'b0 : !fast_tlb_v[1] ? 1'b1 : fast_tlb_lru;
        ft_upd_idx_c = ft_match_c[0] ? 1'b0 : ft_match_c[1] ? 1'b1 : ft_victim_c;
    end
    wire        m_l0_we_w    = !m_l0_init_done || (ft_tlb_active_c && ft_refill_pend_r);
    wire  [7:0] m_l0_waddr_w = !m_l0_init_done ? m_l0_init_idx : ft_refill_vpn_r[7:0];
    wire [39:0] m_l0_wdata_w = !m_l0_init_done ? 40'd0 :
                               {m_l0_epoch_r, ft_refill_vpn_r[19:8], ft_refill_pfn_r,
                                ft_refill_u_r, ft_refill_w_r, ft_refill_d_r, ft_refill_vga_r};
    always_ff @(posedge clk) begin
        if (m_l0_we_w) begin
            m_l0_tlb[m_l0_waddr_w] <= m_l0_wdata_w;
        end
        m_l0_q <= m_l0_tlb[m_l0_raddr_in];
    end
    wire it_upd_en_c  = ft_tlb_active_c &&
                        (((mstate == MS_IC_CHK) && tlb_hit && !((cpl == 2'd3) && !tlb_user)) ||
                         ((mstate == MS_IC_WALK) && pw_done && !pw_fault)) &&
                        !(itlb_v[0] && (itlb_vpn[0] == tlb_lin_addr_r[31:12])) &&
                        !(itlb_v[1] && (itlb_vpn[1] == tlb_lin_addr_r[31:12]));

    // Reset-free guarded data payload FFs (~590 FFs: fast_tlb/itlb arrays, ft_refill payload, auth_seg_*_r/awdata_r, ic_pfn_r)
    always_ff @(posedge clk) begin
        if (ft_cap_en_c) begin
            logic [19:0] walk_pfn_a20_c;
            walk_pfn_a20_c  = a20_enable_r ? pw_pfn : (pw_pfn & ~20'h00100);
            ft_refill_vpn_r <= alin_r[31:12];
            ft_refill_pfn_r <= ft_cap_p0_c ? tlb_phys_addr[31:12] : pw_pfn;
            ft_refill_u_r   <= ft_cap_p0_c ? tlb_user             : pw_user;
            ft_refill_w_r   <= ft_cap_p0_c ? tlb_writable         : pw_writable;
            ft_refill_d_r   <= ft_cap_p0_c ? tlb_dirty            : pw_dirty;
            ft_refill_vga_r <= ft_cap_p0_c ? tlb_is_vga_mem       : z486_pkg::is_device_page(walk_pfn_a20_c);
        end
        if (ft_tlb_active_c && ft_refill_pend_r) begin
            if (|ft_match_c) begin
                for (int k = 0; k < FAST_TLB_N; k++) begin
                    if (ft_match_c[k]) begin
                        fast_tlb_pfn[k] <= ft_refill_pfn_r;
                        fast_tlb_u[k]   <= ft_refill_u_r;
                        fast_tlb_w[k]   <= ft_refill_w_r;
                        fast_tlb_d[k]   <= ft_refill_d_r;
                        fast_tlb_vga[k] <= ft_refill_vga_r;
                    end
                end
            end else begin
                fast_tlb_vpn[ft_victim_c] <= ft_refill_vpn_r;
                fast_tlb_pfn[ft_victim_c] <= ft_refill_pfn_r;
                fast_tlb_u[ft_victim_c]   <= ft_refill_u_r;
                fast_tlb_w[ft_victim_c]   <= ft_refill_w_r;
                fast_tlb_d[ft_victim_c]   <= ft_refill_d_r;
                fast_tlb_vga[ft_victim_c] <= ft_refill_vga_r;
            end
            ft_refill_idx_r <= ft_upd_idx_c;
        end
        if (it_upd_en_c) begin
            itlb_vpn[itlb_repl] <= tlb_lin_addr_r[31:12];
            itlb_pfn[itlb_repl] <= (mstate == MS_IC_CHK) ? tlb_phys_addr[31:12] : pw_pfn;
            itlb_u[itlb_repl]   <= (mstate == MS_IC_CHK) ? tlb_user             : pw_user;
        end
        if ((mstate == MS_IDLE) && auth_req && !auth_done) begin
            // synthesis translate_off
            if (e_needs_vipt_probe_in)
                $fatal(1, "z486_mmu_arb: e_needs_vipt_probe_in=1 during MS_IDLE auth_req!");
            // synthesis translate_on
            aoff_r         <= auth_off;
            aseg_sel_hi_r  <= aseg_v_c.sel[15:2];
            aseg_flags_r   <= aseg_v_c.flags;
            aseg_lim_eff_r <= aseg_lim_eff_w;
            awdata_r       <= auth_wdata64;
        end
        if (mstate == MS_SEG_CHK) begin
            auth_seg_fault_r <= auth_seg_fault_w;
            auth_seg_vec_r   <= auth_seg_vec_w;
            auth_seg_herr_r  <= auth_seg_herr_w;
            auth_seg_err_r   <= auth_seg_err_w;
        end
        if ((mstate == MS_IC_CHK) && tlb_hit && !((cpl == 2'd3) && !tlb_user)) begin
            ic_pfn_r <= tlb_phys_addr[31:12];
        end else if ((mstate == MS_IC_WALK) && pw_done && !pw_fault) begin
            ic_pfn_r <= pw_pfn;
        end
        if ((mstate == MS_CHUNK_REQ) || (mstate == MS_CHUNK_WAIT)) begin
            alin_hi_p1_r <= alin_r[31:4] + 28'd1;
        end
        // Reset-free guarded fault / page-walk / PFN payload FFs (~78 FFs, all guarded by mstate/auth_fault/pf_ic_pfault_r/pw_walk_req!)
        if (mstate == MS_CHK_P0) begin
            auth_fault_vec     <= auth_seg_fault ? auth_seg_vec  : 8'd14;
            auth_fault_has_err <= auth_seg_fault ? auth_seg_herr : 1'b1;
            auth_fault_err     <= auth_seg_fault ? auth_seg_err  : {13'd0, auth_user_m, auth_is_wr, 1'b1};
            if (!auth_seg_fault && !cr0_pg) begin
                logic [19:0] p1_vpn_c, la0_vpn_c, la1_vpn_c;
                p1_vpn_c  = alin_r[31:12] + 20'd1;
                la0_vpn_c = a20_enable_r ? alin_r[31:12] : (alin_r[31:12] & ~20'h00100);
                la1_vpn_c = a20_enable_r ? p1_vpn_c      : (p1_vpn_c      & ~20'h00100);
                p0_pfn_r <= alin_r[31:12];
                p1_pfn_r <= p1_vpn_c;
                p0_vga_r <= z486_pkg::is_device_page(la0_vpn_c);
                p1_vga_r <= z486_pkg::is_device_page(la1_vpn_c);
            end else if (!auth_seg_fault && cr0_pg && tlb_hit && auth_p0_perm_ok) begin
                if (auth_is_wr && !tlb_dirty) begin
                    pw_is_write <= 1'b1;
                    pw_cpl      <= asup_r ? 2'd0 : cpl;
                end else begin
                    p0_pfn_r <= tlb_phys_addr[31:12];
                    p0_vga_r <= tlb_is_vga_mem;
                end
            end else if (!auth_seg_fault && cr0_pg && !tlb_hit) begin
                pw_is_write <= auth_is_wr;
                pw_cpl      <= asup_r ? 2'd0 : cpl;
            end
        end else if ((mstate == MS_WALK_P0) && pw_done) begin
            if (pw_fault) begin
                auth_fault_vec     <= 8'd14;
                auth_fault_has_err <= 1'b1;
                auth_fault_err     <= {13'd0, pw_fault_code};
            end else begin
                logic [19:0] pfn_a20_c;
                pfn_a20_c = a20_enable_r ? pw_pfn : (pw_pfn & ~20'h00100);
                p0_pfn_r <= pw_pfn;
                p0_vga_r <= z486_pkg::is_device_page(pfn_a20_c);
            end
        end else if (mstate == MS_CHK_P1) begin
            auth_fault_vec     <= 8'd14;
            auth_fault_has_err <= 1'b1;
            auth_fault_err     <= {13'd0, auth_user_m, auth_is_wr, 1'b1};
            if (tlb_hit && auth_p0_perm_ok) begin
                if (auth_is_wr && !tlb_dirty) begin
                    pw_is_write <= 1'b1;
                    pw_cpl      <= asup_r ? 2'd0 : cpl;
                end else begin
                    p1_pfn_r <= tlb_phys_addr[31:12];
                    p1_vga_r <= tlb_is_vga_mem;
                end
            end else if (!tlb_hit) begin
                pw_is_write <= auth_is_wr;
                pw_cpl      <= asup_r ? 2'd0 : cpl;
            end
        end else if ((mstate == MS_WALK_P1) && pw_done) begin
            if (pw_fault) begin
                auth_fault_vec     <= 8'd14;
                auth_fault_has_err <= 1'b1;
                auth_fault_err     <= {13'd0, pw_fault_code};
            end else begin
                logic [19:0] pfn_a20_p1_c;
                pfn_a20_p1_c = a20_enable_r ? pw_pfn : (pw_pfn & ~20'h00100);
                p1_pfn_r <= pw_pfn;
                p1_vga_r <= z486_pkg::is_device_page(pfn_a20_p1_c);
            end
        end else if ((mstate == MS_IDLE) && !e_pre_st_req && !(auth_req && !auth_done) && fast_rd_miss_launch) begin
            p0_pfn_r <= e_pre_phys[31:12];
            p0_vga_r <= e_pre_is_vga;
        end else if (mstate == MS_IC_CHK) begin
            if (tlb_hit && (cpl == 2'd3) && !tlb_user) begin
                pf_ic_pfcode_r <= {1'b1, 1'b0, 1'b1};
            end else if (!tlb_hit) begin
                pw_is_write <= 1'b0;
                pw_cpl      <= cpl;
            end
        end else if ((mstate == MS_IC_WALK) && pw_done && pw_fault) begin
            pf_ic_pfcode_r <= pw_fault_code;
        end
    end

    // Reset-free ardata_r[63:0]: updated strictly on dcache_read_complete (never gated by dcache_req_accepted ->
    // 100% severs sd_avm_address -> main_memory|cpu_ready from all 64 FFs of ardata_r!).
    always_ff @(posedge clk) begin
        if ((mstate == MS_IDLE) && !e_pre_st_req && ((auth_req && !auth_done) || (!(auth_req && !auth_done) && fast_rd_miss_launch))) begin
            ardata_r <= 64'd0;
        end else if ((((mstate == MS_CHUNK_REQ) && !chunk_is_wr) || (mstate == MS_CHUNK_WAIT)) && dcache_read_complete) begin
            ardata_r <= chunk_rd_merged;
        end else if ((mstate == MS_INTA_2) && dcache_read_complete) begin
            ardata_r <= {56'd0, dcache_rdata[7:0]};
        end

        // Reset-free guarded MMU payload FFs (~120 FFs -> ~-60 ALMs!)
        if (mstate == MS_CHUNK_REQ) begin
            achunk_r <= {1'b0, cur_chunk_len};
        end
        if (mstate == MS_IDLE) begin
            if (!e_pre_st_req && auth_req && !auth_done) begin
                akind_r    <= auth_kind;
                asup_r     <= auth_supervisor;
                aseg_lin_r <= auth_seg_linear;
                aseg_r     <= auth_seg;
                abytes_r   <= auth_bytes;
                arem_b_r   <= auth_bytes;
                acur_p1_r  <= 1'b0;
                if (auth_kind == AUTH_IO_RD || auth_kind == AUTH_IO_WR) begin
                    alin_r     <= {16'd0, auth_off[15:0]};
                    acur_lin_r <= {16'd0, auth_off[15:0]};
                end else if (auth_kind != AUTH_INTA) begin
                    alin_r         <= auth_lin_in;
                    acur_lin_r     <= auth_lin_in;
                    tlb_lin_addr_r <= auth_lin_in;
                    asplit_r       <= ({1'b0, auth_lin_in[11:0]} + {9'd0, auth_bytes}) > 13'h1000;
                end
            end else begin
                tlb_lin_addr_r <= pf_ic_lin;
                if (fast_rd_miss_launch) begin
                    akind_r    <= AUTH_RD;
                    aseg_lin_r <= 1'b1;
                    abytes_r   <= e_pre_bytes;
                    arem_b_r   <= e_pre_bytes;
                    alin_r     <= e_pre_lin;
                    acur_lin_r <= e_pre_lin;
                    acur_p1_r  <= 1'b0;
                    asplit_r   <= 1'b0;
                end
            end
        end else begin
            if (((mstate == MS_CHK_P0) && !auth_seg_fault && cr0_pg && tlb_hit && auth_p0_perm_ok && !(auth_is_wr && !tlb_dirty) && asplit_r) ||
                ((mstate == MS_WALK_P0) && pw_done && !pw_fault && asplit_r)) begin
                tlb_lin_addr_r <= {alin_r[31:12] + 20'd1, 12'h000};
            end
            begin
                // Pure-FF mstate-selected step severs dcache_read_complete/cpu_ready from Add15/acur_lin_r (-1.5ns & -25 ALMs!)
                logic  [3:0] chunk_step4_c;
                logic [31:0] acur_nxt32_c;
                logic        chunk_adv_c;
                chunk_step4_c = (mstate == MS_CHUNK_REQ) ? {1'b0, cur_chunk_len} : achunk_r;
                acur_nxt32_c  = acur_lin_r + {28'd0, chunk_step4_c};
                chunk_adv_c   = ((mstate == MS_CHUNK_REQ) && dcache_req_accepted && (chunk_is_wr || dcache_read_complete) &&
                                 ((aidx_r + chunk_step4_c) < abytes_r)) ||
                                ((mstate == MS_CHUNK_WAIT) && dcache_read_complete &&
                                 ((aidx_r + chunk_step4_c) < abytes_r));
                if (chunk_adv_c) begin
                    acur_lin_r <= acur_nxt32_c;
                    arem_b_r   <= arem_b_r - chunk_step4_c;
                    acur_p1_r  <= (acur_nxt32_c[12] != alin_r[12]);
                end
            end
        end
    end

    always_ff @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            a20_enable_r       <= 1'b1;
            a20_en_vipt_r      <= 1'b1;
            set_mstate_t(MS_IDLE);
            auth_done          <= 1'b0;
            auth_fault         <= 1'b0;
            auth_cr2_we        <= 1'b0;
            pf_ic_done_r       <= 1'b0;
            pf_ic_pfault_r     <= 1'b0;
            pw_walk_req        <= 1'b0;
            walk_req_acc_r     <= 1'b0;
            req_accepted_r     <= 1'b0;
            dbg_match_r        <= 4'd0;
            dbg_trap_r         <= 1'b0;
            dr7_any_data_r     <= 1'b0;
            dbg_idx_r          <= 2'd0;
            aidx_r             <= 4'd0;
            m_l0_epoch_r       <= 4'd1;
            m_l0_dirty_r       <= 1'b0;
            m_l0_init_done     <= 1'b0;
            m_l0_init_idx      <= 8'd0;
            m_l0_rw_haz_q      <= 1'b0;
            fast_tlb_v         <= '0;
            fast_tlb_lru       <= 1'b0;
            ft_refill_pend_r   <= 1'b0;
            ft_refill_touch_r  <= 1'b0;
            ft_touch_pend_r    <= 1'b0;
            itlb_v             <= 2'b00;
            itlb_repl          <= 1'b0;
            ic_fast_busy       <= 1'b0;
        end else begin
            logic [3:0] aidx_next;
            aidx_next         = aidx_r;
            a20_enable_r      <= a20_enable;
            a20_en_vipt_r     <= a20_enable;
            auth_done         <= 1'b0;
            auth_fault        <= 1'b0;
            auth_cr2_we       <= 1'b0;
            pf_ic_done_r      <= 1'b0;
            pf_ic_pfault_r    <= 1'b0;
            pw_walk_req       <= 1'b0;

            if (ic_fast_busy) begin
                if (icache_req_complete) ic_fast_busy <= 1'b0;
            end else if (ic_fast_can_issue && icache_req_accepted) begin
                ic_fast_busy <= 1'b1;
            end

            if (!m_l0_init_done) begin
                m_l0_init_idx <= m_l0_init_idx + 8'd1;
                if (m_l0_init_idx == 8'hFF) m_l0_init_done <= 1'b1;
            end

            if (!ft_tlb_active_c) begin
                if (m_l0_init_done && m_l0_dirty_r) begin
                    if (m_l0_epoch_r == 4'hF) begin
                        m_l0_epoch_r   <= 4'd1;
                        m_l0_init_done <= 1'b0;
                        m_l0_init_idx  <= 8'd0;
                    end else begin
                        m_l0_epoch_r   <= m_l0_epoch_r + 4'd1;
                    end
                    m_l0_dirty_r <= 1'b0;
                end
                m_l0_rw_haz_q     <= 1'b0;
                fast_tlb_v        <= '0;
                fast_tlb_lru      <= 1'b0;
                ft_refill_pend_r  <= 1'b0;
                ft_refill_touch_r <= 1'b0;
                ft_touch_pend_r   <= 1'b0;
                itlb_v            <= 2'b00;
            end else begin
                logic ft_touch_idx;
                logic ft_touch_en;

                m_l0_rw_haz_q     <= m_l0_we_w && (m_l0_waddr_w == m_l0_raddr_in);
                if (m_l0_init_done && ft_refill_pend_r) begin
                    m_l0_dirty_r <= 1'b1;
                end

                ft_refill_pend_r  <= ft_cap_en_c;
                ft_refill_touch_r <= ft_refill_pend_r;
                ft_touch_pend_r   <= ex_vipt_active && cr0_pg && e_needs_vipt_probe_in && !ft_cap_en_c && !ft_refill_pend_r;
                if (ft_refill_pend_r && !(|ft_match_c)) begin
                    fast_tlb_v[ft_victim_c] <= 1'b1;
                end

                // 1-cycle pipelined 2-entry fast_tlb_lru touch
                ft_touch_en  = 1'b0;
                ft_touch_idx = ft_refill_idx_r;
                if (ft_refill_touch_r) begin
                    ft_touch_en  = 1'b1;
                    ft_touch_idx = ft_refill_idx_r;
                end else if (ft_touch_pend_r && (|ft_touch_h_r)) begin
                    ft_touch_en  = 1'b1;
                    ft_touch_idx = ft_touch_h_r[1];
                end
                if (ft_touch_en) begin
                    fast_tlb_lru <= ~ft_touch_idx;
                end

                if (it_upd_en_c) begin
                    itlb_v[itlb_repl] <= 1'b1;
                    itlb_repl         <= ~itlb_repl;
                end
            end

            dr7_any_data_r <= dr7[16] || dr7[20] || dr7[24] || dr7[28];

            // Clear hardware data watchpoint latches on new macro-insn (authoritative path sets them in MS_CHUNK_REQ/WAIT!)
            if (dbg_data_clear) begin
                dbg_match_r <= 4'd0;
                dbg_trap_r  <= 1'b0;
            end

            // Track page-walker single-request acceptance
            if (pw_mem_rd || pw_mem_wr) begin
                if (pw_mem_ready) walk_req_acc_r <= 1'b0;
                else if (dcache_req_accepted) walk_req_acc_r <= 1'b1;
            end else begin
                walk_req_acc_r <= 1'b0;
            end

            // Pure-state dbg_idx_r counter (severs ext_addr_r -> cpu_ready -> dcache_req_accepted from dbg_idx_r|ena!)
            if (mstate == MS_DBG_CHK) dbg_idx_r <= dbg_idx_r + 2'd1;
            else                      dbg_idx_r <= 2'd0;

            case (mstate)
                MS_IDLE: begin
                    aidx_next = 4'd0;
                    req_accepted_r <= 1'b0;
                    if (!e_pre_st_req && auth_req && !auth_done) begin
                        // synthesis translate_off
                        if (!auth_seg_linear && (auth_kind != AUTH_INTA) &&
                            (auth_kind != AUTH_IO_RD) && (auth_kind != AUTH_IO_WR) && (auth_seg >= 3'd6))
                            $fatal(1, "z486_mmu_arb: unexpected auth_seg=%0d!", auth_seg);
                        // synthesis translate_on
                        if (auth_kind == AUTH_INTA) begin
                            set_mstate_t(MS_INTA_1);
                        end else if (auth_kind == AUTH_IO_RD || auth_kind == AUTH_IO_WR) begin
                            set_mstate_t(MS_CHUNK_REQ);
                            dcache_chunk_pr_prio_r <= 1'b0;
                        end else begin
                            // synthesis translate_off
                            if (auth_lin_in !== (auth_seg_linear ? auth_off : (aseg_v_c.base + auth_off)))
                                $fatal(1, "z486_mmu_arb: auth_lin_in=%h != ref=%h", auth_lin_in,
                                       auth_seg_linear ? auth_off : (aseg_v_c.base + auth_off));
                            // synthesis translate_on
                            set_mstate_t(MS_SEG_CHK);
                        end
                    end else begin
                        if (fast_rd_miss_launch) begin
                            set_mstate_t(MS_CHUNK_REQ);
                        end else if (pf_ic_req && !ic_fast_hit && !ic_fast_busy) begin
                            set_mstate_t(MS_IC_CHK);
                        end
                    end
                end

                // --- Pure-FF Segment Limit & Access Check (splits segs[] mux from LessThan3 -> auth_seg_vec_r!) ---
                MS_SEG_CHK: begin
                    set_mstate_t(MS_CHK_P0);
                end

                // --- Page 0 Translation (dedicated auth segment check; zero VIPT stall!) ---
                MS_CHK_P0: begin
                    if (auth_seg_fault) begin
                        auth_done  <= 1'b1;
                        auth_fault <= 1'b1;
                        set_mstate_t(MS_IDLE);
                    end else if (!cr0_pg) begin
                        if (akind_r == AUTH_PROBE_W) begin
                            auth_done <= 1'b1;
                            set_mstate_t(MS_IDLE);
                        end else begin
                            set_mstate_t(MS_CHUNK_REQ);
                        end
                    end else if (tlb_hit) begin
                        if (!auth_p0_perm_ok) begin
                            auth_done   <= 1'b1;
                            auth_fault  <= 1'b1;
                            auth_cr2_we <= 1'b1;
                            set_mstate_t(MS_IDLE);
                        end else if (auth_is_wr && !tlb_dirty) begin
                            // Need walker to set PTE.D = 1
                            pw_walk_req <= 1'b1;
                            set_mstate_t(MS_WALK_P0);
                        end else begin
                            if (asplit_r) begin
                                set_mstate_t(MS_CHK_P1);
                            end else if (akind_r == AUTH_PROBE_W) begin
                                auth_done <= 1'b1;
                                set_mstate_t(MS_IDLE);
                            end else begin
                                set_mstate_t(MS_CHUNK_REQ);
                            end
                        end
                    end else begin
                        pw_walk_req <= 1'b1;
                        set_mstate_t(MS_WALK_P0);
                    end
                end

                MS_WALK_P0: begin
                    if (pw_done) begin
                        if (pw_fault) begin
                            auth_done   <= 1'b1;
                            auth_fault  <= 1'b1;
                            auth_cr2_we <= 1'b1;
                            set_mstate_t(MS_IDLE);
                        end else begin
                            if (asplit_r) begin
                                set_mstate_t(MS_CHK_P1);
                            end else if (akind_r == AUTH_PROBE_W) begin
                                auth_done <= 1'b1;
                                set_mstate_t(MS_IDLE);
                            end else begin
                                set_mstate_t(MS_CHUNK_REQ);
                            end
                        end
                    end
                end

                // --- Page 1 Translation (for cross-4KB split accesses; tlb_lin_addr_r holds p1_lin) ---
                MS_CHK_P1: begin
                    if (tlb_hit) begin
                        if (!auth_p0_perm_ok) begin
                            auth_done   <= 1'b1;
                            auth_fault  <= 1'b1;
                            auth_cr2_we <= 1'b1;
                            set_mstate_t(MS_IDLE);
                        end else if (auth_is_wr && !tlb_dirty) begin
                            pw_walk_req <= 1'b1;
                            set_mstate_t(MS_WALK_P1);
                        end else begin
                            if (akind_r == AUTH_PROBE_W) begin auth_done <= 1'b1; set_mstate_t(MS_IDLE); end
                            else set_mstate_t(MS_CHUNK_REQ);
                        end
                    end else begin
                        pw_walk_req <= 1'b1;
                        set_mstate_t(MS_WALK_P1);
                    end
                end

                MS_WALK_P1: begin
                    if (pw_done) begin
                        if (pw_fault) begin
                            auth_done   <= 1'b1;
                            auth_fault  <= 1'b1;
                            auth_cr2_we <= 1'b1;
                            set_mstate_t(MS_IDLE);
                        end else begin
                            if (akind_r == AUTH_PROBE_W) begin auth_done <= 1'b1; set_mstate_t(MS_IDLE); end
                            else set_mstate_t(MS_CHUNK_REQ);
                        end
                    end
                end

                // --- Dword-Aligned Memory & I/O Chunk Loop (1..8 bytes, aligned or unaligned) ---
                MS_CHUNK_REQ: begin
                    if (dcache_req_accepted) begin
                        if (chunk_is_wr) begin
                            if ((aidx_r + {1'b0, cur_chunk_len}) >= abytes_r) begin
                                if (!chunk_is_io && !aseg_lin_r && dr7_any_data_r) begin
                                    set_mstate_t(MS_DBG_CHK);
                                end else begin
                                    set_mstate_t(MS_CHUNK_FIN);
                                end
                            end else begin
                                aidx_next = aidx_r + {1'b0, cur_chunk_len};
                            end
                        end else if (dcache_read_complete) begin
                            if ((aidx_r + {1'b0, cur_chunk_len}) >= abytes_r) begin
                                if (!chunk_is_io && !aseg_lin_r && dr7_any_data_r) begin
                                    set_mstate_t(MS_DBG_CHK);
                                end else begin
                                    set_mstate_t(MS_CHUNK_FIN);
                                end
                            end else begin
                                aidx_next = aidx_r + {1'b0, cur_chunk_len};
                            end
                        end else begin
                            set_mstate_t(MS_CHUNK_WAIT);
                        end
                    end
                end

                MS_CHUNK_WAIT: begin
                    if (dcache_read_complete) begin
                        if ((aidx_r + achunk_r) >= abytes_r) begin
                            if (!chunk_is_io && !aseg_lin_r && dr7_any_data_r) begin
                                set_mstate_t(MS_DBG_CHK);
                            end else begin
                                set_mstate_t(MS_CHUNK_FIN);
                            end
                        end else begin
                            aidx_next = aidx_r + achunk_r;
                            set_mstate_t(MS_CHUNK_REQ);
                            dcache_chunk_pr_prio_r <= !chunk_is_io;
                        end
                    end
                end

                // Pure-FF authoritative completion state (100% severs dcache_req_accepted / dcache_read_complete
                // / PW_WAIT_PTE / sd_avm_address / ext_inta_r from cross-chip auth_done!).
                MS_CHUNK_FIN: begin
                    auth_done <= 1'b1;
                    set_mstate_t(MS_IDLE);
                end

                // --- Serialized 1-DR/cycle Data Watchpoint Check (only when dr7_any_data_r==1) ---
                MS_DBG_CHK: begin
                    if (dbg_cur_hit) begin
                        dbg_match_r[dbg_idx_r] <= 1'b1;
                        if (dr7_en_mask[dbg_idx_r]) dbg_trap_r <= 1'b1;
                    end
                    if (dbg_idx_r == 2'd3) begin
                        auth_done <= 1'b1;
                        set_mstate_t(MS_IDLE);
                    end
                end

                // --- Two-Pulse 486 INTA Cycle (addr=4, then addr=0) ---
                MS_INTA_1: begin
                    if (dcache_req_accepted) req_accepted_r <= 1'b1;
                    if (dcache_read_complete) begin
                        req_accepted_r <= 1'b0;
                        set_mstate_t(MS_INTA_2);
                    end
                end

                MS_INTA_2: begin
                    if (dcache_req_accepted) req_accepted_r <= 1'b1;
                    if (dcache_read_complete) begin
                        req_accepted_r <= 1'b0;
                        set_mstate_t(MS_CHUNK_FIN);
                    end
                end

                // --- Instruction Prefetch Slow Path (ITLB miss only) ---
                MS_IC_CHK: begin
                    if (tlb_hit) begin
                        if ((cpl == 2'd3) && !tlb_user) begin
                            pf_ic_done_r   <= 1'b1;
                            pf_ic_pfault_r <= 1'b1;
                            set_mstate_t(MS_IDLE);
                        end else begin
                            set_mstate_t(MS_IC_REQ);
                        end
                    end else begin
                        pw_walk_req <= 1'b1;
                        set_mstate_t(MS_IC_WALK);
                    end
                end

                MS_IC_WALK: begin
                    if (pw_done) begin
                        if (pw_fault) begin
                            pf_ic_done_r   <= 1'b1;
                            pf_ic_pfault_r <= 1'b1;
                            set_mstate_t(MS_IDLE);
                        end else begin
                            set_mstate_t(MS_IC_REQ);
                        end
                    end
                end

                MS_IC_REQ: begin
                    if (icache_req_accepted) begin
                        if (icache_req_complete) begin
                            set_mstate_t(MS_IDLE);
                        end else begin
                            set_mstate_t(MS_IC_WAIT);
                        end
                    end
                end

                MS_IC_WAIT: begin
                    if (icache_req_complete) begin
                        set_mstate_t(MS_IDLE);
                    end
                end

                default: set_mstate_t(MS_IDLE);
            endcase
            aidx_r <= aidx_next;
        end
    end

    // synthesis translate_off
    logic [11:0] dbg_prev_preread_lo12_r;
    always_ff @(posedge clk) begin
        if (d2_vipt_preread) dbg_prev_preread_lo12_r <= d2_vipt_lo12_in;
        if (reset_n && ex_vipt_match_in && vipt_dcache_ok_r &&
            (dbg_prev_preread_lo12_r != ex_vipt_lin[11:0])) begin
            $fatal(1, "z486_mmu_arb: ex_vipt_match_in=1 but preread_lo12=%03X != ex_vipt_lin[11:0]=%03X",
                   dbg_prev_preread_lo12_r, ex_vipt_lin[11:0]);
        end
    end
    // synthesis translate_on

endmodule
