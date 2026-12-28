//
// L1 Instruction Cache (64-byte lines with 16B fetch sublines, 64-bit CWF + Early Restart)
// Read-only physically indexed, physically tagged instruction cache
//
`include "z486_platform.svh"
module l1_icache #(
    // SET_BITS sizes total capacity: SET_BITS=8 -> 16KB (128 sets x 2 ways x 64B,
    // 512 x 128b data M10Ks per way = identical M10K count to 16B lines!).
    // SET_BITS=9 -> 32KB (256 sets x 2 ways x 64B).
    parameter integer SET_BITS = 7,
    parameter integer LINE_BYTES = 64,
    parameter ENABLE_SHARED_MAILBOX = 0,
    parameter LINE_WRAP = 0
) (
    input         clk,
    input         reset,

    // CPU side — physical 16B chunk read request/response.
    input  [31:0] cpu_addr,
    output [127:0] cpu_line,
    input         cpu_valid,
    output        cpu_ready,
    output        cpu_resp_valid,

    // Memory side (supports both 64-bit mem_line_dout[63:0]/mem_line_resp_valid
    // beats and legacy 32-bit mem_dout/mem_resp_valid beats).
    output [31:0] mem_addr,
    input  [31:0] mem_dout,
    input [127:0] mem_line_dout,
    output  [3:0] mem_be,
    output  [7:0] mem_burstcount,
    input         mem_busy,
    output        mem_valid,
    input         mem_ready,
    input         mem_resp_valid,
    input         mem_line_resp_valid,

    // CPU stores patch matching cached lines in-place (4B native M10K byte-enables);
    // external DMA writes invalidate. Separate addresses keep DMA out of the hit-response cone.
    input  [31:0] patch_addr,
    input  [31:0] patch_data,
    input   [3:0] patch_be,
    input         patch_valid,
    input         patch_queue_busy,
    input  [31:0] invalidate_addr,
    input         invalidate_valid,

    input         cache_enable
);

localparam integer SUB_BITS         = $clog2(LINE_BYTES / 16); // 2 for 64B (4 x 16B sublines)
localparam integer LINE_OFFSET_BITS = 4 + SUB_BITS;            // 6 for 64B
// 2 ways: total 16B chunks per way = 2^(SET_BITS + 1); tag sets = 2^(SET_BITS + 1 - SUB_BITS)
localparam integer DATA_ADDR_BITS   = SET_BITS + 1;
localparam integer EFF_SET_BITS     = DATA_ADDR_BITS - SUB_BITS;
localparam integer NUM_SETS         = 1 << EFF_SET_BITS;
localparam integer NUM_DATA_CHUNKS  = 1 << DATA_ADDR_BITS;
localparam integer PHYS_ADDR_BITS   = 27; // maximum supported RAM is 128MB
localparam integer TAG_BITS         = PHYS_ADDR_BITS - LINE_OFFSET_BITS - EFF_SET_BITS;
localparam integer SET_LSB          = LINE_OFFSET_BITS;
localparam integer SET_MSB          = SET_LSB + EFF_SET_BITS - 1;
localparam integer TAG_LSB          = SET_MSB + 1;
localparam integer TAG_MSB          = PHYS_ADDR_BITS - 1;
localparam integer TAG_RAM_BITS     = (TAG_BITS < 16) ? 16 : (TAG_BITS + 1);
localparam integer TAG_VALID_BIT    = TAG_BITS;
localparam [EFF_SET_BITS-1:0] LAST_SET = EFF_SET_BITS'(NUM_SETS - 1);

wire [TAG_BITS-1:0]       cpu_tag        = cpu_addr[TAG_MSB:TAG_LSB];
wire [EFF_SET_BITS-1:0]   cpu_set        = cpu_addr[SET_MSB:SET_LSB];
wire [DATA_ADDR_BITS-1:0] cpu_data_idx   = cpu_addr[SET_MSB:4];
wire [TAG_BITS-1:0]       patch_tag      = patch_addr[TAG_MSB:TAG_LSB];
wire [EFF_SET_BITS-1:0]   patch_set      = patch_addr[SET_MSB:SET_LSB];

reg  fill_uncached_r;                  // the current fill must not install

`Z486_BLOCK_RAM reg [TAG_RAM_BITS-1:0] tag_way0 [0:NUM_SETS-1];
`Z486_BLOCK_RAM reg [TAG_RAM_BITS-1:0] tag_way1 [0:NUM_SETS-1];
`Z486_BLOCK_RAM_NO_RW_CHECK reg        lru_set  [0:NUM_SETS-1];

`ifdef Z486_XILINX
`Z486_BLOCK_RAM reg [127:0] data_way0 [0:NUM_DATA_CHUNKS-1];
`Z486_BLOCK_RAM reg [127:0] data_way1 [0:NUM_DATA_CHUNKS-1];
`else
`Z486_BLOCK_RAM reg [15:0][7:0] data_way0 [0:NUM_DATA_CHUNKS-1];
`Z486_BLOCK_RAM reg [15:0][7:0] data_way1 [0:NUM_DATA_CHUNKS-1];
`endif

reg [TAG_RAM_BITS-1:0] rd_tag_entry0_r, rd_tag_entry1_r;
reg [TAG_RAM_BITS-1:0] snoop_tag_entry0_r, snoop_tag_entry1_r;
wire [TAG_BITS-1:0] rd_tag0_r = rd_tag_entry0_r[TAG_BITS-1:0];
wire [TAG_BITS-1:0] rd_tag1_r = rd_tag_entry1_r[TAG_BITS-1:0];
wire rd_valid0_r = rd_tag_entry0_r[TAG_VALID_BIT];
wire rd_valid1_r = rd_tag_entry1_r[TAG_VALID_BIT];
reg [127:0] rd_line0_r, rd_line1_r;
reg         rd_lru_r;

reg [31:4] req_line_r;
reg        req_uncacheable_r;
wire       req_uncacheable_w = req_uncacheable_r ||
                               (ENABLE_SHARED_MAILBOX && (req_line_r[31:13] == 19'h67));
wire [TAG_BITS-1:0]     req_tag_r = req_line_r[TAG_MSB:TAG_LSB];
wire [EFF_SET_BITS-1:0] req_set_r = req_line_r[SET_MSB:SET_LSB];
wire [1:0]              req_sub_r = req_line_r[5:4];

reg        mem_valid_r;

assign mem_valid      = mem_valid_r;
assign mem_addr       = LINE_WRAP ? {req_line_r, 4'b0000}
                                  : {req_line_r[31:LINE_OFFSET_BITS], {LINE_OFFSET_BITS{1'b0}}};
assign mem_be         = 4'hF;
assign mem_burstcount = 8'(LINE_BYTES / 4);

localparam [2:0] S_RESET_INIT  = 3'd0;
localparam [2:0] S_IDLE        = 3'd1;
localparam [2:0] S_LOOKUP      = 3'd2;
localparam [2:0] S_FILL        = 3'd3;
localparam [2:0] S_FILL_COMMIT = 3'd4;

reg [2:0] state;
reg [EFF_SET_BITS-1:0] init_set;
reg [TAG_BITS-1:0] snoop_tag_r;
reg [EFF_SET_BITS-1:0] snoop_set_r;
reg snoop_valid_r;
reg snoop_is_patch_r;
reg [1:0]  snoop_sub_r;
reg [1:0]  snoop_dw_r;
reg [3:0]  snoop_be_r;
reg [31:0] snoop_data_r;
reg [TAG_BITS-1:0] snoop_prev_tag_r;
reg [EFF_SET_BITS-1:0] snoop_prev_set_r;
reg snoop_prev_valid_r;
reg lookup_reread_r;

// Fill tracking across 4 x 16B sublines (each = 2 x 64-bit beats or 4 x 32-bit beats)
reg [1:0]  fill_sub_r;      // current 16B subline index [0..3]
reg [1:0]  fill_sub_cnt_r;  // number of 16B sublines completed [0..3]
reg        fill_q_half_r;   // 64-bit beat half within current 16B subline (0=lo64, 1=hi64)
reg [1:0]  fill_dw_cnt_r;   // 32-bit beat index within current 16B subline [0..3]
reg [63:0] fill_lo64_r;     // latched low 64b of current 16B subline (for 64-bit beats)
reg [31:0] sub_dw_r [0:2];  // latched dwords 0..2 of current 16B subline (for 32-bit beats)
reg        fill_resp_sent_r;// Early Restart: critical 16B chunk already returned to CPU

wire [EFF_SET_BITS-1:0] fill_set = req_set_r;
wire [TAG_BITS-1:0]     fill_tag = req_tag_r;
reg         fill_way;
reg [31:0]  fill_dw [0:3];
wire [127:0] fill_line = {fill_dw[3], fill_dw[2], fill_dw[1], fill_dw[0]};
reg fill_requested;
reg fill_retry_r;
reg fill_evict_pending_r; // victim way held a valid tag; invalidate before overwriting data_way
reg fill_evict_blocked_r; // missed a subline write while waiting to clear victim tag -> skip install

reg resp_valid_r;
reg ready_r;

assign cpu_ready = ready_r;

wire lookup_hit0 = rd_valid0_r && (rd_tag0_r == req_tag_r);
wire lookup_hit1 = rd_valid1_r && (rd_tag1_r == req_tag_r);
wire lookup_hit  = lookup_hit0 || lookup_hit1;
(* maxfan = 16 *) wire lookup_way = lookup_hit1 && !lookup_hit0;
wire [127:0] lookup_way_line = lookup_way ? rd_line1_r : rd_line0_r;

wire req_snoop_conflict_c = snoop_prev_valid_r &&
    (snoop_prev_tag_r == req_tag_r) && (snoop_prev_set_r == req_set_r);
wire lookup_snoop_hold_w = patch_queue_busy ||
    (snoop_valid_r && (snoop_tag_r == req_tag_r) && (snoop_set_r == req_set_r)) ||
    (patch_valid && (patch_tag == req_tag_r) && (patch_set == req_set_r));
// Coarse reread hold severs 22-bit patch_tag/patch_set comparator from lookup_reread_fire -> M10K portbaddr
// while keeping exact tag/set matching on lookup_hit_usable (0% IPC cost on normal L1I hits!).
wire lookup_reread_hold_w = patch_queue_busy || snoop_valid_r || patch_valid;
wire lookup_need_reread_w = req_snoop_conflict_c || lookup_reread_r;
wire lookup_reread_fire   = (state == S_LOOKUP) && !req_uncacheable_w &&
                            !lookup_reread_hold_w && lookup_need_reread_w;
wire lookup_snoop_conflict = lookup_snoop_hold_w || lookup_need_reread_w;
wire lookup_hit_usable = lookup_hit && !lookup_snoop_conflict;
wire can_accept_cpu = (state == S_IDLE) && !reset;
wire accept_cpu = cpu_valid && ready_r && can_accept_cpu;

assign cpu_line       = fill_line;
assign cpu_resp_valid = resp_valid_r;

wire snoop_capture = invalidate_valid || patch_valid;
wire [EFF_SET_BITS-1:0] snoop_capture_set = invalidate_valid ?
                                            invalidate_addr[SET_MSB:SET_LSB] :
                                            patch_set;
wire [TAG_BITS-1:0] snoop_capture_tag = invalidate_valid ?
                                        invalidate_addr[TAG_MSB:TAG_LSB] :
                                        patch_tag;
wire live_snoop_fill_conflict = snoop_capture &&
                                (snoop_capture_set == fill_set) &&
                                (snoop_capture_tag == fill_tag);
wire registered_snoop_fill_conflict = snoop_valid_r &&
                                      (snoop_set_r == fill_set) &&
                                      (snoop_tag_r == fill_tag);
wire mid_fill_snoop_hit = registered_snoop_fill_conflict || live_snoop_fill_conflict;
wire fill_need_retry = fill_retry_r || mid_fill_snoop_hit;

// 16B subline completion strobes (every 2nd 64-bit beat or every 4th 32-bit beat)
wire fill64_sub_done = (state == S_FILL) && mem_line_resp_valid && fill_q_half_r;
wire fill32_sub_done = (state == S_FILL) && !mem_line_resp_valid && mem_resp_valid && (fill_dw_cnt_r == 2'd3);
wire fill_sub_done   = fill64_sub_done || fill32_sub_done;
wire fill_last_sub   = (fill_sub_cnt_r == 2'd3);

wire [127:0] assembled_sub_line = fill64_sub_done
                                ? {mem_line_dout[63:0], fill_lo64_r}
                                : {mem_dout, sub_dw_r[2], sub_dw_r[1], sub_dw_r[0]};

wire tag_reset_write = (state == S_RESET_INIT);
wire tag_fill_write  = (fill_sub_done && fill_last_sub && !fill_need_retry) ||
                       ((state == S_FILL_COMMIT) && !fill_need_retry);
wire [TAG_RAM_BITS-1:0] tag_fill_entry =
    {{(TAG_RAM_BITS-TAG_BITS-1){1'b0}}, 1'b1, fill_tag};
wire tag_snoop_match0 = snoop_valid_r && snoop_tag_entry0_r[TAG_VALID_BIT] &&
                        (snoop_tag_entry0_r[TAG_BITS-1:0] == snoop_tag_r);
wire tag_snoop_match1 = snoop_valid_r && snoop_tag_entry1_r[TAG_VALID_BIT] &&
                        (snoop_tag_entry1_r[TAG_BITS-1:0] == snoop_tag_r);
wire snoop_way_collision =
    (!fill_way && tag_snoop_match0) ||
    ( fill_way && tag_snoop_match1);
wire fill_evict_clear_w = (state == S_FILL) && fill_evict_pending_r &&
                          !(fill_way ? tag_snoop_match1 : tag_snoop_match0);
wire fill_install_allowed = !fill_uncached_r && !live_snoop_fill_conflict &&
                            !registered_snoop_fill_conflict && !snoop_way_collision &&
                            !fill_evict_pending_r && !fill_evict_blocked_r;
wire data_fill_write = fill_sub_done && !fill_uncached_r && !fill_need_retry &&
                       !fill_evict_pending_r && !fill_evict_blocked_r;
wire [DATA_ADDR_BITS-1:0] fill_data_idx = {fill_set, fill_sub_r};

wire patch_inplace_w = snoop_is_patch_r && !data_fill_write;
wire [15:0] patch_be16_w = {12'd0, snoop_be_r} << {snoop_dw_r, 2'b00};
wire [127:0] patch_data128_w = {4{snoop_data_r}};
wire [15:0] dw0_we = (data_fill_write && !fill_way) ? 16'hFFFF :
                     (patch_inplace_w && tag_snoop_match0) ? patch_be16_w : 16'h0000;
wire [15:0] dw1_we = (data_fill_write &&  fill_way) ? 16'hFFFF :
                     (patch_inplace_w && tag_snoop_match1) ? patch_be16_w : 16'h0000;
wire [DATA_ADDR_BITS-1:0] dw_waddr = data_fill_write ? fill_data_idx : {snoop_set_r, snoop_sub_r};
wire [127:0] dw_wdata = data_fill_write ? assembled_sub_line : patch_data128_w;
wire [EFF_SET_BITS-1:0]   rd_pr_set      = lookup_reread_fire ? req_set_r : cpu_set;
wire [DATA_ADDR_BITS-1:0] rd_pr_data_idx = lookup_reread_fire ? {req_set_r, req_sub_r} : cpu_data_idx;

// Single-process 1-bit LRU write port (M10K)
wire lru_init_we   = (state == S_RESET_INIT);
wire lru_lookup_we = (state == S_LOOKUP) && lookup_hit_usable && !req_uncacheable_w;
// Drop fill_install_allowed from LRU write enable (harmless hint bit; severs snoop_tag_r -> lru_set!)
wire lru_fill_we   = tag_fill_write;
wire lru_we        = !reset && (lru_init_we || lru_lookup_we || lru_fill_we);
wire [EFF_SET_BITS-1:0] lru_waddr = lru_init_we   ? init_set :
                                    lru_lookup_we ? req_set_r : fill_set;
wire                    lru_wdata = lru_init_we   ? 1'b0 :
                                    lru_lookup_we ? ~lookup_way : ~fill_way;

// Unconditional idle preread (identical to l1_cache.sv: severs cpu_valid / ITLB hit from all 32 L1I M10K enables!)
wire idle_preread = (state == S_IDLE) && ready_r;

always_ff @(posedge clk) begin
    if (idle_preread || lookup_reread_fire) begin
        rd_tag_entry0_r <= tag_way0[rd_pr_set];
        rd_tag_entry1_r <= tag_way1[rd_pr_set];
        rd_line0_r      <= data_way0[rd_pr_data_idx];
        rd_line1_r      <= data_way1[rd_pr_data_idx];
        rd_lru_r        <= lru_set[rd_pr_set];
    end

`ifdef Z486_XILINX
    for (int b = 0; b < 16; b++) begin
        if (dw0_we[b]) data_way0[dw_waddr][8*b +: 8] <= dw_wdata[8*b +: 8];
        if (dw1_we[b]) data_way1[dw_waddr][8*b +: 8] <= dw_wdata[8*b +: 8];
    end
`else
    for (int b = 0; b < 16; b++) begin
        if (dw0_we[b]) data_way0[dw_waddr][b] <= dw_wdata[8*b +: 8];
        if (dw1_we[b]) data_way1[dw_waddr][b] <= dw_wdata[8*b +: 8];
    end
`endif

    if (snoop_capture) begin
        snoop_tag_entry0_r <= tag_way0[snoop_capture_set];
        snoop_tag_entry1_r <= tag_way1[snoop_capture_set];
    end

    if (lru_we)
        lru_set[lru_waddr] <= lru_wdata;

    if (tag_reset_write) begin
        tag_way0[init_set] <= '0;
        tag_way1[init_set] <= '0;
    end else begin
        if (tag_snoop_match0 && !patch_inplace_w)
            tag_way0[snoop_set_r] <= '0;
        else if (fill_evict_clear_w && !fill_way)
            tag_way0[fill_set] <= '0;
        else if (tag_fill_write && fill_install_allowed && !fill_way)
            tag_way0[fill_set] <= tag_fill_entry;
        if (tag_snoop_match1 && !patch_inplace_w)
            tag_way1[snoop_set_r] <= '0;
        else if (fill_evict_clear_w && fill_way)
            tag_way1[fill_set] <= '0;
        else if (tag_fill_write && fill_install_allowed && fill_way)
            tag_way1[fill_set] <= tag_fill_entry;
    end
end

// Reset-free 4x32b output line buffer + 64b/32b beat staging
wire fill_hit_en_w = !reset && (state == S_LOOKUP) && lookup_hit_usable && !req_uncacheable_w;
wire fill_crit_sub_en_w = !reset && fill_sub_done && (fill_sub_r == req_sub_r) && !fill_resp_sent_r;
always_ff @(posedge clk) begin
    if ((state == S_FILL) && mem_line_resp_valid && !fill_q_half_r)
        fill_lo64_r <= mem_line_dout[63:0];
    if ((state == S_FILL) && !mem_line_resp_valid && mem_resp_valid && (fill_dw_cnt_r != 2'd3))
        sub_dw_r[fill_dw_cnt_r] <= mem_dout;
    for (int k = 0; k < 4; k++) begin
        if (fill_hit_en_w)
            fill_dw[k] <= lookup_way_line[k*32 +: 32];
        else if (fill_crit_sub_en_w)
            fill_dw[k] <= assembled_sub_line[k*32 +: 32];
    end
end

always_ff @(posedge clk) begin
    if (reset) begin
        state              <= S_RESET_INIT;
        init_set           <= {EFF_SET_BITS{1'b0}};
        req_line_r         <= 28'd0;
        req_uncacheable_r  <= 1'b0;
        ready_r            <= 1'b0;
        resp_valid_r       <= 1'b0;
        mem_valid_r        <= 1'b0;
        fill_requested     <= 1'b0;
        fill_retry_r       <= 1'b0;
        fill_evict_pending_r <= 1'b0;
        fill_evict_blocked_r <= 1'b0;
        fill_uncached_r    <= 1'b0;
        fill_way           <= 1'b0;
        fill_sub_r         <= 2'd0;
        fill_sub_cnt_r     <= 2'd0;
        fill_q_half_r      <= 1'b0;
        fill_dw_cnt_r      <= 2'd0;
        fill_resp_sent_r   <= 1'b0;
        snoop_tag_r        <= {TAG_BITS{1'b0}};
        snoop_set_r        <= {EFF_SET_BITS{1'b0}};
        snoop_valid_r      <= 1'b0;
        snoop_is_patch_r   <= 1'b0;
        snoop_prev_tag_r   <= {TAG_BITS{1'b0}};
        snoop_prev_set_r   <= {EFF_SET_BITS{1'b0}};
        snoop_prev_valid_r <= 1'b0;
        lookup_reread_r    <= 1'b0;
    end else begin
        ready_r <= (state == S_IDLE);
        resp_valid_r <= 1'b0;
        snoop_prev_valid_r <= snoop_valid_r;
        snoop_prev_tag_r   <= snoop_tag_r;
        snoop_prev_set_r   <= snoop_set_r;
        snoop_valid_r    <= invalidate_valid || patch_valid;
        snoop_is_patch_r <= !invalidate_valid && patch_valid;
        if (invalidate_valid) begin
            snoop_tag_r <= invalidate_addr[TAG_MSB:TAG_LSB];
            snoop_set_r <= invalidate_addr[SET_MSB:SET_LSB];
        end else if (patch_valid) begin
            snoop_tag_r  <= patch_tag;
            snoop_set_r  <= patch_set;
            snoop_sub_r  <= patch_addr[5:4];
            snoop_dw_r   <= patch_addr[3:2];
            snoop_be_r   <= patch_be;
            snoop_data_r <= patch_data;
        end

        if (mem_valid_r && mem_ready)
            mem_valid_r <= 1'b0;

        case (state)
            S_RESET_INIT: begin
                if (init_set == LAST_SET) begin
                    state <= S_IDLE;
                    ready_r <= 1'b1;
                end else begin
                    init_set <= init_set + 1'b1;
                end
            end

            S_IDLE: begin
                if (accept_cpu) begin
                    ready_r <= 1'b0;
                    req_line_r <= cpu_addr[31:4];
                    req_uncacheable_r <= !cache_enable;
                    lookup_reread_r <= 1'b0;
                    state <= S_LOOKUP;
                end
            end

            S_LOOKUP: begin
                if (!req_uncacheable_w && (lookup_snoop_hold_w || (lookup_need_reread_w && lookup_reread_hold_w))) begin
                    lookup_reread_r <= 1'b1;
                end else if (!req_uncacheable_w && lookup_need_reread_w) begin
                    lookup_reread_r <= 1'b0;
                end else if (lookup_hit_usable && !req_uncacheable_w) begin
                    resp_valid_r <= 1'b1;
                    state        <= S_IDLE;
                    ready_r      <= 1'b1;
                end else begin
                    fill_way         <= !rd_valid0_r ? 1'b0 : (!rd_valid1_r ? 1'b1 : rd_lru_r);
                    fill_sub_r       <= LINE_WRAP ? req_sub_r : 2'd0;
                    fill_sub_cnt_r   <= 2'd0;
                    fill_q_half_r    <= 1'b0;
                    fill_dw_cnt_r    <= 2'd0;
                    fill_resp_sent_r <= 1'b0;
                    fill_retry_r     <= 1'b0;
                    fill_evict_pending_r <= !req_uncacheable_w && rd_valid0_r && rd_valid1_r;
                    fill_evict_blocked_r <= 1'b0;
                    fill_uncached_r  <= req_uncacheable_w;
                    if (!mem_valid_r && !mem_busy) begin
                        mem_valid_r    <= 1'b1;
                        fill_requested <= 1'b1;
                    end else begin
                        fill_requested <= 1'b0;
                    end
                    state <= S_FILL;
                end
            end

            S_FILL: begin
                if (fill_evict_pending_r &&
                    (fill_evict_clear_w ||
                     (snoop_valid_r && (snoop_set_r == fill_set) &&
                      (fill_way ? tag_snoop_match1 : tag_snoop_match0)))) begin
                    fill_evict_pending_r <= 1'b0;
                end
                if (fill_sub_done && fill_evict_pending_r) begin
                    fill_evict_blocked_r <= 1'b1;
                end
                if (!fill_requested && !mem_valid_r && !mem_busy) begin
                    mem_valid_r    <= 1'b1;
                    fill_requested <= 1'b1;
                end
                if (fill_requested && mid_fill_snoop_hit) begin
                    fill_retry_r <= 1'b1;
                end

                if (mem_line_resp_valid) begin
                    if (!fill_q_half_r) begin
                        fill_q_half_r <= 1'b1;
                    end else begin
                        fill_q_half_r <= 1'b0;
                        // Early Restart: return the critical 16B chunk immediately on Beat 1!
                        if ((fill_sub_r == req_sub_r) && !fill_resp_sent_r && !fill_need_retry) begin
                            resp_valid_r     <= 1'b1;
                            fill_resp_sent_r <= 1'b1;
                        end
                        if (fill_last_sub) begin
                            if (fill_need_retry && !fill_resp_sent_r) begin
                                fill_retry_r   <= 1'b0;
                                fill_sub_r     <= LINE_WRAP ? req_sub_r : 2'd0;
                                fill_sub_cnt_r <= 2'd0;
                                fill_requested <= 1'b0;
                            end else begin
                                // If fill_need_retry && fill_resp_sent_r, tag was NOT committed -> safe!
                                state   <= S_IDLE;
                                ready_r <= 1'b1;
                            end
                        end else begin
                            fill_sub_r     <= fill_sub_r + 2'd1;
                            fill_sub_cnt_r <= fill_sub_cnt_r + 2'd1;
                        end
                    end
                end else if (mem_resp_valid) begin
                    if (fill_dw_cnt_r == 2'd3) begin
                        fill_dw_cnt_r <= 2'd0;
                        // Early Restart on 32-bit beats too: return critical 16B subline as soon as it arrives!
                        if ((fill_sub_r == req_sub_r) && !fill_resp_sent_r && !fill_need_retry) begin
                            resp_valid_r     <= 1'b1;
                            fill_resp_sent_r <= 1'b1;
                        end
                        if (fill_last_sub) begin
                            if (fill_need_retry && !fill_resp_sent_r) begin
                                fill_retry_r   <= 1'b0;
                                fill_sub_r     <= LINE_WRAP ? req_sub_r : 2'd0;
                                fill_sub_cnt_r <= 2'd0;
                                fill_requested <= 1'b0;
                            end else begin
                                state   <= S_IDLE;
                                ready_r <= 1'b1;
                            end
                        end else begin
                            fill_sub_r     <= fill_sub_r + 2'd1;
                            fill_sub_cnt_r <= fill_sub_cnt_r + 2'd1;
                        end
                    end else begin
                        fill_dw_cnt_r <= fill_dw_cnt_r + 2'd1;
                    end
                end
            end

            S_FILL_COMMIT: begin
                if (fill_need_retry) begin
                    fill_retry_r   <= 1'b0;
                    fill_sub_r     <= LINE_WRAP ? req_sub_r : 2'd0;
                    fill_sub_cnt_r <= 2'd0;
                    fill_dw_cnt_r  <= 2'd0;
                    fill_requested <= 1'b0;
                    state          <= S_FILL;
                end else begin
                    resp_valid_r <= 1'b1;
                    state        <= S_IDLE;
                    ready_r      <= 1'b1;
                end
            end

            default: state <= S_IDLE;
        endcase
    end
end

endmodule
