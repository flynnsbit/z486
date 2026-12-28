//
// L1 Data Cache
// Physically indexed, physically tagged data cache with a store queue
//
`include "z486_platform.svh"
module l1_cache #(
    // Four ways; SET_BITS sizes total capacity (SET_BITS=8 -> 16KB, 7 -> 8KB)
    // independent of LINE_BYTES (64B default -> 64 sets x 4 ways x 64B = 16KB).
    parameter integer SET_BITS = 7,
    parameter integer LINE_BYTES = 64,
    parameter PROTECT_UMA_ROM = 0,
    parameter ENABLE_SHARED_MAILBOX = 0,
    // 1: a line fill requests the missing qword first and memory returns the
    // line's 64-bit beats in wrapping order from it (critical word first).
    parameter LINE_WRAP = 0
) (
    input         clk,
    input         reset,

    // CPU side — physical address request/response.
    input  [31:0] cpu_addr,    // physical byte address; the cache indexes off the
                               // page-offset bits [11:2] (translation-invariant,
                               // so available without the TLB result) and tags off
                               // [31:12], exactly like l1_icache
    input  [11:0] cpu_preread_offset, // untranslated low address for RAM preread
    input         cpu_preread_priority,// demand intent owns preread over VIPT probe
    input  [31:0] cpu_din,
    output [31:0] cpu_dout,
    input   [3:0] cpu_be,
    input         cpu_valid,
    input         cpu_write,
    input         cpu_uncacheable,
    input         cpu_is_vga_lfb,
    input         cpu_is_shared,
    input         cpu_is_uma_rom,
    output        cpu_ready,      // a read may be presented (registered)
    output        cpu_wr_ready,   // a write may be presented (registered)
    output        cpu_fill_store_ok, // S_FILL after CWF return with storeq room (allows 1 buffered ws store)
    output        cpu_resp_valid,
    output        stores_drained,
    output        vga_stores_drained,

    // Accepted CPU stores are registered before S_LOOKUP.  Export that
    // registered payload for the instruction-cache coherence patch.
    output [31:0] store_patch_addr,
    output [31:0] store_patch_data,
    output  [3:0] store_patch_be,
    // The coherence patch consumer cannot take a store this cycle; holds off
    // a store accepted behind another store's S_LOOKUP.
    input         store_patch_busy,
    output        store_patch_valid,

    // Side-effect-free hardwired-load path. D2 selects the RAM word; EX
    // supplies the physical tag exactly one cycle later. The cache does not
    // retain request ownership and a miss retries through the CPU interface.
    input  [11:0] vipt_probe_offset,
    input         vipt_probe_valid,
    output        vipt_probe_ready,
    output        vipt_probe_accepted,
    output        vipt_probe_direct_accepted,
    input  [31:0] vipt_resolve_phys_addr,
    input   [3:0] vipt_resolve_be,
    input         vipt_resolve_valid,
    output [31:0] vipt_resolve_data,
    output [31:0] vipt_resolve_data_hi,
    output [31:0] vipt_resolve_d01,
    output [31:0] vipt_resolve_d23,
    output        vipt_resolve_stlf_hit,
    output [31:0] vipt_resolve_stlf_data,
    output        vipt_resolve_hit,
    output        vipt_resolve_retry,
    // Dedicated pure-FF Stage-E legacy/REP VIPT hit check (100% severed from Stage-M fast_tlb!)
    input         e_vipt_valid,
    input  [31:0] e_vipt_phys_addr,
    input   [3:0] e_vipt_be,
    output        e_vipt_hit,
    output        e_vipt_retry,
    // A missing resolve that may fill at once (a cacheable direct load): the
    // cache starts the line fill in the resolve cycle (vipt_fill_start) and
    // returns the missing dword on vipt_fill_resp_* instead of the CPU port.
    input         vipt_resolve_fill,
    output        vipt_fill_start,
    output        vipt_fill_resp_valid,
    output [31:0] vipt_fill_resp_data,

    // Memory side.
    output [31:0] mem_addr,
    output [31:0] mem_din,
    input  [31:0] mem_dout,
    input [127:0] mem_line_dout,
    output  [3:0] mem_be,
    output  [7:0] mem_burstcount,
    input         mem_busy,
    output        mem_valid,
    output        mem_write,
    input         mem_ready,
    input         mem_resp_valid,
    input         mem_line_resp_valid,

    // Physical-address snoop.  The first implementation invalidates a whole
    // set; this is conservative and keeps snoop matching off the read hit path.
    input  [31:0] snoop_addr,
    input         snoop_valid,

    input         cache_enable
);

localparam integer WORD_OFFSET_BITS  = $clog2(LINE_BYTES / 4);
localparam integer QWORD_OFFSET_BITS = WORD_OFFSET_BITS - 1;
localparam integer BYTE_OFFSET_BITS  = 2;
localparam integer LINE_OFFSET_BITS  = WORD_OFFSET_BITS + BYTE_OFFSET_BITS;
localparam integer EFF_SET_BITS      = SET_BITS - (WORD_OFFSET_BITS - 2);
localparam integer NUM_SETS          = 1 << EFF_SET_BITS;
localparam integer BRAM_ADDR_BITS    = EFF_SET_BITS + WORD_OFFSET_BITS;
localparam integer BANK_ADDR_BITS    = EFF_SET_BITS + QWORD_OFFSET_BITS;
localparam integer PHYS_ADDR_BITS    = 27; // maximum supported RAM is 128MB
localparam integer TAG_BITS          = PHYS_ADDR_BITS - LINE_OFFSET_BITS - EFF_SET_BITS;
localparam integer SET_LSB           = LINE_OFFSET_BITS;
localparam integer SET_MSB           = SET_LSB + EFF_SET_BITS - 1;
localparam integer TAG_LSB           = SET_MSB + 1;
localparam integer TAG_MSB           = PHYS_ADDR_BITS - 1;
localparam integer TAG_RAM_BITS      = (TAG_BITS < 16) ? 16 : (TAG_BITS + 1);
localparam integer TAG_VALID_BIT     = TAG_BITS;
localparam integer STOREQ_DEPTH      = 16;
localparam integer STOREQ_IDX_BITS   = 4;
localparam integer STOREQ_CNT_BITS   = 5;
localparam [STOREQ_CNT_BITS-1:0] STOREQ_DEPTH_VALUE = 5'd16;
localparam [STOREQ_IDX_BITS-1:0] STOREQ_LAST_IDX    = 4'd15;
localparam [EFF_SET_BITS-1:0] LAST_SET = EFF_SET_BITS'(NUM_SETS - 1);

// Set/word array index from the physical address page-offset bits
// (cpu_addr[11:2], translation-invariant -- available without the TLB result).
wire [EFF_SET_BITS-1:0] cpu_set = cpu_addr[SET_MSB:SET_LSB];
wire [EFF_SET_BITS-1:0] cpu_preread_set =
    cpu_preread_offset[SET_MSB:SET_LSB];
wire [WORD_OFFSET_BITS-1:0] cpu_preread_word =
    cpu_preread_offset[LINE_OFFSET_BITS-1:BYTE_OFFSET_BITS];
wire [EFF_SET_BITS-1:0] vipt_probe_set = vipt_probe_offset[SET_MSB:SET_LSB];
wire [WORD_OFFSET_BITS-1:0] vipt_probe_word =
    vipt_probe_offset[LINE_OFFSET_BITS-1:BYTE_OFFSET_BITS];
wire [EFF_SET_BITS-1:0] snoop_set = snoop_addr[SET_MSB:SET_LSB];
// These addresses are already translated and A20-gated by cache_unit. Never
// use a linear-address test: paged aliases must see host updates as well.
// Pre-decoded in parallel with normal_cache_req inside cache_unit (severs normal_cache_req fo=71 2.77ns mux + 25b cmp from w_uncache_r!)
wire shared_request = ENABLE_SHARED_MAILBOX && cpu_is_shared;
wire shared_resolve = ENABLE_SHARED_MAILBOX &&
                      (vipt_resolve_phys_addr[31:13] == 19'h67);
wire vga_or_lfb_request = cpu_is_vga_lfb;
wire request_uncacheable = !cache_enable || cpu_uncacheable || shared_request || vga_or_lfb_request;
`ifdef VERILATOR
// Simulation harness switch: a loaded snapshot whose BIOS keeps state in its
// shadow (SeaBIOS runs interrupt handlers on a stack at 0xE0000-0xEFFFF)
// needs the UMA ROM window writable.
reg sim_uma_rom_writable /* verilator public_flat_rw */ = 1'b0;
`else
wire sim_uma_rom_writable = 1'b0;
`endif
// Decode the full address: a partial compare also protects the 32MB aliases
// (0x20C0000-0x20FFFFF, ...) and silently drops writes to that RAM.
wire cpu_protect_write = PROTECT_UMA_ROM && !sim_uma_rom_writable && cpu_write &&
                         cpu_is_uma_rom && !shared_request;

// Tag/data storage.
// Keep validity in the otherwise under-filled tag RAM word. This removes four
// asynchronously indexed 256-bit register arrays from the preread address
// path without changing the synchronous lookup boundary.
`Z486_BLOCK_RAM_NO_RW_CHECK reg [TAG_RAM_BITS-1:0] tag_way0 [0:NUM_SETS-1];
`Z486_BLOCK_RAM_NO_RW_CHECK reg [TAG_RAM_BITS-1:0] tag_way1 [0:NUM_SETS-1];
`Z486_BLOCK_RAM_NO_RW_CHECK reg [TAG_RAM_BITS-1:0] tag_way2 [0:NUM_SETS-1];
`Z486_BLOCK_RAM_NO_RW_CHECK reg [TAG_RAM_BITS-1:0] tag_way3 [0:NUM_SETS-1];
// Mirrored store-tag Port 1 so stores check L1D hit without stealing Read Port 0.
`Z486_BLOCK_RAM_NO_RW_CHECK reg [TAG_RAM_BITS-1:0] st_tag_way0 [0:NUM_SETS-1];
`Z486_BLOCK_RAM_NO_RW_CHECK reg [TAG_RAM_BITS-1:0] st_tag_way1 [0:NUM_SETS-1];
`Z486_BLOCK_RAM_NO_RW_CHECK reg [TAG_RAM_BITS-1:0] st_tag_way2 [0:NUM_SETS-1];
`Z486_BLOCK_RAM_NO_RW_CHECK reg [TAG_RAM_BITS-1:0] st_tag_way3 [0:NUM_SETS-1];
`Z486_BLOCK_RAM_NO_RW_CHECK reg [2:0] plru_set [0:NUM_SETS-1];

// Even/odd dword-banked data RAMs (0 extra M10Ks: each bank holds 2^BANK_ADDR_BITS dwords).
// Allows 1-cycle 64-bit intra-line unaligned VIPT loads AND 1-cycle 64-bit DDR3 fill writes!
`ifdef Z486_XILINX
`Z486_BLOCK_RAM_NO_RW_CHECK logic [31:0] data_way0_e [0:(1 << BANK_ADDR_BITS)-1];
`Z486_BLOCK_RAM_NO_RW_CHECK logic [31:0] data_way1_e [0:(1 << BANK_ADDR_BITS)-1];
`Z486_BLOCK_RAM_NO_RW_CHECK logic [31:0] data_way2_e [0:(1 << BANK_ADDR_BITS)-1];
`Z486_BLOCK_RAM_NO_RW_CHECK logic [31:0] data_way3_e [0:(1 << BANK_ADDR_BITS)-1];
`Z486_BLOCK_RAM_NO_RW_CHECK logic [31:0] data_way0_o [0:(1 << BANK_ADDR_BITS)-1];
`Z486_BLOCK_RAM_NO_RW_CHECK logic [31:0] data_way1_o [0:(1 << BANK_ADDR_BITS)-1];
`Z486_BLOCK_RAM_NO_RW_CHECK logic [31:0] data_way2_o [0:(1 << BANK_ADDR_BITS)-1];
`Z486_BLOCK_RAM_NO_RW_CHECK logic [31:0] data_way3_o [0:(1 << BANK_ADDR_BITS)-1];
`else
`Z486_BLOCK_RAM_NO_RW_CHECK logic [3:0][7:0] data_way0_e [0:(1 << BANK_ADDR_BITS)-1];
`Z486_BLOCK_RAM_NO_RW_CHECK logic [3:0][7:0] data_way1_e [0:(1 << BANK_ADDR_BITS)-1];
`Z486_BLOCK_RAM_NO_RW_CHECK logic [3:0][7:0] data_way2_e [0:(1 << BANK_ADDR_BITS)-1];
`Z486_BLOCK_RAM_NO_RW_CHECK logic [3:0][7:0] data_way3_e [0:(1 << BANK_ADDR_BITS)-1];
`Z486_BLOCK_RAM_NO_RW_CHECK logic [3:0][7:0] data_way0_o [0:(1 << BANK_ADDR_BITS)-1];
`Z486_BLOCK_RAM_NO_RW_CHECK logic [3:0][7:0] data_way1_o [0:(1 << BANK_ADDR_BITS)-1];
`Z486_BLOCK_RAM_NO_RW_CHECK logic [3:0][7:0] data_way2_o [0:(1 << BANK_ADDR_BITS)-1];
`Z486_BLOCK_RAM_NO_RW_CHECK logic [3:0][7:0] data_way3_o [0:(1 << BANK_ADDR_BITS)-1];
`endif

// Synchronous cache read result for the request accepted in the previous cycle.
// Register each complete tag word as one RAM read; Quartus 17 otherwise treats
// separate tag and valid slices as independent read ports and implements the
// arrays in logic.
reg [TAG_RAM_BITS-1:0] rd_tag_entry0_r, rd_tag_entry1_r;
reg [TAG_RAM_BITS-1:0] rd_tag_entry2_r, rd_tag_entry3_r;
reg [TAG_RAM_BITS-1:0] st_rd_tag_entry0_r, st_rd_tag_entry1_r;
reg [TAG_RAM_BITS-1:0] st_rd_tag_entry2_r, st_rd_tag_entry3_r;
wire [TAG_BITS-1:0] rd_tag0_r = rd_tag_entry0_r[TAG_BITS-1:0];
wire [TAG_BITS-1:0] rd_tag1_r = rd_tag_entry1_r[TAG_BITS-1:0];
wire [TAG_BITS-1:0] rd_tag2_r = rd_tag_entry2_r[TAG_BITS-1:0];
wire [TAG_BITS-1:0] rd_tag3_r = rd_tag_entry3_r[TAG_BITS-1:0];
wire rd_valid0_r = rd_tag_entry0_r[TAG_VALID_BIT];
wire rd_valid1_r = rd_tag_entry1_r[TAG_VALID_BIT];
wire rd_valid2_r = rd_tag_entry2_r[TAG_VALID_BIT];
wire rd_valid3_r = rd_tag_entry3_r[TAG_VALID_BIT];
reg [31:0] rd_data0_e_r, rd_data1_e_r, rd_data2_e_r, rd_data3_e_r;
reg [31:0] rd_data0_o_r, rd_data1_o_r, rd_data2_o_r, rd_data3_o_r;
reg [2:0] rd_plru_r;

// Accepted request register (frozen across S_LOOKUP / S_BYPASS_WAIT / S_FILL).
reg        req_valid_r;
reg [31:0] req_addr_r;
reg  [3:0] req_be_r;
reg        req_uncacheable_r;
reg        rd_snoop_cfl_r;
wire [TAG_BITS-1:0]         req_tag_r  = req_addr_r[TAG_MSB:TAG_LSB];
wire [EFF_SET_BITS-1:0]     req_set_r  = req_addr_r[SET_MSB:SET_LSB];
wire [WORD_OFFSET_BITS-1:0] req_word_r = req_addr_r[LINE_OFFSET_BITS-1:BYTE_OFFSET_BITS];

// Dedicated W-stage store pipeline registers (decoupled from S_LOOKUP read FSM)
// and 1-cycle L shadow register for store-to-load forwarding across M10K write.
reg        w_valid_r;
reg [31:0] w_addr_r;
reg [31:0] w_data_r;
reg  [3:0] w_be_r;
reg        w_uncache_r;
reg        w_is_vga_r;
reg        w_protect_r;
reg        w_snoop_cfl_r;
reg        l_valid_r;
reg        l_is_vga_r;
reg        prev_w_dwr_r;
reg [29:0] l_addr_dw_r;
reg [31:0] l_data_r;
reg  [3:0] l_be_r;
reg        wr_ready_r;
(* preserve *) reg wr_ready_cpu_r;

// Write-through store queue (16-entry MLAB: {is_vga(1), addr_dw(30), be(4), data(32)}).
(* ramstyle = "MLAB, no_rw_check" *) reg [66:0] storeq_mem [0:STOREQ_DEPTH-1];
reg [STOREQ_IDX_BITS-1:0] storeq_head;
reg [STOREQ_IDX_BITS-1:0] storeq_tail;
reg [STOREQ_CNT_BITS-1:0] storeq_count;
reg [STOREQ_CNT_BITS-1:0] storeq_vga_cnt;
// Flip-flop shadow of the newest store-queue entry so same-dword coalescing
// never indexes the queue arrays or puts queue muxes onto ready/room cones.
reg        sq_last_mergeable_r;
reg [29:0] sq_last_addr_r;
reg [31:0] sq_last_data_r;
reg  [3:0] sq_last_be_r;

wire [66:0] sq_tail_entry = storeq_mem[storeq_tail];
wire        sq_tail_vga   = sq_tail_entry[66];
wire [29:0] sq_tail_addr  = sq_tail_entry[65:36];
wire  [3:0] sq_tail_be    = sq_tail_entry[35:32];
wire [31:0] sq_tail_data  = sq_tail_entry[31:0];

wire storeq_empty = (storeq_count == {STOREQ_CNT_BITS{1'b0}});
wire wr_drain_valid;
wire storeq_draining /* verilator public_flat_rd */ = wr_drain_valid;
// Device transactions are serializing.  The memory fabric uses this status to
// keep I/O and other direct accesses behind every older posted store.
assign stores_drained     = storeq_empty && !(w_valid_r && !w_protect_r);
assign vga_stores_drained = (storeq_vga_cnt == {STOREQ_CNT_BITS{1'b0}}) && !(w_valid_r && !w_protect_r && w_is_vga_r);

// Cache FSM.
localparam [2:0] S_RESET_INIT  = 3'd0;
localparam [2:0] S_IDLE        = 3'd1;
localparam [2:0] S_LOOKUP      = 3'd2;
localparam [2:0] S_FILL        = 3'd3;
localparam [2:0] S_BYPASS_WAIT = 3'd4;

reg [2:0] state;
reg [EFF_SET_BITS-1:0] init_set;
reg [EFF_SET_BITS-1:0] snoop_set_r;
reg snoop_valid_r;
reg [WORD_OFFSET_BITS-1:0] fill_count;
wire [WORD_OFFSET_BITS-1:0]  fill_target_word  = req_word_r;
wire [QWORD_OFFSET_BITS-1:0] fill_target_qword = req_word_r[WORD_OFFSET_BITS-1:1];
wire [QWORD_OFFSET_BITS-1:0] fill_qword        = fill_count[WORD_OFFSET_BITS-1:1];
wire [EFF_SET_BITS-1:0]      fill_set          = req_set_r;
wire [TAG_BITS-1:0]          fill_tag          = req_tag_r;
reg [1:0] fill_way;
reg [2:0] fill_plru_r;
reg fill_requested;
reg fill_target_returned;
reg fill_direct_r;          // the fill answers vipt_fill_resp, not the CPU port
reg fill_resp_valid_r;
reg probe_in_fill_r;        // the resolving probe preread during a fill

// Memory-side read request (derived directly from frozen req_addr_r/req_be_r in S_FILL / S_BYPASS_WAIT;
// writes stream directly from storeq[storeq_tail] into bus_unit at 1.00 store/clock).
reg        mem_valid_r;
wire [31:0] fill_mem_addr_w = LINE_WRAP ? {req_addr_r[31:LINE_OFFSET_BITS], fill_target_qword, 3'b000}
                                        : {req_addr_r[31:LINE_OFFSET_BITS], {LINE_OFFSET_BITS{1'b0}}};
wire [31:0] rd_mem_addr_w   = (state == S_BYPASS_WAIT) ? req_addr_r : fill_mem_addr_w;
wire  [3:0] rd_mem_be_w     = (state == S_BYPASS_WAIT) ? req_be_r   : 4'hF;
wire  [7:0] rd_mem_burst_w  = (state == S_BYPASS_WAIT) ? 8'd1       : 8'(LINE_BYTES / 4);

assign mem_valid      = mem_valid_r || wr_drain_valid;
assign mem_write      = !mem_valid_r;
assign mem_addr       = mem_valid_r ? rd_mem_addr_w  : {sq_tail_addr, 2'b00};
assign mem_din        = sq_tail_data;
assign mem_be         = mem_valid_r ? rd_mem_be_w    : sq_tail_be;
assign mem_burstcount = mem_valid_r ? rd_mem_burst_w : 8'd1;

reg [31:0] dout_r;
reg resp_valid_r;
reg ready_r;
reg fill_store_ok_r;

assign cpu_ready         = ready_r;
assign cpu_wr_ready      = wr_ready_cpu_r;
assign cpu_fill_store_ok = fill_store_ok_r;
assign store_patch_addr  = w_addr_r;
assign store_patch_data  = w_data_r;
assign store_patch_be    = w_be_r;
assign store_patch_valid = w_valid_r && !w_protect_r;

function automatic [31:0] be_mask(input [3:0] be_in);
begin
    be_mask = {{8{be_in[3]}}, {8{be_in[2]}}, {8{be_in[1]}}, {8{be_in[0]}}};
end
endfunction

function automatic [31:0] merge32(input [31:0] old_data, input [31:0] new_data, input [3:0] be_in);
    automatic reg [31:0] mask;
begin
    mask = be_mask(be_in);
    merge32 = (old_data & ~mask) | (new_data & mask);
end
endfunction

function automatic [127:0] forward_storeq_line_slot(
    input [127:0] value,
    input         slot_live,
    input  [29:0] slot_addr,
    input  [31:0] slot_data,
    input   [3:0] slot_be,
    input  [27:0] line_addr
);
    automatic reg [127:0] result;
begin
    result = value;
    if (slot_live && slot_addr[29:2] == line_addr)
        result[{slot_addr[1:0], 5'b0} +: 32] =
            merge32(result[{slot_addr[1:0], 5'b0} +: 32], slot_data, slot_be);
    forward_storeq_line_slot = result;
end
endfunction

function automatic [31:0] forward_storeq_slot(
    input [31:0] value,
    input        slot_live,
    input [29:0] slot_addr,
    input [31:0] slot_data,
    input  [3:0] slot_be,
    input [29:0] addr_dw
);
begin
    forward_storeq_slot = (slot_live && slot_addr == addr_dw) ?
                          merge32(value, slot_data, slot_be) : value;
end
endfunction

function automatic [STOREQ_IDX_BITS-1:0] storeq_next_idx(input [STOREQ_IDX_BITS-1:0] idx);
begin
    storeq_next_idx = (idx == STOREQ_LAST_IDX) ? {STOREQ_IDX_BITS{1'b0}} : (idx + 1'b1);
end
endfunction

// Slot holding the k-th oldest entry.
function automatic [STOREQ_IDX_BITS-1:0] storeq_age_idx(
    input [STOREQ_IDX_BITS-1:0] tail, input integer k);
    integer i;
begin
    i = tail + k;
    storeq_age_idx = STOREQ_IDX_BITS'((i >= STOREQ_DEPTH) ? i - STOREQ_DEPTH : i);
end
endfunction

function automatic [STOREQ_IDX_BITS-1:0] storeq_prev_idx(input [STOREQ_IDX_BITS-1:0] idx);
begin
    storeq_prev_idx = (idx == {STOREQ_IDX_BITS{1'b0}}) ? STOREQ_LAST_IDX : (idx - 1'b1);
end
endfunction

function automatic [1:0] way_encode(input [3:0] hit_vec);
begin
    way_encode = hit_vec[0] ? 2'd0 :
                 hit_vec[1] ? 2'd1 :
                 hit_vec[2] ? 2'd2 : 2'd3;
end
endfunction

function automatic [31:0] way_data_mux(
    input [1:0] way,
    input [31:0] data0,
    input [31:0] data1,
    input [31:0] data2,
    input [31:0] data3
);
begin
    case (way)
        2'd0: way_data_mux = data0;
        2'd1: way_data_mux = data1;
        2'd2: way_data_mux = data2;
        default: way_data_mux = data3;
    endcase
end
endfunction

function automatic [2:0] plru_update(input [2:0] plru, input [1:0] way);
begin
    case (way)
        2'd0: plru_update = {plru[2], 1'b1, 1'b1};
        2'd1: plru_update = {plru[2], 1'b0, 1'b1};
        2'd2: plru_update = {1'b1, plru[1], 1'b0};
        default: plru_update = {1'b0, plru[1], 1'b0};
    endcase
end
endfunction

function automatic [1:0] plru_victim(input [2:0] plru);
begin
    if (!plru[0])
        plru_victim = plru[1] ? 2'd1 : 2'd0;
    else
        plru_victim = plru[2] ? 2'd3 : 2'd2;
end
endfunction

wire [3:0] lookup_hit_vec = rd_snoop_cfl_r ? 4'h0 : {
    rd_valid3_r && (rd_tag3_r == req_tag_r),
    rd_valid2_r && (rd_tag2_r == req_tag_r),
    rd_valid1_r && (rd_tag1_r == req_tag_r),
    rd_valid0_r && (rd_tag0_r == req_tag_r)
};
wire lookup_hit = |lookup_hit_vec;
wire [1:0] lookup_way = way_encode(lookup_hit_vec);
wire [31:0] lookup_even_data = way_data_mux(lookup_way, rd_data0_e_r, rd_data1_e_r, rd_data2_e_r, rd_data3_e_r);
wire [31:0] lookup_odd_data  = way_data_mux(lookup_way, rd_data0_o_r, rd_data1_o_r, rd_data2_o_r, rd_data3_o_r);
wire [31:0] lookup_way_ram_data = req_word_r[0] ? lookup_odd_data : lookup_even_data;
wire [31:0] lookup_way_data = lookup_way_ram_data;
wire [TAG_BITS-1:0] vipt_resolve_tag =
    vipt_resolve_phys_addr[TAG_MSB:TAG_LSB];
// Pure-FF fill-probe mask evaluated on preread cycle (vipt_probe_set is pure-FF in z486x;
// deletes Equal11 set comparator off vipt_hit_vec -> e_ld_hit_gate -> ex_state -2.20ns!).
reg  [3:0]          fill_probe_way_mask_r;
wire [3:0]          fill_probe_mask_eff = fill_probe_way_mask_r;
wire [19:0] vipt_tag_xor [0:3];
assign vipt_tag_xor[0] = rd_tag0_r ^ vipt_resolve_tag;
assign vipt_tag_xor[1] = rd_tag1_r ^ vipt_resolve_tag;
assign vipt_tag_xor[2] = rd_tag2_r ^ vipt_resolve_tag;
assign vipt_tag_xor[3] = rd_tag3_r ^ vipt_resolve_tag;
(* keep *) wire [3:0] vh_a;
(* keep *) wire [3:0] vh_b;
genvar vw;
generate
    for (vw = 0; vw < 4; vw++) begin : gen_vipt_hit_cmp
        wire v_way_w = (vw == 0) ? rd_valid0_r :
                       (vw == 1) ? rd_valid1_r :
                       (vw == 2) ? rd_valid2_r : rd_valid3_r;
        (* keep *) wire [4:0] veq5 = {
            (vipt_tag_xor[vw][19:17] == 3'd0),
            (vipt_tag_xor[vw][16:14] == 3'd0),
            (vipt_tag_xor[vw][13:11] == 3'd0),
            (vipt_tag_xor[vw][10:8]  == 3'd0),
            (vipt_tag_xor[vw][7:5]   == 3'd0)
        };
        (* keep *) wire vhi_a = (vipt_tag_xor[vw][4:2] == 3'd0);
        (* keep *) wire vhi_b = !fill_probe_way_mask_r[vw] && v_way_w && (vipt_tag_xor[vw][1:0] == 2'd0);
        assign vh_a[vw]         = &veq5[3:0];
        assign vh_b[vw]         = veq5[4] && vhi_a && vhi_b;
    end
endgenerate
// Pre-align all 4 ways by pure-FF page offset [2:0] IN PARALLEL with TLB & 20-bit tag compare
// (cuts 2 LUTs + ~3.5 ns IC after vipt_hit_vec on the vipt_tlb_w0 -> mem_val_r critical path!).
function automatic [31:0] align_way_data(
    input [31:0] even_d,
    input [31:0] odd_d,
    input  [2:0] off3
);
    logic [31:0] lo_d;
    logic [23:0] hi_d;
begin
    lo_d = off3[2] ? odd_d        : even_d;
    hi_d = off3[2] ? even_d[23:0] : odd_d[23:0];
    case (off3[1:0])
        2'd0:    align_way_data = lo_d;
        2'd1:    align_way_data = {hi_d[7:0],  lo_d[31:8]};
        2'd2:    align_way_data = {hi_d[15:0], lo_d[31:16]};
        default: align_way_data = {hi_d[23:0], lo_d[31:24]};
    endcase
end
endfunction
(* keep *) wire [31:0] vipt_aln_w0 = align_way_data(rd_data0_e_r, rd_data0_o_r, vipt_resolve_phys_addr[2:0]);
(* keep *) wire [31:0] vipt_aln_w1 = align_way_data(rd_data1_e_r, rd_data1_o_r, vipt_resolve_phys_addr[2:0]);
(* keep *) wire [31:0] vipt_aln_w2 = align_way_data(rd_data2_e_r, rd_data2_o_r, vipt_resolve_phys_addr[2:0]);
(* keep *) wire [31:0] vipt_aln_w3 = align_way_data(rd_data3_e_r, rd_data3_o_r, vipt_resolve_phys_addr[2:0]);
// Exact 6-input 1-LUT way-pair data merge directly from {vh_a, vh_b} with vh_a on Cyclone V's
// fastest LUT6 pins (dataf=0.08ns, datae=0.22ns). .dont_touch("on") locks the atom directly
// (NO (* keep *) on the output wire -> deletes 128 dummy buffer LUTs / -0.84ns & -64 ALMs!).
wire [31:0] vipt_d01;
wire [31:0] vipt_d23;
(* keep *) wire [31:0] vipt_hi_w0 = vipt_resolve_phys_addr[2] ? rd_data0_e_r : rd_data0_o_r;
(* keep *) wire [31:0] vipt_hi_w1 = vipt_resolve_phys_addr[2] ? rd_data1_e_r : rd_data1_o_r;
(* keep *) wire [31:0] vipt_hi_w2 = vipt_resolve_phys_addr[2] ? rd_data2_e_r : rd_data2_o_r;
(* keep *) wire [31:0] vipt_hi_w3 = vipt_resolve_phys_addr[2] ? rd_data3_e_r : rd_data3_o_r;
wire [31:0] vipt_hi_d01;
wire [31:0] vipt_hi_d23;
`ifdef Z486_ALTERA
genvar vd_b;
generate
    for (vd_b = 0; vd_b < 32; vd_b++) begin : gen_vipt_d_lut6
        // F = (dataf & datad & datab) | (datae & datac & dataa) -> 64'hECA0_CC00_A0A0_0000
        cyclonev_lcell_comb #(
            .lut_mask(64'hECA0CC00A0A00000),
            .dont_touch("on")
        ) u_vipt_d01 (
            .dataa(vipt_aln_w1[vd_b]),
            .datab(vipt_aln_w0[vd_b]),
            .datac(vh_b[1]),
            .datad(vh_b[0]),
            .datae(vh_a[1]),
            .dataf(vh_a[0]),
            .combout(vipt_d01[vd_b])
        );
        cyclonev_lcell_comb #(
            .lut_mask(64'hECA0CC00A0A00000),
            .dont_touch("on")
        ) u_vipt_d23 (
            .dataa(vipt_aln_w3[vd_b]),
            .datab(vipt_aln_w2[vd_b]),
            .datac(vh_b[3]),
            .datad(vh_b[2]),
            .datae(vh_a[3]),
            .dataf(vh_a[2]),
            .combout(vipt_d23[vd_b])
        );
        cyclonev_lcell_comb #(
            .lut_mask(64'hECA0CC00A0A00000),
            .dont_touch("on")
        ) u_vipt_hi_d01 (
            .dataa(vipt_hi_w1[vd_b]),
            .datab(vipt_hi_w0[vd_b]),
            .datac(vh_b[1]),
            .datad(vh_b[0]),
            .datae(vh_a[1]),
            .dataf(vh_a[0]),
            .combout(vipt_hi_d01[vd_b])
        );
        cyclonev_lcell_comb #(
            .lut_mask(64'hECA0CC00A0A00000),
            .dont_touch("on")
        ) u_vipt_hi_d23 (
            .dataa(vipt_hi_w3[vd_b]),
            .datab(vipt_hi_w2[vd_b]),
            .datac(vh_b[3]),
            .datad(vh_b[2]),
            .datae(vh_a[3]),
            .dataf(vh_a[2]),
            .combout(vipt_hi_d23[vd_b])
        );
    end
endgenerate
`else
assign vipt_d01    = ({32{vh_a[0] && vh_b[0]}} & vipt_aln_w0) | ({32{vh_a[1] && vh_b[1]}} & vipt_aln_w1);
assign vipt_d23    = ({32{vh_a[2] && vh_b[2]}} & vipt_aln_w2) | ({32{vh_a[3] && vh_b[3]}} & vipt_aln_w3);
assign vipt_hi_d01 = ({32{vh_a[0] && vh_b[0]}} & vipt_hi_w0)  | ({32{vh_a[1] && vh_b[1]}} & vipt_hi_w1);
assign vipt_hi_d23 = ({32{vh_a[2] && vh_b[2]}} & vipt_hi_w2)  | ({32{vh_a[3] && vh_b[3]}} & vipt_hi_w3);
`endif
assign vipt_resolve_data_hi = vipt_hi_d01 | vipt_hi_d23;
(* keep *) wire vipt_any_hit_p01 = (vh_a[0] && vh_b[0]) || (vh_a[1] && vh_b[1]);
(* keep *) wire vipt_any_hit_p23 = (vh_a[2] && vh_b[2]) || (vh_a[3] && vh_b[3]);
(* keep *) wire vipt_any_hit_k   = vipt_any_hit_p01 || vipt_any_hit_p23;
// Full-cover {W, L} store-to-load forwarding + 1-cycle VIPT retry on partial overlap:
// Uses ONE 32-bit byte shifter, ONE 20-bit PFN alias check, and a single 4-LUT merge into
// vipt_d01 | vipt_d23 (saves ~90 ALMs vs 3-way byte merge & cuts ~2.5ns off S01 #2 / S03 #1!).
wire vipt_is_xdw      = (vipt_resolve_be == 4'h0);
wire vipt_w_off_match = !vipt_is_xdw && w_valid_r && !w_protect_r && !w_is_vga_r &&
                        (w_addr_r[11:2] == vipt_resolve_phys_addr[11:2]);
wire vipt_l_off_match = !vipt_is_xdw && l_valid_r && !l_is_vga_r &&
                        (l_addr_dw_r[9:0] == vipt_resolve_phys_addr[11:2]);
wire vipt_w_cov_ok    = ((vipt_resolve_be & ~w_be_r) == 4'h0);
wire vipt_l_cov_ok    = ((vipt_resolve_be & ~l_be_r) == 4'h0);
wire vipt_w_full      = vipt_w_off_match && vipt_w_cov_ok;
wire vipt_l_full      = !vipt_w_off_match && vipt_l_off_match && vipt_l_cov_ok;
wire vipt_wl_partial  = (vipt_w_off_match && !vipt_w_cov_ok) ||
                        (!vipt_w_off_match && vipt_l_off_match && !vipt_l_cov_ok);
(* keep *) wire vipt_stlf_hit_k = vipt_w_full || vipt_l_full;
// Parallel 2-LUT 20-bit PFN alias comparators (off the serial vipt_w_off_match chain -> kills -0.670ns S03 / -0.629ns S04!)
wire [19:0] vipt_w_pfn_xor = w_addr_r[31:12]    ^ vipt_resolve_phys_addr[31:12];
wire [19:0] vipt_l_pfn_xor = l_addr_dw_r[29:10] ^ vipt_resolve_phys_addr[31:12];
(* keep *) wire [6:0] vipt_w_pfn_nz7 = {
    |vipt_w_pfn_xor[19:18], |vipt_w_pfn_xor[17:15], |vipt_w_pfn_xor[14:12],
    |vipt_w_pfn_xor[11:9],  |vipt_w_pfn_xor[8:6],   |vipt_w_pfn_xor[5:3],
    |vipt_w_pfn_xor[2:0]
};
(* keep *) wire [6:0] vipt_l_pfn_nz7 = {
    |vipt_l_pfn_xor[19:18], |vipt_l_pfn_xor[17:15], |vipt_l_pfn_xor[14:12],
    |vipt_l_pfn_xor[11:9],  |vipt_l_pfn_xor[8:6],   |vipt_l_pfn_xor[5:3],
    |vipt_l_pfn_xor[2:0]
};
(* keep *) wire vipt_w_pfn_neq_k = |vipt_w_pfn_nz7;
(* keep *) wire vipt_l_pfn_neq_k = |vipt_l_pfn_nz7;
wire vipt_fwd_alias   = (vipt_w_full && vipt_w_pfn_neq_k) ||
                        (vipt_l_full && vipt_l_pfn_neq_k);
(* keep *) wire vipt_non_dev_k = (vipt_resolve_phys_addr[31:17] != 15'h5) &&
                                 (vipt_resolve_phys_addr[31:22] != 10'h03E);
wire [31:0] vipt_stlf_raw = vipt_w_off_match ? w_data_r : l_data_r;
(* keep *) wire [31:0] vipt_stlf_data_k = vipt_stlf_raw >> {vipt_resolve_phys_addr[1:0], 3'b000};
wire [BRAM_ADDR_BITS-1:0] vipt_dw0_bram = vipt_resolve_phys_addr[LINE_OFFSET_BITS+EFF_SET_BITS-1:BYTE_OFFSET_BITS];
wire vipt_xdw_hazard  = vipt_is_xdw && ((w_valid_r && !w_protect_r && !w_is_vga_r) || (l_valid_r && !l_is_vga_r) || prev_w_dwr_r);
wire vipt_rw_hazard   = (prev_w_dwr_r && !vipt_stlf_hit_k &&
                         (l_addr_dw_r[BRAM_ADDR_BITS-1:0] == vipt_dw0_bram)) || vipt_xdw_hazard;
wire lookup_rw_hazard = prev_w_dwr_r &&
                        (l_addr_dw_r[BRAM_ADDR_BITS-1:0] == {req_set_r, req_word_r});
wire lookup_reread = (state == S_LOOKUP) && !req_uncacheable_r && lookup_rw_hazard;
(* keep *) wire vipt_hit_qual_a_k = vipt_resolve_valid && cache_enable &&
                                    !shared_resolve && !vipt_wl_partial && !vipt_rw_hazard && vipt_non_dev_k;
assign vipt_resolve_data      = vipt_stlf_hit_k ? vipt_stlf_data_k : (vipt_d01 | vipt_d23);
assign vipt_resolve_d01       = vipt_d01;
assign vipt_resolve_d23       = vipt_d23;
assign vipt_resolve_stlf_hit  = vipt_stlf_hit_k;
assign vipt_resolve_stlf_data = vipt_stlf_data_k;
assign vipt_resolve_hit = vipt_hit_qual_a_k && !vipt_fwd_alias && (vipt_stlf_hit_k || vipt_any_hit_p01 || vipt_any_hit_p23);
// Pure-FF Stage-E legacy/REP VIPT hit check (uses e_vipt_phys_addr directly; ZERO fast_tlb / m_tlb_vpn_r!)
wire [TAG_BITS-1:0] e_vipt_tag = e_vipt_phys_addr[TAG_MSB:TAG_LSB];
wire e_vipt_tag_hit0 = !fill_probe_way_mask_r[0] && rd_valid0_r && (rd_tag0_r == e_vipt_tag);
wire e_vipt_tag_hit1 = !fill_probe_way_mask_r[1] && rd_valid1_r && (rd_tag1_r == e_vipt_tag);
wire e_vipt_tag_hit2 = !fill_probe_way_mask_r[2] && rd_valid2_r && (rd_tag2_r == e_vipt_tag);
wire e_vipt_tag_hit3 = !fill_probe_way_mask_r[3] && rd_valid3_r && (rd_tag3_r == e_vipt_tag);
wire e_vipt_shared   = ENABLE_SHARED_MAILBOX && (e_vipt_phys_addr[31:13] == 19'h67);
wire e_vipt_non_dev  = (e_vipt_phys_addr[31:17] != 15'h5) && (e_vipt_phys_addr[31:22] != 10'h03E);
wire e_vipt_is_xdw   = (e_vipt_be == 4'h0);
wire e_vipt_wl_haz   = (w_valid_r && !w_protect_r && !w_is_vga_r &&
                        (e_vipt_is_xdw || (w_addr_r[11:2] == e_vipt_phys_addr[11:2]))) ||
                       (l_valid_r && !l_is_vga_r &&
                        (e_vipt_is_xdw || (l_addr_dw_r[9:0] == e_vipt_phys_addr[11:2]))) ||
                       (prev_w_dwr_r &&
                        (e_vipt_is_xdw || (l_addr_dw_r[BRAM_ADDR_BITS-1:0] == e_vipt_phys_addr[LINE_OFFSET_BITS+EFF_SET_BITS-1:BYTE_OFFSET_BITS])));
assign e_vipt_hit   = e_vipt_valid && cache_enable && !e_vipt_shared && !e_vipt_wl_haz && e_vipt_non_dev &&
                      (e_vipt_tag_hit0 || e_vipt_tag_hit1 || e_vipt_tag_hit2 || e_vipt_tag_hit3);
assign e_vipt_retry = e_vipt_valid && cache_enable && !e_vipt_shared && e_vipt_non_dev && e_vipt_wl_haz;
// Pure-FF transient {W, L} partial/BRAM-RW retry pulse (ZERO PFN-alias / M10K tag dependence!)
assign vipt_resolve_retry = vipt_resolve_valid && cache_enable &&
                            !shared_resolve && vipt_non_dev_k &&
                            (vipt_wl_partial || vipt_rw_hazard);
// Fill straight from a direct-load probe miss: the probe's preread holds the
// set's tags and PLRU and its translation is final, so the line is requested
// without a CPU-port request and its second lookup. A probe that preread
// during a fill may miss a line that fill has just installed, so it takes
// the CPU port, whose lookup sees the installed tag.
wire vipt_fill_start_now = vipt_resolve_valid && vipt_resolve_fill && cache_enable &&
                           !shared_resolve && !vipt_wl_partial && !vipt_fwd_alias &&
                           storeq_empty && !w_valid_r &&
                           vipt_non_dev_k &&
                           !vipt_any_hit_k && !probe_in_fill_r &&
                           (state == S_IDLE) && ready_r && !cpu_valid;
assign vipt_fill_start = vipt_fill_start_now;
assign vipt_fill_resp_valid = fill_resp_valid_r;
assign vipt_fill_resp_data = dout_r;
wire ready_when_idle = !reset;
wire accept_rd = cpu_valid && !cpu_write && ready_r && (state == S_IDLE) && !reset;
wire accept_wr = cpu_valid && cpu_write && wr_ready_r;
wire [29:0] req_addr_dw = req_addr_r[31:2];
// The fill's last beat: wrapping qword (64b beats) or dword (32b legacy beats).
wire fill_last_qword  = LINE_WRAP ? ((fill_qword + 1'b1) == fill_target_qword)
                                  : (&fill_qword);
wire fill_last_word32 = LINE_WRAP ? ((fill_count + 1'b1) == {fill_target_qword, 1'b0})
                                  : (&fill_count);
logic [31:0] lookup_forward_data;
logic [31:0] bypass_forward_data;
wire lookup_read_hit_now = (state == S_LOOKUP) && req_valid_r &&
                           !req_uncacheable_r && !lookup_rw_hazard && lookup_hit;

// Register cold CPU-port S_LOOKUP hits into dout_r/resp_valid_r (severs lookup_hit_vec from bus_unit -> mmu|ardata_r!)
assign cpu_dout = dout_r;
assign cpu_resp_valid = resp_valid_r;

// Uncacheable reads cannot bypass posted stores.  Besides preserving normal
// memory ordering, VGA reads depend on all earlier planar writes being visible.
// Keep draining while such a read waits, then reserve the memory port once the
// queue is empty.
// A probe resolving this cycle may start a line fill (vipt_fill_start): keep
// the memory port free for it rather than posting a store ahead of the read,
// unless the store queue is full.
wire drain_block_state = (state == S_RESET_INIT) || (state == S_FILL) ||
                         (state == S_BYPASS_WAIT) ||
                         ((state == S_LOOKUP) && (req_uncacheable_r || !lookup_hit) && storeq_empty);
assign wr_drain_valid = !mem_valid_r && !storeq_empty && !drain_block_state;
wire   wr_drain_pop   = wr_drain_valid && mem_ready;

wire [STOREQ_IDX_BITS-1:0] storeq_prev = storeq_prev_idx(storeq_head);
wire storeq_only_one = (storeq_count == STOREQ_CNT_BITS'(1));
// Coalesce into storeq_prev whenever storeq_prev is not actively presented to
// bus_unit on wr_drain_valid (either count >= 2 or !wr_drain_valid).
wire w_has_store = w_valid_r && !w_protect_r;
wire w_merge_ok  = sq_last_mergeable_r && (!storeq_only_one || !wr_drain_valid) &&
                   (sq_last_addr_r == w_addr_r[31:2]) && !w_uncache_r;
wire w_push_new  = w_has_store && !w_merge_ok;
wire [STOREQ_CNT_BITS-1:0] storeq_count_next =
    storeq_count + {{(STOREQ_CNT_BITS-1){1'b0}}, w_push_new}
                 - {{(STOREQ_CNT_BITS-1){1'b0}}, wr_drain_pop};
wire [STOREQ_CNT_BITS-1:0] storeq_vga_cnt_next =
    storeq_vga_cnt + {{(STOREQ_CNT_BITS-1){1'b0}}, (w_push_new && w_is_vga_r)}
                   - {{(STOREQ_CNT_BITS-1){1'b0}}, (wr_drain_pop && sq_tail_vga)};
// Pure-internal registered capacity check (zero mem_ready / bus_unit ext_addr_r dependency ->
// kills ext_addr_r -> wr_ready_cpu_r -1.34ns S1 / -0.69ns S5!):
wire [STOREQ_CNT_BITS-1:0] storeq_count_push_only =
    storeq_count + {{(STOREQ_CNT_BITS-1){1'b0}}, w_push_new};
wire wr_room_next = wr_ready_r
                  ? (storeq_count_push_only <= STOREQ_CNT_BITS'(STOREQ_DEPTH - 2))
                  : (storeq_count_push_only <= STOREQ_CNT_BITS'(STOREQ_DEPTH - 1));
wire wr_ready_when_idle = !reset && wr_room_next && !store_patch_busy;

// S_FILL and S_BYPASS_WAIT drain storeq before issuing memory reads, and S_LOOKUP hits
// see all prior cached stores already committed into L1D RAM (modulo lookup_rw_hazard).
assign lookup_forward_data   = lookup_way_data;
assign bypass_forward_data   = mem_dout;

// Preread runs on every ready idle cycle, with no cpu_valid/TLB gating: when
// no request is accepted the preread results are garbage that S_LOOKUP never
// sees (it is only entered on accept_cpu).  This keeps the TLB-hit cone off
// the wide rd_*_r register enables.
wire idle_preread = (state == S_IDLE) && ready_r;
wire fill_probe_open = (state == S_FILL) && fill_target_returned;
// Pure-FF VIPT probe ready (severs 119-fanout state.S_FILL from ag_to_e_fire -> ex_dec_r!)
assign vipt_probe_ready = ready_r || fill_target_returned;
wire vipt_probe_fire = vipt_probe_valid &&
                       vipt_probe_ready &&
                       !cpu_preread_priority;
assign vipt_probe_accepted        = vipt_probe_fire;
assign vipt_probe_direct_accepted = vipt_probe_fire;
(* keep *) wire                     l1_use_vipt_pr_k   = !lookup_reread && vipt_probe_fire;
(* keep *) wire [EFF_SET_BITS-1:0]  l1_non_vipt_set_k  = lookup_reread ? req_set_r  : cpu_preread_set;
wire [WORD_OFFSET_BITS-1:0]         l1_non_vipt_word_w = lookup_reread ? req_word_r : cpu_preread_word;
(* keep *) wire [QWORD_OFFSET_BITS-1:0] l1_non_vipt_even_q_k =
    l1_non_vipt_word_w[WORD_OFFSET_BITS-1:1] + {{(QWORD_OFFSET_BITS-1){1'b0}}, l1_non_vipt_word_w[0]};
(* keep *) wire [QWORD_OFFSET_BITS-1:0] l1_non_vipt_odd_q_k =
    l1_non_vipt_word_w[WORD_OFFSET_BITS-1:1];
wire [EFF_SET_BITS-1:0]     preread_set  = l1_use_vipt_pr_k ? vipt_probe_set  : l1_non_vipt_set_k;
wire [WORD_OFFSET_BITS-1:0] preread_word = l1_use_vipt_pr_k ? vipt_probe_word : l1_non_vipt_word_w;
wire [QWORD_OFFSET_BITS-1:0] pr_even_q;
generate
    if (WORD_OFFSET_BITS == 4) begin : gen_pr_even_q4
        // Explicit 1-LUT-per-bit carryless mux+increment (replaces 4-6 serial LUTs Add7 = -4.0ns!)
        assign pr_even_q[0] = l1_use_vipt_pr_k ? (vipt_probe_word[1] ^ vipt_probe_word[0])
                                               : l1_non_vipt_even_q_k[0];
        assign pr_even_q[1] = l1_use_vipt_pr_k ? (vipt_probe_word[2] ^ (vipt_probe_word[1] & vipt_probe_word[0]))
                                               : l1_non_vipt_even_q_k[1];
        assign pr_even_q[2] = l1_use_vipt_pr_k ? (vipt_probe_word[3] ^ (vipt_probe_word[2] & vipt_probe_word[1] & vipt_probe_word[0]))
                                               : l1_non_vipt_even_q_k[2];
    end else begin : gen_pr_even_q_gen
        assign pr_even_q = l1_use_vipt_pr_k
                         ? (vipt_probe_word[WORD_OFFSET_BITS-1:1] + {{(QWORD_OFFSET_BITS-1){1'b0}}, vipt_probe_word[0]})
                         : l1_non_vipt_even_q_k;
    end
endgenerate
wire [QWORD_OFFSET_BITS-1:0] pr_odd_q = l1_use_vipt_pr_k ? vipt_probe_word[WORD_OFFSET_BITS-1:1] : l1_non_vipt_odd_q_k;
wire [BANK_ADDR_BITS-1:0] preread_even_addr = {preread_set, pr_even_q};
wire [BANK_ADDR_BITS-1:0] preread_odd_addr  = {preread_set, pr_odd_q};
// Split M10K portbaddr drivers into way-pairs (cuts fanout 8-21 -> 2-4 per M10K column!)
(* keep *) wire [EFF_SET_BITS-1:0]   preread_set_01       = preread_set;
(* keep *) wire [EFF_SET_BITS-1:0]   preread_set_23       = preread_set;
(* keep *) wire [BANK_ADDR_BITS-1:0] preread_even_addr_01 = preread_even_addr;
(* keep *) wire [BANK_ADDR_BITS-1:0] preread_even_addr_23 = preread_even_addr;
(* keep *) wire [BANK_ADDR_BITS-1:0] preread_odd_addr_01  = preread_odd_addr;
(* keep *) wire [BANK_ADDR_BITS-1:0] preread_odd_addr_23  = preread_odd_addr;

// W-stage store tag check (from Read Port 1 st_tag_way0..3) and native
// byte-enabled L1D data RAM Write Port B.
wire [TAG_BITS-1:0]         w_tag       = w_addr_r[TAG_MSB:TAG_LSB];
wire [EFF_SET_BITS-1:0]     w_set       = w_addr_r[SET_MSB:SET_LSB];
wire [WORD_OFFSET_BITS-1:0] w_word      = w_addr_r[LINE_OFFSET_BITS-1:BYTE_OFFSET_BITS];
wire [BRAM_ADDR_BITS-1:0]   w_bram_addr = {w_set, w_word};
wire w_snoop_hit = w_snoop_cfl_r || (snoop_valid_r && (snoop_set_r == w_set));
wire [3:0] w_hit_vec = w_snoop_hit ? 4'h0 : {
    st_rd_tag_entry3_r[TAG_VALID_BIT] && (st_rd_tag_entry3_r[TAG_BITS-1:0] == w_tag),
    st_rd_tag_entry2_r[TAG_VALID_BIT] && (st_rd_tag_entry2_r[TAG_BITS-1:0] == w_tag),
    st_rd_tag_entry1_r[TAG_VALID_BIT] && (st_rd_tag_entry1_r[TAG_BITS-1:0] == w_tag),
    st_rd_tag_entry0_r[TAG_VALID_BIT] && (st_rd_tag_entry0_r[TAG_BITS-1:0] == w_tag)
};
wire       w_hit        = |w_hit_vec;
wire [1:0] w_hit_way    = way_encode(w_hit_vec);
// A store that hits patches the line even while cache_enable is 0, keeping L1D coherent.
wire       w_data_write = w_valid_r && !w_protect_r && !w_is_vga_r && w_hit;
wire       fill64_write = (state == S_FILL) && mem_line_resp_valid;
wire       fill32_write = (state == S_FILL) && !mem_line_resp_valid && mem_resp_valid;
wire       data_fill_write = fill64_write || fill32_write;
wire [1:0] data_write_way  = w_data_write ? w_hit_way : fill_way;
wire [3:0] data_write_be   = w_data_write ? w_be_r    : 4'hF;
wire       data_write_en   = w_data_write || data_fill_write;
wire [3:0] way0_we = (data_write_en && (data_write_way == 2'd0)) ? data_write_be : 4'h0;
wire [3:0] way1_we = (data_write_en && (data_write_way == 2'd1)) ? data_write_be : 4'h0;
wire [3:0] way2_we = (data_write_en && (data_write_way == 2'd2)) ? data_write_be : 4'h0;
wire [3:0] way3_we = (data_write_en && (data_write_way == 2'd3)) ? data_write_be : 4'h0;
wire [BRAM_ADDR_BITS-1:0] data_write_addr      = w_data_write ? w_bram_addr : {fill_set, fill_count};
wire [BANK_ADDR_BITS-1:0] data_write_bank_addr = data_write_addr[BRAM_ADDR_BITS-1:1];
wire                      data_write_is_odd    = data_write_addr[0];
wire [3:0] way0_e_we = (fill64_write || !data_write_is_odd) ? way0_we : 4'h0;
wire [3:0] way1_e_we = (fill64_write || !data_write_is_odd) ? way1_we : 4'h0;
wire [3:0] way2_e_we = (fill64_write || !data_write_is_odd) ? way2_we : 4'h0;
wire [3:0] way3_e_we = (fill64_write || !data_write_is_odd) ? way3_we : 4'h0;
wire [3:0] way0_o_we = (fill64_write ||  data_write_is_odd) ? way0_we : 4'h0;
wire [3:0] way1_o_we = (fill64_write ||  data_write_is_odd) ? way1_we : 4'h0;
wire [3:0] way2_o_we = (fill64_write ||  data_write_is_odd) ? way2_we : 4'h0;
wire [3:0] way3_o_we = (fill64_write ||  data_write_is_odd) ? way3_we : 4'h0;
wire [31:0] data_write_e_val = w_data_write ? w_data_r : (fill64_write ? mem_line_dout[31:0]  : mem_dout);
wire [31:0] data_write_o_val = w_data_write ? w_data_r : (fill64_write ? mem_line_dout[63:32] : mem_dout);

wire [3:0] probe_way_mask_nxt =
    ((snoop_valid_r && (vipt_probe_set == snoop_set_r)) ? 4'hF : 4'h0) |
    ((fill_probe_open && (vipt_probe_set == fill_set)) ? (4'h1 << fill_way) : 4'h0);

always_ff @(posedge clk) begin
    if (reset) begin
        fill_probe_way_mask_r <= 4'h0;
        probe_in_fill_r       <= 1'b0;
    end else if (vipt_probe_fire) begin
        fill_probe_way_mask_r <= probe_way_mask_nxt;
        probe_in_fill_r       <= fill_probe_open;
    end else if (idle_preread) begin
        fill_probe_way_mask_r <= 4'h0;
        probe_in_fill_r       <= 1'b0;
    end
end

// synthesis translate_off
reg [3:0] ref_fill_probe_mask_r;
always_ff @(posedge clk) begin
    if (reset)
        ref_fill_probe_mask_r <= 4'h0;
    else if (vipt_probe_fire)
        ref_fill_probe_mask_r <= probe_way_mask_nxt;
    else if (idle_preread)
        ref_fill_probe_mask_r <= 4'h0;
end
always_ff @(posedge clk)
    if (!reset && vipt_resolve_valid && (fill_probe_mask_eff !== ref_fill_probe_mask_r))
        $fatal(1, "FILL PROBE MASK MISMATCH: %h vs %h", fill_probe_mask_eff, ref_fill_probe_mask_r);
// synthesis translate_on

// Keep each tag array in one conventional synchronous-read/synchronous-write
// process. Quartus 17 will not infer a block RAM when the packed valid bit is
// written from the snoop, reset-init, and fill branches of the cache FSM.
wire tag_fill_write = (state == S_FILL) &&
                      ((fill64_write && fill_last_qword) || (fill32_write && fill_last_word32));
wire tag_clear_all = (state == S_RESET_INIT) || snoop_valid_r;
wire [EFF_SET_BITS-1:0] tag_clear_set = (state == S_RESET_INIT) ?
                                        init_set : snoop_set_r;
wire [TAG_RAM_BITS-1:0] tag_fill_entry =
    {{(TAG_RAM_BITS-TAG_BITS-1){1'b0}}, 1'b1, fill_tag};
wire tag_fill_way0 = tag_fill_write && (fill_way == 2'd0);
wire tag_fill_way1 = tag_fill_write && (fill_way == 2'd1);
wire tag_fill_way2 = tag_fill_write && (fill_way == 2'd2);
wire tag_fill_way3 = tag_fill_write && (fill_way == 2'd3);

// Single-process PLRU write port so Quartus infers 1 M10K instead of FFs + 256:1 muxes.
wire plru_init_we   = (state == S_RESET_INIT);
wire plru_lookup_we = (state == S_LOOKUP) && !req_uncacheable_r && lookup_hit;
wire plru_fill_we   = tag_fill_write;
wire plru_we        = !reset && (plru_init_we || plru_lookup_we || plru_fill_we);
wire [EFF_SET_BITS-1:0] plru_waddr = plru_init_we   ? init_set :
                                     plru_lookup_we ? req_set_r : fill_set;
wire [2:0]          plru_wdata = plru_init_we   ? 3'b000 :
                                 plru_lookup_we ? plru_update(rd_plru_r, lookup_way) :
                                                  plru_update(fill_plru_r, fill_way);

always_ff @(posedge clk) begin
    if (idle_preread || vipt_probe_fire || lookup_reread) begin
        rd_tag_entry0_r <= tag_way0[preread_set_01];
        rd_tag_entry1_r <= tag_way1[preread_set_01];
        rd_tag_entry2_r <= tag_way2[preread_set_23];
        rd_tag_entry3_r <= tag_way3[preread_set_23];
        rd_data0_e_r <= data_way0_e[preread_even_addr_01];
        rd_data1_e_r <= data_way1_e[preread_even_addr_01];
        rd_data2_e_r <= data_way2_e[preread_even_addr_23];
        rd_data3_e_r <= data_way3_e[preread_even_addr_23];
        rd_data0_o_r <= data_way0_o[preread_odd_addr_01];
        rd_data1_o_r <= data_way1_o[preread_odd_addr_01];
        rd_data2_o_r <= data_way2_o[preread_odd_addr_23];
        rd_data3_o_r <= data_way3_o[preread_odd_addr_23];
        // synthesis translate_off
        // Model Cyclone V M10K READ_DURING_WRITE_MODE_MIXED_PORTS = DONT_CARE
        // (no_rw_check): same-cycle Port-A write + Port-B read to the same
        // bank address returns undefined/0xFF data on Port B for the whole dword.
        if ((|way0_e_we) && (data_write_bank_addr == preread_even_addr)) rd_data0_e_r <= 32'hFFFF_FFFF;
        if ((|way1_e_we) && (data_write_bank_addr == preread_even_addr)) rd_data1_e_r <= 32'hFFFF_FFFF;
        if ((|way2_e_we) && (data_write_bank_addr == preread_even_addr)) rd_data2_e_r <= 32'hFFFF_FFFF;
        if ((|way3_e_we) && (data_write_bank_addr == preread_even_addr)) rd_data3_e_r <= 32'hFFFF_FFFF;
        if ((|way0_o_we) && (data_write_bank_addr == preread_odd_addr))  rd_data0_o_r <= 32'hFFFF_FFFF;
        if ((|way1_o_we) && (data_write_bank_addr == preread_odd_addr))  rd_data1_o_r <= 32'hFFFF_FFFF;
        if ((|way2_o_we) && (data_write_bank_addr == preread_odd_addr))  rd_data2_o_r <= 32'hFFFF_FFFF;
        if ((|way3_o_we) && (data_write_bank_addr == preread_odd_addr))  rd_data3_o_r <= 32'hFFFF_FFFF;
        if ((tag_clear_all || tag_fill_way0) && ((tag_fill_way0 ? fill_set : tag_clear_set) == preread_set))
            rd_tag_entry0_r <= {TAG_RAM_BITS{1'b1}};
        if ((tag_clear_all || tag_fill_way1) && ((tag_fill_way1 ? fill_set : tag_clear_set) == preread_set))
            rd_tag_entry1_r <= {TAG_RAM_BITS{1'b1}};
        if ((tag_clear_all || tag_fill_way2) && ((tag_fill_way2 ? fill_set : tag_clear_set) == preread_set))
            rd_tag_entry2_r <= {TAG_RAM_BITS{1'b1}};
        if ((tag_clear_all || tag_fill_way3) && ((tag_fill_way3 ? fill_set : tag_clear_set) == preread_set))
            rd_tag_entry3_r <= {TAG_RAM_BITS{1'b1}};
        // synthesis translate_on
        rd_plru_r <= plru_set[preread_set];
    end

`ifdef Z486_XILINX
    for (int b = 0; b < 4; b++) begin
        if (way0_e_we[b]) data_way0_e[data_write_bank_addr][8*b +: 8] <= data_write_e_val[8*b +: 8];
        if (way1_e_we[b]) data_way1_e[data_write_bank_addr][8*b +: 8] <= data_write_e_val[8*b +: 8];
        if (way2_e_we[b]) data_way2_e[data_write_bank_addr][8*b +: 8] <= data_write_e_val[8*b +: 8];
        if (way3_e_we[b]) data_way3_e[data_write_bank_addr][8*b +: 8] <= data_write_e_val[8*b +: 8];
        if (way0_o_we[b]) data_way0_o[data_write_bank_addr][8*b +: 8] <= data_write_o_val[8*b +: 8];
        if (way1_o_we[b]) data_way1_o[data_write_bank_addr][8*b +: 8] <= data_write_o_val[8*b +: 8];
        if (way2_o_we[b]) data_way2_o[data_write_bank_addr][8*b +: 8] <= data_write_o_val[8*b +: 8];
        if (way3_o_we[b]) data_way3_o[data_write_bank_addr][8*b +: 8] <= data_write_o_val[8*b +: 8];
    end
`else
    if (way0_e_we[0]) data_way0_e[data_write_bank_addr][0] <= data_write_e_val[7:0];
    if (way0_e_we[1]) data_way0_e[data_write_bank_addr][1] <= data_write_e_val[15:8];
    if (way0_e_we[2]) data_way0_e[data_write_bank_addr][2] <= data_write_e_val[23:16];
    if (way0_e_we[3]) data_way0_e[data_write_bank_addr][3] <= data_write_e_val[31:24];
    if (way1_e_we[0]) data_way1_e[data_write_bank_addr][0] <= data_write_e_val[7:0];
    if (way1_e_we[1]) data_way1_e[data_write_bank_addr][1] <= data_write_e_val[15:8];
    if (way1_e_we[2]) data_way1_e[data_write_bank_addr][2] <= data_write_e_val[23:16];
    if (way1_e_we[3]) data_way1_e[data_write_bank_addr][3] <= data_write_e_val[31:24];
    if (way2_e_we[0]) data_way2_e[data_write_bank_addr][0] <= data_write_e_val[7:0];
    if (way2_e_we[1]) data_way2_e[data_write_bank_addr][1] <= data_write_e_val[15:8];
    if (way2_e_we[2]) data_way2_e[data_write_bank_addr][2] <= data_write_e_val[23:16];
    if (way2_e_we[3]) data_way2_e[data_write_bank_addr][3] <= data_write_e_val[31:24];
    if (way3_e_we[0]) data_way3_e[data_write_bank_addr][0] <= data_write_e_val[7:0];
    if (way3_e_we[1]) data_way3_e[data_write_bank_addr][1] <= data_write_e_val[15:8];
    if (way3_e_we[2]) data_way3_e[data_write_bank_addr][2] <= data_write_e_val[23:16];
    if (way3_e_we[3]) data_way3_e[data_write_bank_addr][3] <= data_write_e_val[31:24];
    if (way0_o_we[0]) data_way0_o[data_write_bank_addr][0] <= data_write_o_val[7:0];
    if (way0_o_we[1]) data_way0_o[data_write_bank_addr][1] <= data_write_o_val[15:8];
    if (way0_o_we[2]) data_way0_o[data_write_bank_addr][2] <= data_write_o_val[23:16];
    if (way0_o_we[3]) data_way0_o[data_write_bank_addr][3] <= data_write_o_val[31:24];
    if (way1_o_we[0]) data_way1_o[data_write_bank_addr][0] <= data_write_o_val[7:0];
    if (way1_o_we[1]) data_way1_o[data_write_bank_addr][1] <= data_write_o_val[15:8];
    if (way1_o_we[2]) data_way1_o[data_write_bank_addr][2] <= data_write_o_val[23:16];
    if (way1_o_we[3]) data_way1_o[data_write_bank_addr][3] <= data_write_o_val[31:24];
    if (way2_o_we[0]) data_way2_o[data_write_bank_addr][0] <= data_write_o_val[7:0];
    if (way2_o_we[1]) data_way2_o[data_write_bank_addr][1] <= data_write_o_val[15:8];
    if (way2_o_we[2]) data_way2_o[data_write_bank_addr][2] <= data_write_o_val[23:16];
    if (way2_o_we[3]) data_way2_o[data_write_bank_addr][3] <= data_write_o_val[31:24];
    if (way3_o_we[0]) data_way3_o[data_write_bank_addr][0] <= data_write_o_val[7:0];
    if (way3_o_we[1]) data_way3_o[data_write_bank_addr][1] <= data_write_o_val[15:8];
    if (way3_o_we[2]) data_way3_o[data_write_bank_addr][2] <= data_write_o_val[23:16];
    if (way3_o_we[3]) data_way3_o[data_write_bank_addr][3] <= data_write_o_val[31:24];
`endif

    if (tag_clear_all || tag_fill_way0)
        tag_way0[tag_fill_way0 ? fill_set : tag_clear_set] <=
            tag_fill_way0 ? tag_fill_entry : '0;
    if (tag_clear_all || tag_fill_way1)
        tag_way1[tag_fill_way1 ? fill_set : tag_clear_set] <=
            tag_fill_way1 ? tag_fill_entry : '0;
    if (tag_clear_all || tag_fill_way2)
        tag_way2[tag_fill_way2 ? fill_set : tag_clear_set] <=
            tag_fill_way2 ? tag_fill_entry : '0;
    if (tag_clear_all || tag_fill_way3)
        tag_way3[tag_fill_way3 ? fill_set : tag_clear_set] <=
            tag_fill_way3 ? tag_fill_entry : '0;
    if (plru_we)
        plru_set[plru_waddr] <= plru_wdata;
end

// Mirrored store-tag Port 1 SDP RAM process (1 read port + 1 write port).
always_ff @(posedge clk) begin
    if (wr_ready_r) begin
        st_rd_tag_entry0_r <= st_tag_way0[cpu_set];
        st_rd_tag_entry1_r <= st_tag_way1[cpu_set];
        st_rd_tag_entry2_r <= st_tag_way2[cpu_set];
        st_rd_tag_entry3_r <= st_tag_way3[cpu_set];
    end
    if (tag_clear_all || tag_fill_way0)
        st_tag_way0[tag_fill_way0 ? fill_set : tag_clear_set] <=
            tag_fill_way0 ? tag_fill_entry : '0;
    if (tag_clear_all || tag_fill_way1)
        st_tag_way1[tag_fill_way1 ? fill_set : tag_clear_set] <=
            tag_fill_way1 ? tag_fill_entry : '0;
    if (tag_clear_all || tag_fill_way2)
        st_tag_way2[tag_fill_way2 ? fill_set : tag_clear_set] <=
            tag_fill_way2 ? tag_fill_entry : '0;
    if (tag_clear_all || tag_fill_way3)
        st_tag_way3[tag_fill_way3 ? fill_set : tag_clear_set] <=
            tag_fill_way3 ? tag_fill_entry : '0;
end

// Reset-free guarded data payload FFs (~370 FFs: W/L/SQ shadows, wide_fill_line, dout_r, req_addr_r, snoop_set_r):
// All guarded by reset-cleared valid/state bits -> saves ~110 ALMs and eliminates sclr muxes off w_data_r!
always_ff @(posedge clk) begin
    if (snoop_valid)
        snoop_set_r <= snoop_set;
    if (w_has_store) begin
        l_addr_dw_r <= w_addr_r[31:2];
        l_data_r    <= w_data_r;
        l_be_r      <= w_be_r;
        storeq_mem[w_merge_ok ? storeq_prev : storeq_head] <=
            w_merge_ok ? {1'b0, sq_last_addr_r, sq_last_be_r | w_be_r, merge32(sq_last_data_r, w_data_r, w_be_r)}
                       : {w_is_vga_r, w_addr_r[31:2], w_be_r, w_data_r};
        if (w_merge_ok) begin
            sq_last_data_r <= merge32(sq_last_data_r, w_data_r, w_be_r);
            sq_last_be_r   <= sq_last_be_r | w_be_r;
        end else begin
            sq_last_addr_r <= w_addr_r[31:2];
            sq_last_data_r <= w_data_r;
            sq_last_be_r   <= w_be_r;
        end
    end
    if (wr_ready_r) begin
        w_addr_r      <= cpu_addr;
        w_data_r      <= cpu_din;
        w_be_r        <= cpu_be;
        w_uncache_r   <= request_uncacheable;
        w_is_vga_r    <= vga_or_lfb_request;
        w_protect_r   <= cpu_protect_write;
        w_snoop_cfl_r <= snoop_valid_r && (snoop_set_r == cpu_set);
    end
    if (state == S_IDLE) begin
        if (ready_r) begin
            req_addr_r        <= cpu_addr;
            req_be_r          <= cpu_be;
            req_uncacheable_r <= request_uncacheable;
            rd_snoop_cfl_r    <= snoop_valid_r && (snoop_set_r == cpu_preread_set);
        end
        if (!accept_rd && vipt_fill_start_now) begin
            req_addr_r <= vipt_resolve_phys_addr;
        end
    end else if (state == S_LOOKUP) begin
        if (lookup_reread)
            rd_snoop_cfl_r <= snoop_valid_r && (snoop_set_r == req_set_r);
        if (!req_uncacheable_r && !lookup_rw_hazard && lookup_hit) begin
            dout_r <= lookup_forward_data;
        end
    end else if (state == S_FILL) begin
        if (mem_line_resp_valid && (fill_qword == fill_target_qword) && !fill_target_returned) begin
            dout_r <= req_word_r[0] ? mem_line_dout[63:32] : mem_line_dout[31:0];
        end else if (!mem_line_resp_valid && mem_resp_valid && (fill_count == fill_target_word) && !fill_target_returned) begin
            dout_r <= mem_dout;
        end
    end else if (state == S_BYPASS_WAIT) begin
        if (mem_resp_valid) begin
            dout_r <= bypass_forward_data;
        end
    end
end

always_ff @(posedge clk) begin
    if (reset) begin
        state <= S_RESET_INIT;
        init_set <= {EFF_SET_BITS{1'b0}};
        req_valid_r <= 1'b0;
        ready_r <= 1'b0;
        wr_ready_r <= 1'b0;
        wr_ready_cpu_r <= 1'b0;
        fill_store_ok_r <= 1'b0;
        w_valid_r <= 1'b0;
        l_valid_r <= 1'b0;
        l_is_vga_r <= 1'b0;
        prev_w_dwr_r <= 1'b0;
        resp_valid_r <= 1'b0;
        mem_valid_r <= 1'b0;
        storeq_head <= {STOREQ_IDX_BITS{1'b0}};
        storeq_tail <= {STOREQ_IDX_BITS{1'b0}};
        storeq_count <= {STOREQ_CNT_BITS{1'b0}};
        storeq_vga_cnt <= {STOREQ_CNT_BITS{1'b0}};
        sq_last_mergeable_r <= 1'b0;
        fill_requested <= 1'b0;
        fill_target_returned <= 1'b0;
        fill_direct_r <= 1'b0;
        fill_resp_valid_r <= 1'b0;
        snoop_valid_r <= 1'b0;
    end else begin
        ready_r <= (state == S_IDLE) && ready_when_idle;
        wr_ready_r <= (state == S_IDLE) && wr_ready_when_idle;
        wr_ready_cpu_r <= (state == S_IDLE) && wr_ready_when_idle;
        fill_store_ok_r <= (state == S_FILL) && fill_target_returned &&
                           !((mem_line_resp_valid && fill_last_qword) ||
                             (!mem_line_resp_valid && mem_resp_valid && fill_last_word32)) &&
                           wr_room_next && !store_patch_busy;
        resp_valid_r <= 1'b0;
        fill_resp_valid_r <= 1'b0;
        snoop_valid_r <= snoop_valid;

        if (mem_valid_r && mem_ready)
            mem_valid_r <= 1'b0;

        if (wr_drain_pop) begin
            storeq_tail <= storeq_next_idx(storeq_tail);
            if (!w_has_store && storeq_only_one)
                sq_last_mergeable_r <= 1'b0;
        end

        // W-stage store buffer enqueue / same-dword coalescing + L shadow (data payloads in reset-free always_ff above).
        l_valid_r    <= w_has_store;
        l_is_vga_r   <= w_is_vga_r;
        prev_w_dwr_r <= w_data_write;
        if (w_has_store && !w_merge_ok) begin
            storeq_head         <= storeq_next_idx(storeq_head);
            sq_last_mergeable_r <= !w_uncache_r;
        end
        storeq_count   <= storeq_count_next;
        storeq_vga_cnt <= storeq_vga_cnt_next;

        w_valid_r <= accept_wr;

        case (state)
            S_RESET_INIT: begin
                if (init_set == LAST_SET) begin
                    state <= S_IDLE;
                    ready_r <= ready_when_idle;
                    wr_ready_r <= wr_ready_when_idle;
                    wr_ready_cpu_r <= wr_ready_when_idle;
                end else begin
                    init_set <= init_set + 1'b1;
                end
            end

            S_IDLE: begin
                if (accept_rd) begin
                    ready_r <= 1'b0;
                    wr_ready_r <= 1'b0;
                    wr_ready_cpu_r <= 1'b0;
                    req_valid_r <= 1'b1;
                    state <= S_LOOKUP;
                end else if (vipt_fill_start_now) begin
                    ready_r <= 1'b0;
                    wr_ready_r <= 1'b0;
                    wr_ready_cpu_r <= 1'b0;
                    fill_way <= plru_victim(rd_plru_r);
                    fill_plru_r <= rd_plru_r;
                    fill_count <= LINE_WRAP
                        ? {vipt_resolve_phys_addr[LINE_OFFSET_BITS-1:BYTE_OFFSET_BITS+1], 1'b0}
                        : {WORD_OFFSET_BITS{1'b0}};
                    fill_requested <= 1'b0;
                    fill_target_returned <= 1'b0;
                    fill_direct_r <= 1'b1;
                    state <= S_FILL;
                end
            end

            S_LOOKUP: begin
                if (req_uncacheable_r) begin
                    if (storeq_empty && !mem_valid_r && !mem_busy) begin
                        req_valid_r <= 1'b0;
                        mem_valid_r <= 1'b1;
                        state <= S_BYPASS_WAIT;
                    end
                end else if (lookup_rw_hazard) begin
                    // Same-cycle M10K read/write collision on data_way0..3 (no_rw_check):
                    // hold S_LOOKUP 1 cycle while lookup_reread refreshes rd_data*_r cleanly.
                end else if (lookup_hit) begin
                    resp_valid_r <= 1'b1;
                    req_valid_r <= 1'b0;
                    state <= S_IDLE;
                    ready_r <= ready_when_idle;
                    wr_ready_r <= wr_ready_when_idle;
                    wr_ready_cpu_r <= wr_ready_when_idle;
                end else if (storeq_empty) begin
                    req_valid_r <= 1'b0;
                    fill_way <= plru_victim(rd_plru_r);
                    fill_plru_r <= rd_plru_r;
                    fill_count <= LINE_WRAP ? {req_word_r[WORD_OFFSET_BITS-1:1], 1'b0} : {WORD_OFFSET_BITS{1'b0}};
                    fill_target_returned <= 1'b0;
                    fill_direct_r <= 1'b0;
                    if (!mem_valid_r && !mem_busy) begin
                        mem_valid_r <= 1'b1;
                        fill_requested <= 1'b1;
                    end else begin
                        fill_requested <= 1'b0;
                    end
                    state <= S_FILL;
                end
            end

            S_FILL: begin
                if (!fill_requested && !mem_valid_r && !mem_busy) begin
                    mem_valid_r <= 1'b1;
                    fill_requested <= 1'b1;
                end

                if (mem_line_resp_valid) begin
                    if ((fill_qword == fill_target_qword) && !fill_target_returned) begin
                        if (fill_direct_r)
                            fill_resp_valid_r <= 1'b1;
                        else
                            resp_valid_r <= 1'b1;
                        fill_target_returned <= 1'b1;
                    end
                    if (fill_last_qword) begin
                        fill_target_returned <= 1'b0;
                        state <= S_IDLE;
                        ready_r <= ready_when_idle;
                        wr_ready_r <= wr_ready_when_idle;
                        wr_ready_cpu_r <= wr_ready_when_idle;
                    end else begin
                        fill_count <= {fill_qword + 1'b1, 1'b0};
                    end
                end else if (mem_resp_valid) begin
                    if (fill_count == fill_target_word && !fill_target_returned) begin
                        if (fill_direct_r)
                            fill_resp_valid_r <= 1'b1;
                        else
                            resp_valid_r <= 1'b1;
                        fill_target_returned <= 1'b1;
                    end

                    if (fill_last_word32) begin
                        // Do NOT restore the other ways' valid bits from the
                        // fill-START snapshot -- a snoop invalidation landing
                        // DURING this fill must survive (same bug as l1_icache).
                        fill_target_returned <= 1'b0;
                        state <= S_IDLE;
                        ready_r <= ready_when_idle;
                        wr_ready_r <= wr_ready_when_idle;
                        wr_ready_cpu_r <= wr_ready_when_idle;
                    end
                    fill_count <= fill_count + 1'b1;
                end
            end

            S_BYPASS_WAIT: begin
                if (mem_resp_valid) begin
                    resp_valid_r <= 1'b1;
                    state <= S_IDLE;
                    ready_r <= ready_when_idle;
                    wr_ready_r <= wr_ready_when_idle;
                    wr_ready_cpu_r <= wr_ready_when_idle;
                end
            end

            default: state <= S_IDLE;
        endcase
    end
end

// synthesis translate_off
always_ff @(posedge clk) begin
    if (!reset && w_valid_r && (state != S_IDLE))
        $fatal(1, "W stage active outside S_IDLE (state=%0d)", state);
    if (!reset && (storeq_count > STOREQ_DEPTH_VALUE))
        $fatal(1, "storeq overflow: count=%0d", storeq_count);
    if (!reset && vipt_resolve_valid && state != S_IDLE && state != S_FILL)
        $fatal(1, "VIPT resolve while cache is not idle/fill");
    if (!reset && sq_last_mergeable_r &&
        (storeq_empty ||
         (sq_last_addr_r !== storeq_mem[storeq_prev][65:36]) ||
         (sq_last_data_r !== storeq_mem[storeq_prev][31:0]) ||
         (sq_last_be_r   !== storeq_mem[storeq_prev][35:32])))
        $fatal(1, "L1 storeq shadow payload mismatch");
end
// synthesis translate_on

endmodule
