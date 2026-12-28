//
// TLB for 80386/i486 Paging Unit
// 256-entry 2-way set-associative M10K L2 TLB (128 sets x 2 ways, 1 MB reach, 2 M10Ks)
// with synchronous preread on next_vpn (zero extra cycles vs MLAB, -40 MLAB ALMs).
//
`timescale 1ns/1ns
`include "z486_platform.svh"

module paging_tlb
    import z486_pkg::*;
(
    input               clk,
    input               reset_n,

    // Registered lookup interface (next_vpn prereads M10K 1 cycle ahead of linear_addr)
    input        [19:0] next_vpn,
    input        [31:0] linear_addr,
    output reg          hit,
    output reg   [31:0] physical_addr,
    output reg          writable,       // Combined PDE & PTE R/W
    output reg          user,           // Combined PDE & PTE U/S
    output reg          dirty,          // D bit from PTE
    output              is_vga_mem,     // Physical address is in A0000-BFFFF

    // Side-effect-free D2 preread for VIPT lookups (unused; served by Stage-M L0 D-TLB)
    input               vipt_preread,
    input         [7:0] vipt_preread_index,
    input               vipt_resolve_valid,
    input        [31:0] vipt_resolve_linear,
    output reg          vipt_hit,
    output reg   [31:0] vipt_physical_addr,
    output reg          vipt_writable,
    output reg          vipt_user,
    output reg          vipt_dirty,
    output              vipt_is_vga_mem,

    // Refill the sidecar after a registered demand hits the authoritative TLB.
    input               vipt_refill_valid,
    input        [19:0] vipt_refill_vpn,
    input        [19:0] vipt_refill_pfn,
    input               vipt_refill_writable,
    input               vipt_refill_user,
    input               vipt_refill_dirty,

    // Update interface (from page walker)
    input               update_valid,
    input        [19:0] update_vpn,     // Virtual page number
    input        [19:0] update_pfn,     // Physical frame number
    input               update_writable,
    input               update_user,
    input               update_dirty,

    // Invalidate all entries (on CR3 write)
    input               invalidate_all,

    // Invalidate every cached translation for one linear page (INVLPG).
    input               invalidate_page,
    input        [19:0] invalidate_vpn
);

// 64-entry 2-way set-associative M10K L2 TLB (32 sets x 2 ways, 2 M10Ks, -488 ALUTs / -327 FFs vs 128 sets;
// Stage-M 256-entry 1-M10K L0 D-TLB already covers 1 MB working set directly).
localparam integer NUM_SETS = 32;
localparam integer SET_BITS = 5;
localparam integer TAG_BITS = 20 - SET_BITS; // 15 bits

reg [NUM_SETS-1:0] valid_q0;
reg [NUM_SETS-1:0] valid_q1;
reg [NUM_SETS-1:0] lru;

localparam bit TRACE_PAGING_EN = 1'b0;

// Registered lookup address decomposition
wire [19:0]         lookup_vpn     = linear_addr[31:12];
wire [SET_BITS-1:0] lookup_set     = lookup_vpn[SET_BITS-1:0];
wire [TAG_BITS-1:0] lookup_tag     = lookup_vpn[19:SET_BITS];
wire [SET_BITS-1:0] preread_set    = next_vpn[SET_BITS-1:0];

// Walker refills always target the registered lookup address
wire [SET_BITS-1:0] update_set     = update_vpn[SET_BITS-1:0];
wire [TAG_BITS-1:0] update_tag     = update_vpn[19:SET_BITS];
wire [SET_BITS-1:0] invalidate_set = invalidate_vpn[SET_BITS-1:0];
wire                tlb_write      = reset_n && !invalidate_all && !invalidate_page && update_valid;
wire                victim_way;

logic [TAG_BITS-1:0] lookup_tag_q [2];
logic [19:0]         lookup_pfn_q [2];
logic                lookup_wr_q  [2];
logic                lookup_us_q  [2];
logic                lookup_dt_q  [2];
logic                lookup_vga_q [2];

// 64-entry (32 sets x 2 ways) M10K authoritative L2 TLB (2 M10Ks total, 0 MLABs).
`Z486_BLOCK_RAM_NO_RW_CHECK reg [38:0] lookup_copy0 [0:NUM_SETS-1];
`Z486_BLOCK_RAM_NO_RW_CHECK reg [38:0] lookup_copy1 [0:NUM_SETS-1];
reg [38:0] rd_entry0_r;
reg [38:0] rd_entry1_r;
wire update_is_vga = is_device_page(update_pfn);
wire [38:0] update_word = {update_tag, update_pfn, update_writable, update_user, update_dirty, update_is_vga};
wire wr_way0 = tlb_write && !victim_way;
wire wr_way1 = tlb_write &&  victim_way;

always_ff @(posedge clk) begin
    if (wr_way0) lookup_copy0[update_set] <= update_word;
    if (wr_way1) lookup_copy1[update_set] <= update_word;
    rd_entry0_r <= lookup_copy0[preread_set];
    rd_entry1_r <= lookup_copy1[preread_set];
    // synthesis translate_off
    if (wr_way0 && (preread_set == update_set)) rd_entry0_r <= 39'h7F_FFFF_FFFF;
    if (wr_way1 && (preread_set == update_set)) rd_entry1_r <= 39'h7F_FFFF_FFFF;
    // synthesis translate_on
end

// Same-cycle write-to-read bypass shadow (pure FF, guarantees exactness if next_vpn hits update_set)
reg        byp0_r, byp1_r;
reg [38:0] byp_word_r;
always_ff @(posedge clk or negedge reset_n) begin
    if (!reset_n) begin
        byp0_r     <= 1'b0;
        byp1_r     <= 1'b0;
        byp_word_r <= 39'd0;
    end else begin
        byp0_r <= wr_way0 && (preread_set == update_set);
        byp1_r <= wr_way1 && (preread_set == update_set);
        if (tlb_write) byp_word_r <= update_word;
    end
end

wire [38:0] eff_entry0 = byp0_r ? byp_word_r : rd_entry0_r;
wire [38:0] eff_entry1 = byp1_r ? byp_word_r : rd_entry1_r;

assign {lookup_tag_q[0], lookup_pfn_q[0], lookup_wr_q[0], lookup_us_q[0], lookup_dt_q[0], lookup_vga_q[0]} = eff_entry0;
assign {lookup_tag_q[1], lookup_pfn_q[1], lookup_wr_q[1], lookup_us_q[1], lookup_dt_q[1], lookup_vga_q[1]} = eff_entry1;

// Hit detection - combinational, parallel comparison within selected set
wire hit0 = valid_q0[lookup_set] && (lookup_tag_q[0] == lookup_tag);
wire hit1 = valid_q1[lookup_set] && (lookup_tag_q[1] == lookup_tag);

// Compute device classification per way, in parallel with hit detection.
assign is_vga_mem = (hit0 && lookup_vga_q[0]) ||
                    (hit1 && lookup_vga_q[1]);

// Encode hit into 1-bit way index
wire hit_way = hit1 && !hit0;

// Unused legacy VIPT port outputs tied cleanly to 0 (served by Stage-M L0 D-TLB in z486_mmu_arb)
assign vipt_is_vga_mem = 1'b0;
always_comb begin
    vipt_hit           = 1'b0;
    vipt_physical_addr = 32'd0;
    vipt_writable      = 1'b0;
    vipt_user          = 1'b0;
    vipt_dirty         = 1'b0;
end

// Output signals - combinational
always_comb begin
    hit = hit0 | hit1;

    // Select physical address and attributes from matching entry
    physical_addr = {lookup_pfn_q[hit_way], linear_addr[11:0]};
    writable = lookup_wr_q[hit_way];
    user = lookup_us_q[hit_way];
    dirty = lookup_dt_q[hit_way];

    // If no hit, output linear address (will be overridden by page walker result)
    if (!hit) begin
        physical_addr = linear_addr;
        writable = 1'b1;
        user = 1'b0;
        dirty = 1'b0;
    end
end

// LRU victim selection for the update set (existing entry wins).
assign victim_way = hit0 ? 1'b0 :
                    hit1 ? 1'b1 :
                    lru[update_set];

// synthesis translate_off
always @(posedge clk)
    if (reset_n && update_valid && update_vpn != lookup_vpn)
        $fatal(1, "TLB refill vpn %05x differs from the registered lookup %05x",
               update_vpn, lookup_vpn);
// synthesis translate_on

// TLB valid & LRU management.
always_ff @(posedge clk or negedge reset_n) begin
    if (!reset_n) begin
        valid_q0 <= '0;
        valid_q1 <= '0;
        lru      <= '0;
    end else if (invalidate_all) begin
        valid_q0 <= '0;
        valid_q1 <= '0;
        lru      <= '0;
    end else if (invalidate_page) begin
        valid_q0[invalidate_set] <= 1'b0;
        valid_q1[invalidate_set] <= 1'b0;
    end else begin
        if (hit) begin
            lru[lookup_set] <= !hit_way;
        end

        if (update_valid) begin
            if (!victim_way) valid_q0[update_set] <= 1'b1;
            else             valid_q1[update_set] <= 1'b1;
            lru[update_set] <= !victim_way;

            // synthesis translate_off
            if (TRACE_PAGING_EN)
                $display("TLB UPDATE: vpn=%05x pfn=%05x writable=%b user=%b set=%0d victim_way=%0d",
                         update_vpn, update_pfn, update_writable, update_user, update_set, victim_way);
            // synthesis translate_on
        end
    end
end

endmodule
