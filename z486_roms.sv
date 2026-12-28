//
// z486x Synchronous M10K Dispatch & Microcode ROMs
// Consumes dispatch_op.hex/.mif (1024x89), dispatch_grp.hex/.mif (512x86),
// and ucode.hex/.mif (512x80) generated directly from microcode/.
//
`include "z486_platform.svh"
`include "z486_types.svh"

module z486_roms (
    input  logic        clk,

    // D1 -> D2 synchronous Dispatch ROM lookup
    input  logic        disp_ce,
    input  logic [9:0]  disp_op_addr,   // {pfx_0f, opcode[7:0], is_mem}
    input  logic [8:0]  disp_grp_addr,  // {grp_id[4:0], is_mem, modrm_reg[2:0]}
    output logic [79:0] disp_op_uop,
    output logic [5:0]  disp_op_attr,
    output logic [2:0]  disp_op_rep,
    output logic [79:0] disp_grp_uop,
    output logic [5:0]  disp_grp_attr,

    // Single-port 512 x 80b MSROM lookup (Port A: EX sequencer & D2 entry lookahead)
    input  logic        uc_ce_a,
    input  logic [8:0]  uc_addr_a,
    output logic [79:0] uc_q_a
);

    // Exact constant-zero bit masks verified across 100% of rows in dispatch_op, dispatch_grp, and ucode ROMs:
    // Exposes 23 constant-0 bits on black-box altsyncram dispatch ROMs and 14 constant-0 bits on ucode ROM
    // (including flow_op[1]==0 [no FLOW_CALL/FLOW_RET] and imm15[14:5]==0) directly to Quartus constant propagation!
    localparam logic [79:0] DISP_UOP_MASK  = 80'hC000_0FFF_FFBE_FFFF_F9FF;
    localparam logic [79:0] UCODE_UOP_MASK = 80'h53FF_FFFF_FFFF_FFFF_801F;

`ifdef Z486_USE_ALTERA_UCODE_ROM
    wire [88:0] op_q_raw;
    wire [85:0] grp_q_raw;
    wire [79:0] uc_q_raw;

    altsyncram #(
        .operation_mode("ROM"),
        .width_a(89),
        .widthad_a(10),
        .numwords_a(1024),
        .outdata_reg_a("UNREGISTERED"),
        .init_file("dispatch_op.mif"),
        .intended_device_family("Cyclone V"),
        .ram_block_type("M10K")
    ) u_disp_op_rom (
        .clock0(clk),
        .clocken0(disp_ce),
        .address_a(disp_op_addr),
        .q_a(op_q_raw),
        .aclr0(1'b0), .aclr1(1'b0), .address_b(1'b1), .addressstall_a(1'b0),
        .addressstall_b(1'b0), .byteena_a(1'b1), .byteena_b(1'b1),
        .clock1(1'b1), .clocken1(1'b1), .clocken2(1'b1), .clocken3(1'b1),
        .data_a(89'd0), .data_b(1'b1), .eccstatus(), .q_b(),
        .rden_a(1'b1), .rden_b(1'b1), .wren_a(1'b0), .wren_b(1'b0)
    );

    altsyncram #(
        .operation_mode("ROM"),
        .width_a(86),
        .widthad_a(9),
        .numwords_a(512),
        .outdata_reg_a("UNREGISTERED"),
        .init_file("dispatch_grp.mif"),
        .intended_device_family("Cyclone V"),
        .ram_block_type("M10K")
    ) u_disp_grp_rom (
        .clock0(clk),
        .clocken0(disp_ce),
        .address_a(disp_grp_addr),
        .q_a(grp_q_raw),
        .aclr0(1'b0), .aclr1(1'b0), .address_b(1'b1), .addressstall_a(1'b0),
        .addressstall_b(1'b0), .byteena_a(1'b1), .byteena_b(1'b1),
        .clock1(1'b1), .clocken1(1'b1), .clocken2(1'b1), .clocken3(1'b1),
        .data_a(86'd0), .data_b(1'b1), .eccstatus(), .q_b(),
        .rden_a(1'b1), .rden_b(1'b1), .wren_a(1'b0), .wren_b(1'b0)
    );

    altsyncram #(
        .operation_mode("ROM"),
        .width_a(80),
        .widthad_a(9),
        .numwords_a(512),
        .outdata_reg_a("UNREGISTERED"),
        .init_file("ucode.mif"),
        .intended_device_family("Cyclone V"),
        .ram_block_type("M10K")
    ) u_ucode_rom (
        .clock0(clk),
        .clocken0(uc_ce_a),
        .address_a(uc_addr_a),
        .q_a(uc_q_raw),
        .aclr0(1'b0), .aclr1(1'b0), .address_b(1'b1), .addressstall_a(1'b0),
        .addressstall_b(1'b0), .byteena_a(1'b1), .byteena_b(1'b1),
        .clock1(1'b1), .clocken1(1'b1), .clocken2(1'b1), .clocken3(1'b1),
        .data_a(80'd0), .data_b(1'b1), .eccstatus(), .q_b(),
        .rden_a(1'b1), .rden_b(1'b1), .wren_a(1'b0), .wren_b(1'b0)
    );

    assign disp_op_uop   = op_q_raw[79:0]  & DISP_UOP_MASK;
    assign disp_op_attr  = op_q_raw[85:80];
    assign disp_op_rep   = op_q_raw[88:86];
    assign disp_grp_uop  = grp_q_raw[79:0] & DISP_UOP_MASK;
    assign disp_grp_attr = grp_q_raw[85:80];
    assign uc_q_a        = uc_q_raw        & UCODE_UOP_MASK;
`else
    `Z486_BLOCK_RAM reg [88:0] mem_disp_op  [0:1023];
    `Z486_BLOCK_RAM reg [85:0] mem_disp_grp [0:511];
    `Z486_BLOCK_RAM reg [79:0] mem_ucode    [0:511];

    reg [88:0] op_q_r;
    reg [85:0] grp_q_r;
    reg [79:0] uc_qa_r;

    string rom_dir;
    initial begin
        if ($value$plusargs("rom_dir=%s", rom_dir)) begin
            $readmemh({rom_dir, "/dispatch_op.hex"},  mem_disp_op);
            $readmemh({rom_dir, "/dispatch_grp.hex"}, mem_disp_grp);
            $readmemh({rom_dir, "/ucode.hex"},        mem_ucode);
        end else begin
`ifdef Z486_ROM_DIR
            $readmemh({`Z486_ROM_DIR, "/dispatch_op.hex"},  mem_disp_op);
            $readmemh({`Z486_ROM_DIR, "/dispatch_grp.hex"}, mem_disp_grp);
            $readmemh({`Z486_ROM_DIR, "/ucode.hex"},        mem_ucode);
`else
            $readmemh("dispatch_op.hex",  mem_disp_op);
            $readmemh("dispatch_grp.hex", mem_disp_grp);
            $readmemh("ucode.hex",        mem_ucode);
`endif
        end
        for (int rom_chk_i = 0; rom_chk_i < 1024; rom_chk_i++) begin
            if ((mem_disp_op[rom_chk_i][79:0] & ~DISP_UOP_MASK) !== 80'd0)
                $fatal(1, "z486_roms: dispatch_op[%0d]=%020x violates DISP_UOP_MASK!", rom_chk_i, mem_disp_op[rom_chk_i][79:0]);
            if (!mem_disp_op[rom_chk_i][79] && (!mem_disp_op[rom_chk_i][78] || (mem_disp_op[rom_chk_i][14:4] != 11'd0)))
                $fatal(1, "z486_roms: dispatch_op[%0d]=%020x violates macro imm15[14:4]/uop_end!", rom_chk_i, mem_disp_op[rom_chk_i][79:0]);
        end
        for (int rom_chk_j = 0; rom_chk_j < 512; rom_chk_j++) begin
            if ((mem_disp_grp[rom_chk_j][79:0] & ~DISP_UOP_MASK) !== 80'd0)
                $fatal(1, "z486_roms: dispatch_grp[%0d]=%020x violates DISP_UOP_MASK!", rom_chk_j, mem_disp_grp[rom_chk_j][79:0]);
            if (!mem_disp_grp[rom_chk_j][79] && (!mem_disp_grp[rom_chk_j][78] || (mem_disp_grp[rom_chk_j][14:4] != 11'd0)))
                $fatal(1, "z486_roms: dispatch_grp[%0d]=%020x violates macro imm15[14:4]/uop_end!", rom_chk_j, mem_disp_grp[rom_chk_j][79:0]);
            if ((mem_ucode[rom_chk_j] & ~UCODE_UOP_MASK) !== 80'd0)
                $fatal(1, "z486_roms: ucode[%0d]=%020x violates UCODE_UOP_MASK!", rom_chk_j, mem_ucode[rom_chk_j]);
        end
    end

    always_ff @(posedge clk) begin
        if (disp_ce) begin
            op_q_r  <= mem_disp_op[disp_op_addr];
            grp_q_r <= mem_disp_grp[disp_grp_addr];
        end
        if (uc_ce_a) uc_qa_r <= mem_ucode[uc_addr_a];
    end

    assign disp_op_uop   = op_q_r[79:0]  & DISP_UOP_MASK;
    assign disp_op_attr  = op_q_r[85:80];
    assign disp_op_rep   = op_q_r[88:86];
    assign disp_grp_uop  = grp_q_r[79:0] & DISP_UOP_MASK;
    assign disp_grp_attr = grp_q_r[85:80];
    assign uc_q_a        = uc_qa_r      & UCODE_UOP_MASK;
`endif

endmodule
