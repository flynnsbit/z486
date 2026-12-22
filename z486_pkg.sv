//
// z486x Package — Shared Paging & Physical Memory Classification Constants
//
package z486_pkg;





// Page table entry format (PDE and PTE have same format)
// Bits: [31:12] = frame address, [11:9] = avail, [8] = G, [7] = PS/0,
//       [6] = D, [5] = A, [4] = PCD, [3] = PWT, [2] = U/S, [1] = R/W, [0] = P
localparam PTE_P   = 0;   // Present
localparam PTE_RW  = 1;   // Read/Write
localparam PTE_US  = 2;   // User/Supervisor
localparam PTE_PWT = 3;   // Page Write-Through
localparam PTE_PCD = 4;   // Page Cache Disable
localparam PTE_A   = 5;   // Accessed
localparam PTE_D   = 6;   // Dirty

// Page fault error code bits
localparam PF_P = 0;      // 0=not present, 1=protection violation
localparam PF_W = 1;      // 0=read, 1=write
localparam PF_U = 2;      // 0=supervisor, 1=user

// Device (uncached, direct) physical pages: the VGA window A0000-BFFFF and
// everything at/above 128 MB (0x08000000+, above max SDRAM — covers ET4000/W32
// 0x0F800000, S3 VLB 0x73000000, S3 PCI/New MMIO 0xC0000000-0xFFFFFFFF, etc.).
function automatic logic is_device_page(input logic [19:0] pfn);
    is_device_page = (pfn[19:5] == 15'h5) || (|pfn[19:15]);
endfunction

endpackage
