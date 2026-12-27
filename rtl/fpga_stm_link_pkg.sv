`timescale 1ns/1ps
package fpga_stm_link_pkg;
    localparam int DEFAULT_MAX_BYTES=769;
    localparam logic [7:0] PHY_OK=0, PHY_READY_TIMEOUT=1,
        PHY_WIRE_TIMEOUT=2, PHY_CANCELLED=3;
    localparam logic [7:0] FAULT_LENGTH_RANGE=8'h80,
        FAULT_EARLY_LAST=8'h81, FAULT_MISSING_LAST=8'h82,
        FAULT_PREFETCH_TIMEOUT=8'h83;
endpackage
