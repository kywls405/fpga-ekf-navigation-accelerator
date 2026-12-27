`timescale 1ns / 1ps
// Preserve queued records under AXI-Stream backpressure. When full, discard
// the new record and count it; never overwrite an unconsumed record.
module mmc5603_record_fifo #(
    parameter int unsigned DEPTH = 16
)(
    input logic clk, resetn, push,
    input logic [511:0] record_data,
    output logic [31:0] drop_count,
    output logic [$clog2(DEPTH+1)-1:0] level,
    output wire [511:0] m_axis_tdata,
    output wire [63:0] m_axis_tkeep,
    output wire m_axis_tvalid, m_axis_tlast,
    input logic m_axis_tready
);
    localparam int PW = DEPTH > 1 ? $clog2(DEPTH) : 1;
    localparam bit NATURAL_WRAP = DEPTH > 1 && ((DEPTH & (DEPTH-1)) == 0);
    // Asynchronous head and synchronous write preserve the existing beat timing.
    // Reset only the queue state; clearing memory would prevent LUTRAM inference.
    // Mapping and net FF/LUT savings still require user synthesis/implementation.
    (* ram_style = "distributed", shreg_extract = "no" *) logic [511:0] memory [0:DEPTH-1];
    logic [PW-1:0] rd_ptr, wr_ptr;
    wire pop = m_axis_tvalid && m_axis_tready;
    wire accept = push && ((level < DEPTH) || pop);
    assign m_axis_tvalid = resetn && level != 0;
    assign m_axis_tdata = memory[rd_ptr];
    assign m_axis_tkeep = 64'hFFFF_FFFF_FFFF_FFFF;
    assign m_axis_tlast = 1'b1;
    // One reset-free synchronous write port: reset inhibits writes through CE.
    // The array contents are invalid while the queue is empty, as before.
    always_ff @(posedge clk) begin
        if (resetn && accept) memory[wr_ptr] <= record_data;
    end
    always_ff @(posedge clk) begin
        if (!resetn) begin rd_ptr <= 0; wr_ptr <= 0; level <= 0; drop_count <= 0; end
        else begin
            if (push && !accept) drop_count <= drop_count + 1;
            if (accept) begin
                // At a power-of-two depth, the address width supplies the wrap.
                if (NATURAL_WRAP) wr_ptr <= wr_ptr + 1'b1;
                else wr_ptr <= wr_ptr == DEPTH-1 ? '0 : wr_ptr + 1'b1;
            end
            if (pop) begin
                if (NATURAL_WRAP) rd_ptr <= rd_ptr + 1'b1;
                else rd_ptr <= rd_ptr == DEPTH-1 ? '0 : rd_ptr + 1'b1;
            end
            case ({accept,pop})
                2'b10: level <= level + 1'b1;
                2'b01: level <= level - 1'b1;
                default: ;
            endcase
        end
    end
endmodule
