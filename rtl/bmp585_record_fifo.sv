`timescale 1ns / 1ps
// Preserve queued records under AXI-Stream backpressure. When full, discard
// the new record and count it; never overwrite an unconsumed record.
module bmp585_record_fifo #(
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
    localparam int LW = $clog2(DEPTH+1);
    localparam bit POWER_OF_TWO = (DEPTH & (DEPTH-1)) == 0;
    // Synchronous write / asynchronous head matches distributed LUT RAM.
    // Storage is intentionally not reset; level/valid hide discarded records.
    (* ram_style = "distributed" *) logic [511:0] memory [0:DEPTH-1];
    logic [PW-1:0] rd_ptr, wr_ptr;
    wire pop = m_axis_tvalid && m_axis_tready;
    // For positive DEPTH, no room implies a nonempty FIFO. While running,
    // ready therefore means pop in that case; do not re-decode valid here.
    // Reset still inhibits both control updates and RAM writes below.
    wire accept = push && ((level < DEPTH) || m_axis_tready);
    // One modulo-width adder for occupancy, rather than separate +/- paths.
    wire [LW-1:0] level_delta = pop ? {LW{1'b1}} : {{(LW-1){1'b0}},1'b1};
    function automatic [PW-1:0] advance_pointer(input logic [PW-1:0] pointer);
        if (DEPTH == 1) advance_pointer = '0;
        else if (POWER_OF_TWO) advance_pointer = pointer + 1'b1;
        else advance_pointer = pointer == DEPTH-1 ? '0 : pointer + 1'b1;
    endfunction
    assign m_axis_tvalid = resetn && level != 0;
    assign m_axis_tdata = memory[rd_ptr];
    assign m_axis_tkeep = 64'hFFFF_FFFF_FFFF_FFFF;
    assign m_axis_tlast = 1'b1;
    // Keep the RAM write separate from resettable control. At full+pop+push,
    // the consumer takes the old head on this edge before the new write.
    always_ff @(posedge clk) begin
        if (resetn && accept) memory[wr_ptr] <= record_data;
    end
    always_ff @(posedge clk) begin
        if (!resetn) begin rd_ptr <= 0; wr_ptr <= 0; level <= 0; drop_count <= 0; end
        else begin
            if (push && !accept) drop_count <= drop_count + 1;
            if (accept) begin
                wr_ptr <= advance_pointer(wr_ptr);
            end
            if (pop) rd_ptr <= advance_pointer(rd_ptr);
            if (accept ^ pop) level <= level + level_delta;
        end
    end
endmodule

