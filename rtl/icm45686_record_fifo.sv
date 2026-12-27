`timescale 1ns / 1ps
// Preserve queued records under AXI-Stream backpressure. When full, discard
// the new record and count it; never overwrite an unconsumed record.
module icm45686_record_fifo #(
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
    // Single synchronous write / asynchronous head read. Keep array storage
    // unreset so Vivado can infer LUTRAM; reset only invalidates queued records.
    (* ram_style = "distributed" *) logic [511:0] memory [0:DEPTH-1];
    logic [PW-1:0] rd_ptr, wr_ptr;
    wire empty, room;
    wire pop = m_axis_tvalid && m_axis_tready;
    // Full implies nonempty, so READY permits a full pop/push exchange.
    // Writes and state updates below remain gated by resetn.
    wire accept = push && (room || m_axis_tready);
    assign m_axis_tvalid = resetn && !empty;
    assign m_axis_tdata = memory[rd_ptr];
    assign m_axis_tkeep = 64'hFFFF_FFFF_FFFF_FFFF;
    assign m_axis_tlast = 1'b1;
    always_ff @(posedge clk) begin
        if (resetn && accept) memory[wr_ptr] <= record_data;
    end
    always_ff @(posedge clk) begin
        if (!resetn) drop_count <= 0;
        else if (push && !accept) drop_count <= drop_count + 1;
    end
    generate if (DEPTH >= 2 && (DEPTH & (DEPTH-1)) == 0) begin: pointer_level
        // Only the relative wrap is needed. Occupancy is the modulo-2*DEPTH
        // distance between pointers; do not store a duplicate level counter.
        logic wraps_differ;
        wire same_address = rd_ptr == wr_ptr;
        assign empty = same_address && !wraps_differ;
        assign room = !(same_address && wraps_differ);
        assign level = {wraps_differ,wr_ptr} - {1'b0,rd_ptr};
        always_ff @(posedge clk) begin
            if (!resetn) begin rd_ptr <= 0; wr_ptr <= 0; wraps_differ <= 0; end
            else begin
                if (accept) wr_ptr <= wr_ptr + 1'b1;
                if (pop) rd_ptr <= rd_ptr + 1'b1;
                if ((accept && (&wr_ptr)) ^ (pop && (&rd_ptr)))
                    wraps_differ <= !wraps_differ;
            end
        end
    end else begin: counted_level
        // Preserve exact-depth wrap and the existing counter for depth 1 and
        // non-power-of-two configurations; no padding or capacity change.
        assign empty = level == 0;
        assign room = level < DEPTH;
        always_ff @(posedge clk) begin
            if (!resetn) begin rd_ptr <= 0; wr_ptr <= 0; level <= 0; end
            else begin
                if (accept) begin
                    wr_ptr <= wr_ptr == DEPTH-1 ? '0 : wr_ptr + 1'b1;
                end
                if (pop) rd_ptr <= rd_ptr == DEPTH-1 ? '0 : rd_ptr + 1'b1;
                case ({accept,pop})
                    2'b10: level <= level + 1'b1;
                    2'b01: level <= level - 1'b1;
                    default: ;
                endcase
            end
        end
    end
    endgenerate
endmodule
