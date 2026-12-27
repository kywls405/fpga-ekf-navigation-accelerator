`timescale 1ns/1ps
module max_m10s_record_fifo #(parameter int DEPTH=16)(
    input logic clk,resetn,push,
    input logic [1023:0] record_data,
    output logic [31:0] drop_count,
    output logic [$clog2(DEPTH+1)-1:0] level,
    output wire [1023:0] m_axis_tdata,
    output wire [127:0] m_axis_tkeep,
    output wire m_axis_tvalid,m_axis_tlast,
    input logic m_axis_tready
);
    localparam int PW=DEPTH>1?$clog2(DEPTH):1;
    // Per-store choice under FF-preferred, not FF-only policy. This wide queue
    // has 16,384 data bits at the default depth; retain LUTRAM and the original
    // asynchronous head semantics instead of forcing all data into FFs.
    (* ram_style="distributed", shreg_extract="no" *) logic [1023:0] memory[0:DEPTH-1];
    logic [PW-1:0] rd_ptr,wr_ptr;
    wire pop=m_axis_tvalid && m_axis_tready;
    wire accept=push && (level<DEPTH || pop);
    assign m_axis_tvalid=resetn && level!=0;
    assign m_axis_tdata=memory[rd_ptr];
    assign m_axis_tkeep={128{1'b1}};
    assign m_axis_tlast=1;
    always_ff @(posedge clk) begin
        if(!resetn) begin rd_ptr<=0;wr_ptr<=0;level<=0;drop_count<=0;end
        else begin
            if(push && !accept) drop_count<=drop_count+1;
            if(accept) begin memory[wr_ptr]<=record_data;wr_ptr<=wr_ptr==DEPTH-1?'0:wr_ptr+1'b1;end
            if(pop) rd_ptr<=rd_ptr==DEPTH-1?'0:rd_ptr+1'b1;
            case({accept,pop}) 2'b10:level<=level+1'b1;2'b01:level<=level-1'b1;default:;endcase
        end
    end
endmodule
