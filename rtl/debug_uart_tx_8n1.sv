`timescale 1ns / 1ps
// Dedicated module name avoids collisions with the existing sensor UARTs.
module debug_uart_tx_8n1 #(
    parameter integer CLK_HZ=100000000, BAUD=2000000
)(
    input wire aclk, aresetn, start,
    input wire [7:0] data,
    output wire tx,
    output logic busy, done,
    output wire data_bit_tick, data_bit_value
);
    localparam integer CPB=(CLK_HZ+BAUD/2)/BAUD;
    localparam integer CW=CPB>1 ? $clog2(CPB) : 1;
    logic [CW-1:0] count;
    logic [3:0] bit_index;
    logic [9:0] shift;
    assign tx=shift[0];
    // Reuse the existing UART bit clock and shift register for reflected CRC32.
    assign data_bit_tick=aresetn && busy && count==CPB-1 && bit_index>=1 && bit_index<=8;
    assign data_bit_value=shift[0];
    initial if(BAUD<1 || CLK_HZ<1 || CPB<2) $fatal(1,"Invalid UART clock/baud");
    always_ff @(posedge aclk) begin
        if(!aresetn) begin
            shift<=10'h3ff;busy<=0;done<=0;count<=0;bit_index<=0;
        end else begin
            done<=0;
            if(!busy) begin
                count<=0;bit_index<=0;
                if(start) begin shift<={1'b1,data,1'b0};busy<=1;end
            end else if(count==CPB-1) begin
                count<=0;shift<={1'b1,shift[9:1]};
                if(bit_index==9) begin busy<=0;done<=1;end
                else bit_index<=bit_index+1'b1;
            end else count<=count+1'b1;
        end
    end
endmodule
