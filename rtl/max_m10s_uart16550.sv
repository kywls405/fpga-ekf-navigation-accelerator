`timescale 1ns/1ps
// Dedicated AMD AXI UART16550 register driver. Local base is zero; register
// offsets really start at 0x1000. No modem/flow-control ports are used.
module max_m10s_uart16550(
    input logic clk,resetn,
    input logic baud_valid,
    input logic [15:0] baud_divisor,
    output wire baud_ready,
    output logic baud_done,
    input logic tx_valid,
    input logic [7:0] tx_data,
    output wire tx_ready,
    output logic rx_valid,
    output logic [7:0] rx_data,
    output logic line_error,bus_error,
    output logic [31:0] rx_count,line_error_count,bus_error_count,
    output wire cmd_valid,cmd_write,
    input logic cmd_ready,
    output logic [12:0] cmd_addr,
    output logic [31:0] cmd_wdata,
    input logic rsp_valid,
    output wire rsp_ready,
    input logic [31:0] rsp_rdata,
    input logic [1:0] rsp_resp
);
    typedef enum logic [1:0] {IDLE,SEND,RESPONSE} state_t;
    typedef enum logic [2:0] {CONFIG,STATUS,RECEIVE,TRANSMIT,FLUSH} op_t;
    state_t state;op_t op;
    logic configured,configuring;
    logic [2:0] config_step;
    logic [15:0] divisor;
    logic wr;
    logic [7:0] status;
    assign cmd_valid=resetn && state==SEND;
    assign cmd_write=wr;
    assign rsp_ready=resetn && state==RESPONSE;
    assign baud_ready=resetn && state==IDLE;
    assign tx_ready=resetn && state==RESPONSE && op==TRANSMIT && rsp_valid && rsp_resp==0;
    always_ff @(posedge clk) begin
        if(!resetn) begin
            state<=IDLE;op<=CONFIG;configured<=0;configuring<=0;config_step<=0;divisor<=0;
            cmd_addr<=0;cmd_wdata<=0;wr<=0;rx_valid<=0;rx_data<=0;baud_done<=0;
            line_error<=0;bus_error<=0;rx_count<=0;line_error_count<=0;bus_error_count<=0;status<=0;
        end else begin
            rx_valid<=0;baud_done<=0;line_error<=0;bus_error<=0;
            case(state)
              IDLE: begin
                  if(baud_valid) begin
                      divisor<=baud_divisor;configured<=0;configuring<=1;config_step<=0;
                      op<=CONFIG;wr<=1;cmd_addr<=13'h100c;cmd_wdata<=32'h83;state<=SEND;
                  end else if(configuring) begin
                      op<=CONFIG;wr<=1;state<=SEND;
                      case(config_step)
                        1:begin cmd_addr<=13'h1000;cmd_wdata<={24'd0,divisor[7:0]};end
                        2:begin cmd_addr<=13'h1004;cmd_wdata<={24'd0,divisor[15:8]};end
                        3:begin cmd_addr<=13'h100c;cmd_wdata<=3;end
                        4:begin cmd_addr<=13'h1004;cmd_wdata<=0;end
                        default:begin cmd_addr<=13'h1008;cmd_wdata<=7;end
                      endcase
                  end else if(configured) begin op<=STATUS;wr<=0;cmd_addr<=13'h1014;state<=SEND;end
              end
              SEND: if(cmd_ready) state<=RESPONSE;
              RESPONSE: if(rsp_valid) begin
                  state<=IDLE;
                  if(rsp_resp!=0) begin
                      bus_error<=1;bus_error_count<=bus_error_count+1;configured<=0;configuring<=0;
                  end else case(op)
                    CONFIG: if(config_step==5) begin configuring<=0;configured<=1;baud_done<=1;end
                            else config_step<=config_step+1;
                    STATUS: begin
                        status<=rsp_rdata[7:0];
                        if(|rsp_rdata[4:1]) begin
                            line_error<=1;line_error_count<=line_error_count+1;
                            op<=FLUSH;wr<=1;cmd_addr<=13'h1008;cmd_wdata<=3;state<=SEND;
                        end else if(rsp_rdata[0]) begin op<=RECEIVE;wr<=0;cmd_addr<=13'h1000;state<=SEND;end
                        else if(tx_valid && rsp_rdata[5]) begin
                            op<=TRANSMIT;wr<=1;cmd_addr<=13'h1000;cmd_wdata<={24'd0,tx_data};state<=SEND;
                        end
                    end
                    RECEIVE:begin rx_valid<=1;rx_data<=rsp_rdata[7:0];rx_count<=rx_count+1;end
                    default:;
                  endcase
              end
              default:state<=IDLE;
            endcase
        end
    end
endmodule
