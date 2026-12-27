`timescale 1ns/1ps
// Dedicated AXI4-Lite link to AMD AXI Quad SPI. Both clocks are 100 MHz.
// req_tx byte zero is bits [7:0]. RX includes the command-phase dummy byte.
// Watchdog resets ONLY this dedicated SPI/AXI link, never a shared interconnect.
module bmp585_spi_transport #(
    parameter int WATCHDOG_CYCLES=200_000, RESET_CYCLES=32,
        FIFO_SETTLE_CYCLES=64, CS_GAP_CYCLES=128
)(
    input logic clk,resetn,req_valid,
    output wire req_ready,
    input logic [4:0] req_length,
    input logic [127:0] req_tx,
    output logic done,
    output logic [7:0] error_code,
    output logic [127:0] rx_bytes,
    output wire transport_resetn,
    output wire [6:0] m_axi_awaddr,m_axi_araddr,
    output wire [31:0] m_axi_wdata,
    output wire [3:0] m_axi_wstrb,
    output wire m_axi_awvalid,m_axi_wvalid,m_axi_bready,m_axi_arvalid,m_axi_rready,
    input logic m_axi_awready,m_axi_wready,m_axi_bvalid,m_axi_arready,m_axi_rvalid,
    input logic [1:0] m_axi_bresp,m_axi_rresp,
    input logic [31:0] m_axi_rdata
);
    import bmp585_pkg::*;
    typedef enum logic [4:0] {HOLD,BOOT0,BOOT1,IDLE,PREP,SS_HIGH,FIFO_SETTLE,FILL,
        SS_LOW,RUN,POLL,EVAL,READ_RX,SAVE_RX,TAIL,RELEASE,INHIBIT,
        FINISH,COOLDOWN,CMD,RESP} state_t;
    state_t state,continuation;
    logic cmd_valid,cmd_write,cmd_ready,rsp_valid;
    logic [6:0] cmd_addr;
    logic [31:0] cmd_wdata,rsp_rdata,bus_data;
    logic [1:0] rsp_resp;
    logic [127:0] tx_latched;
    logic [4:0] length_latched;
    // A valid request is 1..16 bytes; index only visits 0..15.
    logic [3:0] index;
    logic pending_failure;
    // Preserve signed comparisons. Positive bounded counters retain an
    // explicit sign bit; exceptional parameter values keep all 32 bits.
    localparam int HOLD_COUNT_WIDTH = RESET_CYCLES > 0 ?
        ($clog2(RESET_CYCLES) + 1) : 32;
    // watchdog also increments on the failure edge, reaching CYCLES.
    // Avoid signed CYCLES+1 overflow at INT_MAX; do not truncate that edge.
    localparam int WATCHDOG_WIDTH =
        (WATCHDOG_CYCLES > 0 && WATCHDOG_CYCLES < 32'sh7fff_ffff) ?
        ($clog2(WATCHDOG_CYCLES + 1) + 1) : 32;
    localparam int TAIL_MAX_A = FIFO_SETTLE_CYCLES > CS_GAP_CYCLES ?
        FIFO_SETTLE_CYCLES : CS_GAP_CYCLES;
    localparam int TAIL_MAX = TAIL_MAX_A > 8 ? TAIL_MAX_A : 8;
    localparam int TAIL_COUNT_WIDTH =
        (FIFO_SETTLE_CYCLES > 0 && CS_GAP_CYCLES > 0) ?
        ($clog2(TAIL_MAX) + 1) : 32;
    logic signed [HOLD_COUNT_WIDTH-1:0] hold_count;
    logic signed [WATCHDOG_WIDTH-1:0] watchdog;
    logic signed [TAIL_COUNT_WIDTH-1:0] tail_count;
    assign transport_resetn=resetn && state!=HOLD;
    assign req_ready=resetn && state==IDLE;
    bmp585_axi_lite_master #(.ADDR_WIDTH(7)) u_axi(
        .clk(clk),.resetn(transport_resetn),.cmd_valid(cmd_valid),.cmd_ready(cmd_ready),
        .cmd_write(cmd_write),.cmd_addr(cmd_addr),.cmd_wdata(cmd_wdata),.cmd_wstrb(4'hF),
        .rsp_valid(rsp_valid),.rsp_ready(1'b1),.rsp_rdata(rsp_rdata),.rsp_resp(rsp_resp),.*);
    task automatic issue(input logic wr,input logic [6:0] addr,
        input logic [31:0] data,input state_t next_state);
        cmd_valid<=1;cmd_write<=wr;cmd_addr<=addr;cmd_wdata<=data;
        continuation<=next_state;state<=CMD;
    endtask
    task automatic fail(input logic [7:0] code);
        error_code<=code;pending_failure<=1;hold_count<=0;
        cmd_valid<=0;state<=HOLD;
    endtask
    always_ff @(posedge clk) begin
        if(!resetn) begin
            state<=HOLD;continuation<=IDLE;hold_count<=0;watchdog<=0;tail_count<=0;
            pending_failure<=0;done<=0;error_code<=0;rx_bytes<=0;tx_latched<=0;
            length_latched<=0;index<=0;cmd_valid<=0;cmd_write<=0;cmd_addr<=0;cmd_wdata<=0;bus_data<=0;
        end else begin
            done<=0;
            if(state==HOLD || state==IDLE) watchdog<=0;
            else watchdog<=watchdog+1;
            if(state!=HOLD && state!=IDLE && watchdog>=WATCHDOG_CYCLES-1)
                fail(ERR_TRANSPORT_TIMEOUT);
            else case(state)
              HOLD: begin
                  cmd_valid<=0;
                  if(hold_count>=RESET_CYCLES-1) begin
                      hold_count<=0;state<=BOOT0;
                      if(pending_failure) begin done<=1;pending_failure<=0;end
                  end else hold_count<=hold_count+1;
              end
              BOOT0: issue(1,7'h60,32'h000001FE,BOOT1);
              BOOT1: issue(1,7'h70,32'h1,IDLE);
              IDLE: if(req_valid) begin
                  error_code<=0;rx_bytes<=0;
                  if(req_length==0 || req_length>16) begin error_code<=ERR_LENGTH;done<=1;end
                  else begin tx_latched<=req_tx;length_latched<=req_length;index<=0;state<=PREP;end
              end
              PREP: issue(1,7'h60,32'h000001FE,SS_HIGH);
              SS_HIGH: begin
                  tail_count<=0;issue(1,7'h70,32'h1,FIFO_SETTLE);
              end
              // SPICR reset bits self-clear before the internal XPM FIFO has
              // completed its reset. Keep both clocks running and wait before
              // writing DTR: AXI acknowledgement alone does not prove storage.
              FIFO_SETTLE: if(tail_count>=FIFO_SETTLE_CYCLES-1) state<=FILL;
                  else tail_count<=tail_count+1;
              FILL: begin
                  issue(1,7'h68,{24'b0,tx_latched[index*8 +: 8]},
                      index==length_latched-1 ? SS_LOW : FILL);
                  index<=index==length_latched-1 ? 0 : index+1'b1;
              end
              SS_LOW: issue(1,7'h70,32'h0,RUN);
              RUN: issue(1,7'h60,32'h0000009E,POLL);
              POLL: issue(0,7'h64,0,EVAL);
              EVAL: begin
                  if(bus_data[4]) fail(ERR_SPI);
                  else state<=bus_data[0] ? POLL : READ_RX;
              end
              READ_RX: issue(0,7'h6C,0,SAVE_RX);
              SAVE_RX: begin
                  rx_bytes[index*8 +: 8]<=bus_data[7:0];
                  if(index==length_latched-1) begin tail_count<=0;state<=TAIL;end
                  else begin index<=index+1'b1;state<=POLL;end
              end
              TAIL: if(tail_count==7) state<=RELEASE; else tail_count<=tail_count+1;
              RELEASE: issue(1,7'h70,32'h1,INHIBIT);
              INHIBIT: begin tail_count<=0;issue(1,7'h60,32'h0000019E,COOLDOWN);end
              COOLDOWN: if(tail_count>=CS_GAP_CYCLES-1) state<=FINISH; else tail_count<=tail_count+1;
              FINISH: begin done<=1;state<=IDLE;end
              CMD: if(cmd_ready) begin cmd_valid<=0;state<=RESP;end
              RESP: if(rsp_valid) begin
                  if(rsp_resp!=0) fail(ERR_AXI);
                  else begin bus_data<=rsp_rdata;state<=continuation;end
              end
              default: fail(ERR_SPI);
            endcase
        end
    end
endmodule

