// HUB1 raw acquisition trace. Independent bounded FIFO; never drives TREADY.
// This format is separate from debug_uart's EKF-result protocol.
module sensor_hub_raw_uart #(
    parameter integer CLK_HZ=100000000,BAUD=2000000,FIFO_DEPTH=16
)(
    input wire aclk,aresetn,enable,accept,
    input wire [7:0] source,
    input wire [1023:0] data,
    input wire [127:0] keep,
    input wire last,
    input wire [63:0] time_ticks,
    output wire uart_tx,
    output logic [31:0] attempt_count,drop_count,disabled_count,sent_count,
    output logic frame_start,frame_done,
    output logic [1311:0] tx_snapshot,
    output logic [7:0] tx_length,
    output logic [$clog2(FIFO_DEPTH+1)-1:0] fifo_level
);
    import sensor_hub_pkg::*;
    localparam integer PW=FIFO_DEPTH>1?$clog2(FIFO_DEPTH):1;
    localparam integer RECOVERY_CYCLES=((CLK_HZ+BAUD/2)/BAUD)*12;
    localparam integer RW=$clog2(RECOVERY_CYCLES+1);
    typedef enum logic [2:0] {RECOVER,IDLE,CRC,SEND,WAIT_BYTE} state_t;
    state_t state;
    logic [RW-1:0] recovery_count;
    (* ram_style="distributed" *) logic [1279:0] memory[0:FIFO_DEPTH-1];
    logic [PW-1:0] rd_ptr,wr_ptr;
    logic [1279:0] incoming;
    logic is_gnss[0:FIFO_DEPTH-1];
    logic [7:0] byte_index,body_length;
    logic [31:0] crc;
    wire pop=aresetn && state==IDLE && fifo_level!=0;
    wire push=accept && enable && source_ok(source);
    wire enqueue=push && (fifo_level<FIFO_DEPTH || pop);
    wire tx_busy,tx_done;
    wire tx_start=aresetn && state==SEND && !tx_busy;
    wire [7:0] tx_byte=tx_snapshot[byte_index*8+:8];
    always_comb begin
        incoming=0;
        incoming[31:0]=32'h31425548; // bytes HUB1
        incoming[39:32]=1;
        incoming[47:40]=source;
        // bit1 means native acquisition/test consumer, never an EKF result.
        incoming[55:48]={5'b0,format_ok(source,data,keep,last),1'b1,
            format_ok(source,data,keep,last) && native_valid(source,data)};
        incoming[63:56]=8'(payload_bytes(source));
        incoming[95:64]=attempt_count+1;
        incoming[127:96]=source_sequence(source,data);
        incoming[191:128]=source_timestamp(source,data);
        incoming[255:192]=time_ticks;
        incoming[1279:256]=data;
    end
    debug_uart_tx_8n1 #(.CLK_HZ(CLK_HZ),.BAUD(BAUD)) u_tx(
        .aclk(aclk),.aresetn(aresetn),.start(tx_start),.data(tx_byte),
        .tx(uart_tx),.busy(tx_busy),.done(tx_done));
    initial if(FIFO_DEPTH<2 || FIFO_DEPTH>256) $fatal(1,"Invalid trace FIFO depth");
    always_ff @(posedge aclk) begin
        if(!aresetn) begin
            state<=RECOVER;recovery_count<=0;rd_ptr<=0;wr_ptr<=0;fifo_level<=0;
            attempt_count<=0;drop_count<=0;disabled_count<=0;sent_count<=0;
            frame_start<=0;frame_done<=0;tx_snapshot<=0;tx_length<=0;
            byte_index<=0;body_length<=0;crc<=32'hffffffff;
        end else begin
            frame_start<=0;frame_done<=0;
            if(accept) begin
                attempt_count<=attempt_count+1;
                if(!enable) disabled_count<=disabled_count+1;
                else if(!source_ok(source) || !enqueue) drop_count<=drop_count+1;
            end
            if(enqueue) begin
                memory[wr_ptr]<=incoming;
                is_gnss[wr_ptr]<=source==SOURCE_GNSS;
                wr_ptr<=wr_ptr==FIFO_DEPTH-1?'0:wr_ptr+1'b1;
            end
            if(pop) rd_ptr<=rd_ptr==FIFO_DEPTH-1?'0:rd_ptr+1'b1;
            case({enqueue,pop})
              2'b10:fifo_level<=fifo_level+1'b1;
              2'b01:fifo_level<=fifo_level-1'b1;
              default:;
            endcase
            case(state)
              // Allow an external UART receiver to finish an aborted character
              // before the first byte of the new reset epoch is transmitted.
              RECOVER: if(recovery_count==RECOVERY_CYCLES-1) state<=IDLE;
                  else recovery_count<=recovery_count+1'b1;
              IDLE: if(pop) begin
                  tx_snapshot<={32'b0,memory[rd_ptr]};tx_length<=is_gnss[rd_ptr] ? 8'd164 : 8'd100;
                  body_length<=is_gnss[rd_ptr] ? 8'd160 : 8'd96;byte_index<=0;
                  crc<=32'hffffffff;state<=CRC;
              end
              CRC: begin
                  crc<=crc_byte(crc,tx_byte);
                  if(byte_index==body_length-1) begin
                      // The two legal lengths have two constant CRC locations.
                      if(body_length==8'd160) tx_snapshot[1280+:32]<=~crc_byte(crc,tx_byte);
                      else tx_snapshot[768+:32]<=~crc_byte(crc,tx_byte);
                      byte_index<=0;frame_start<=1;state<=SEND;
                  end else byte_index<=byte_index+1'b1;
              end
              SEND: if(!tx_busy) state<=WAIT_BYTE;
              WAIT_BYTE: if(tx_done) begin
                  if(byte_index==tx_length-1) begin
                      frame_done<=1;sent_count<=sent_count+1;state<=IDLE;
                  end else begin byte_index<=byte_index+1'b1;state<=SEND;end
              end
              default:state<=IDLE;
            endcase
        end
    end
endmodule

