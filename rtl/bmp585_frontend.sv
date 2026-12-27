`timescale 1ns/1ps
// Active BAR3: pressure binary32 mbar (=hPa), temperature binary32 degC.
// No altitude, reference/config/INIT handshake or independent clock/epoch is exposed.
module bmp585_frontend #(
    parameter int FIFO_DEPTH=16,WATCHDOG_CYCLES=200_000,
        POWER_WAIT_CYCLES=500_000,RESET_WAIT_CYCLES=400_000,
        STANDBY_WAIT_CYCLES=300_000,SAMPLE_PERIOD_CYCLES=1_300_000,
        CONVERSION_TIMEOUT_CYCLES=1_000_000,NVM_TIMEOUT_CYCLES=300_000,
        RETRY_WAIT_CYCLES=1_000_000
)(
    input logic aclk,aresetn,enable,baro_int,
    input logic [63:0] time_ticks,
    output wire transport_resetn,
    output wire [6:0] m_axi_awaddr,m_axi_araddr,
    output wire [31:0] m_axi_wdata,
    output wire [3:0] m_axi_wstrb,
    output wire m_axi_awvalid,m_axi_wvalid,m_axi_bready,m_axi_arvalid,m_axi_rready,
    input logic m_axi_awready,m_axi_wready,m_axi_bvalid,m_axi_arready,m_axi_rvalid,
    input logic [1:0] m_axi_bresp,m_axi_rresp,
    input logic [31:0] m_axi_rdata,
    output wire [511:0] m_axis_tdata,
    output wire [63:0] m_axis_tkeep,
    output wire m_axis_tvalid,m_axis_tlast,
    input logic m_axis_tready,
    output wire initialized,busy,result_pulse,latest_valid,
    output wire [7:0] latest_code,latest_id,
    output wire [31:0] latest_number,success_count,error_count,missed_slots,fifo_drop_count,
    output wire [$clog2(FIFO_DEPTH+1)-1:0] fifo_level,
    output wire [511:0] latest_record,
    output wire [63:0] latest_trigger_ticks,latest_ready_ticks,latest_done_ticks,
    output wire [31:0] latest_period_ticks
);
    wire native_result_pulse,native_busy,conversion_busy;
    wire [511:0] native_record;
    // Diagnostic-only internal counter. The rate-preserving path must keep this zero.
    logic [31:0] conversion_drop_count;
    always_ff @(posedge aclk)
        if(!aresetn)conversion_drop_count<=0;
        else if(native_result_pulse && conversion_busy)conversion_drop_count<=conversion_drop_count+1;

    bmp585_native_frontend #(.ENABLE_FIFO(0),.FIFO_DEPTH(FIFO_DEPTH),
        .WATCHDOG_CYCLES(WATCHDOG_CYCLES),.POWER_WAIT_CYCLES(POWER_WAIT_CYCLES),
        .RESET_WAIT_CYCLES(RESET_WAIT_CYCLES),.STANDBY_WAIT_CYCLES(STANDBY_WAIT_CYCLES),
        .SAMPLE_PERIOD_CYCLES(SAMPLE_PERIOD_CYCLES),.CONVERSION_TIMEOUT_CYCLES(CONVERSION_TIMEOUT_CYCLES),
        .NVM_TIMEOUT_CYCLES(NVM_TIMEOUT_CYCLES),.RETRY_WAIT_CYCLES(RETRY_WAIT_CYCLES)) u_native(
        .aclk(aclk),.aresetn(aresetn),.enable(enable),.baro_int(baro_int),.time_ticks(time_ticks),
        .transport_resetn(transport_resetn),.m_axi_awaddr(m_axi_awaddr),.m_axi_araddr(m_axi_araddr),
        .m_axi_wdata(m_axi_wdata),.m_axi_wstrb(m_axi_wstrb),
        .m_axi_awvalid(m_axi_awvalid),.m_axi_wvalid(m_axi_wvalid),.m_axi_bready(m_axi_bready),
        .m_axi_arvalid(m_axi_arvalid),.m_axi_rready(m_axi_rready),
        .m_axi_awready(m_axi_awready),.m_axi_wready(m_axi_wready),.m_axi_bvalid(m_axi_bvalid),
        .m_axi_arready(m_axi_arready),.m_axi_rvalid(m_axi_rvalid),
        .m_axi_bresp(m_axi_bresp),.m_axi_rresp(m_axi_rresp),.m_axi_rdata(m_axi_rdata),
        .m_axis_tdata(),.m_axis_tkeep(),.m_axis_tvalid(),.m_axis_tlast(),.m_axis_tready(1'b1),
        .initialized(initialized),.busy(native_busy),.result_pulse(native_result_pulse),
        .latest_record(native_record),.success_count(success_count),.error_count(error_count),
        .missed_slots(missed_slots),.fifo_drop_count(),.fifo_level(),
        .latest_valid(),.latest_code(),.latest_id(),.latest_number(),
        .latest_trigger_ticks(),.latest_ready_ticks(),.latest_done_ticks(),.latest_period_ticks());
    bmp585_si_converter u_conversion(.clk(aclk),.resetn(aresetn),.start(native_result_pulse),
        .source_record(native_record),.busy(conversion_busy),.done(result_pulse),.record_out(latest_record));
    assign busy=native_busy || conversion_busy;
    assign latest_code=latest_record[39:32];assign latest_valid=latest_record[40];
    assign latest_id=latest_record[55:48];assign latest_number=latest_record[95:64];
    assign latest_trigger_ticks=latest_record[255:192];assign latest_ready_ticks=latest_record[319:256];
    assign latest_done_ticks=latest_record[383:320];assign latest_period_ticks=latest_record[415:384];
    bmp585_record_fifo #(.DEPTH(FIFO_DEPTH)) u_fifo(
        .clk(aclk),.resetn(aresetn),.push(result_pulse),.record_data(latest_record),
        .drop_count(fifo_drop_count),.level(fifo_level),.*);
endmodule

// Exact rational pressure conversion followed by IEEE754 round-to-nearest-even.
// Five registered, constant-shift normalization stages replace the old single-cycle
// priority/variable-exponent/barrel-shift path. Source timestamps remain untouched.
module bmp585_si_converter(
    input logic clk,resetn,start,
    input logic [511:0] source_record,
    output wire busy,output logic done,output logic [511:0] record_out
);
    import bmp585_pkg::*;
    typedef enum logic [3:0] {IDLE,NORM16,NORM8,NORM4,NORM2,NORM1,SCALE,
        TEMP_ROUND,TEMP_PACK,DIVIDE,PRESS_ROUND,PRESS_PACK,PUBLISH} state_t;
    state_t state;
    logic [511:0] packet;
    // Normalized temperature is dead after TEMP_ROUND; reuse its register
    // for the rounded significand through TEMP_PACK, retaining all 25 bits.
    logic [31:0] temp_normalized;
    logic [4:0] pressure_msb,temp_msb;
    logic pressure_zero,temp_zero,temp_negative;
    logic [7:0] temp_exponent;
    // Normalization and division do not overlap. Low 32 bits first hold
    // normalized pressure; SCALE then loads the original 40-bit numerator.
    logic [39:0] numerator;
    // PRESS_ROUND overwrites the completed quotient for PRESS_PACK.
    logic [24:0] quotient;
    logic [12:0] remainder;
    logic [5:0] remaining;
    logic [7:0] ieee_exponent;
    wire [13:0] trial={remainder,numerator[39]};
    wire subtract_denominator=trial>=14'd6400;
    wire [12:0] next_remainder=subtract_denominator ? trial-14'd6400 : trial;
    wire [24:0] next_quotient={quotient[23:0],subtract_denominator};
    assign busy=state!=IDLE;
    always_ff @(posedge clk) begin
        if(!resetn) begin
            state<=IDLE;packet<=0;record_out<=0;done<=0;
            temp_normalized<=0;pressure_msb<=0;temp_msb<=0;
            pressure_zero<=0;temp_zero<=0;temp_negative<=0;
            temp_exponent<=0;
            numerator<=0;quotient<=0;remainder<=0;remaining<=0;ieee_exponent<=0;
        end else begin
            done<=0;
            case(state)
              IDLE: if(start) begin
                  packet<=source_record;packet[31:0]<=SI_RECORD_MAGIC;packet[63:56]<=SI_RECORD_VERSION;
                  packet[159:96]<=0;
                  numerator<={8'd0,source_record[159:128]};
                  pressure_zero<=source_record[159:128]==0;pressure_msb<=31;
                  temp_normalized<=source_record[127] ? (~source_record[127:96]+32'd1) : source_record[127:96];
                  temp_zero<=source_record[127:96]==0;temp_negative<=source_record[127];temp_msb<=31;
                  state<=NORM16;
              end
              NORM16: begin
                  if(numerator[31:16]==0)begin numerator<={8'd0,(numerator[31:0]<<16)};pressure_msb<=pressure_msb-16;end
                  if(temp_normalized[31:16]==0)begin temp_normalized<=temp_normalized<<16;temp_msb<=temp_msb-16;end
                  state<=NORM8;
              end
              NORM8: begin
                  if(numerator[31:24]==0)begin numerator<={8'd0,(numerator[31:0]<<8)};pressure_msb<=pressure_msb-8;end
                  if(temp_normalized[31:24]==0)begin temp_normalized<=temp_normalized<<8;temp_msb<=temp_msb-8;end
                  state<=NORM4;
              end
              NORM4: begin
                  if(numerator[31:28]==0)begin numerator<={8'd0,(numerator[31:0]<<4)};pressure_msb<=pressure_msb-4;end
                  if(temp_normalized[31:28]==0)begin temp_normalized<=temp_normalized<<4;temp_msb<=temp_msb-4;end
                  state<=NORM2;
              end
              NORM2: begin
                  if(numerator[31:30]==0)begin numerator<={8'd0,(numerator[31:0]<<2)};pressure_msb<=pressure_msb-2;end
                  if(temp_normalized[31:30]==0)begin temp_normalized<=temp_normalized<<2;temp_msb<=temp_msb-2;end
                  state<=NORM1;
              end
              NORM1: begin
                  if(!numerator[31])begin numerator<={8'd0,(numerator[31:0]<<1)};pressure_msb<=pressure_msb-1;end
                  if(!temp_normalized[31])begin temp_normalized<=temp_normalized<<1;temp_msb<=temp_msb-1;end
                  state<=SCALE;
              end
              SCALE: begin
                  // 6400 = 1.5625 * 2^12. Normalized pressure has bit31 set.
                  // Comparing to 0xC8000000 needs only its five upper bits.
                  if(numerator[31:27]>=5'd25) begin
                      numerator<={4'b0,numerator[31:0],4'b0};
                      ieee_exponent<={3'b0,pressure_msb}+8'd115;
                  end else begin
                      numerator<={3'b0,numerator[31:0],5'b0};
                      ieee_exponent<={3'b0,pressure_msb}+8'd114;
                  end
                  quotient<=0;remainder<=0;remaining<=39;
                  temp_exponent<={3'b0,temp_msb}+8'd111; // msb - Q16 + IEEE bias
                  state<=TEMP_ROUND;
              end
              TEMP_ROUND: begin
                  temp_normalized<={7'd0,({1'b0,temp_normalized[31:8]}+
                      ((temp_normalized[7] && ((|temp_normalized[6:0]) ||
                        temp_normalized[8])) ? 25'd1 : 25'd0))};
                  state<=TEMP_PACK;
              end
              TEMP_PACK: begin
                  if(temp_zero)packet[127:96]<=0;
                  else if(temp_normalized[24])
                      packet[127:96]<={temp_negative,temp_exponent+8'd1,temp_normalized[23:1]};
                  else packet[127:96]<={temp_negative,temp_exponent,temp_normalized[22:0]};
                  state<=pressure_zero ? PUBLISH : DIVIDE;
              end
              DIVIDE: begin
                  numerator<=numerator<<1;quotient<=next_quotient;remainder<=next_remainder;
                  if(remaining==0)state<=PRESS_ROUND;
                  else remaining<=remaining-1;
              end
              PRESS_ROUND: begin
                  quotient<=quotient+((remainder>3200 ||
                      (remainder==3200 && quotient[0])) ? 25'd1 : 25'd0);
                  state<=PRESS_PACK;
              end
              PRESS_PACK: begin
                  if(quotient[24])
                      packet[159:128]<={1'b0,ieee_exponent+8'd1,quotient[23:1]};
                  else packet[159:128]<={1'b0,ieee_exponent,quotient[22:0]};
                  state<=PUBLISH;
              end
              PUBLISH:begin record_out<=packet;done<=1;state<=IDLE;end
              default:state<=IDLE;
            endcase
        end
    end
endmodule

module bmp585_native_frontend #(
    parameter bit ENABLE_FIFO=1,
    parameter int FIFO_DEPTH=16,WATCHDOG_CYCLES=200_000,
        POWER_WAIT_CYCLES=500_000,RESET_WAIT_CYCLES=400_000,
        STANDBY_WAIT_CYCLES=300_000,SAMPLE_PERIOD_CYCLES=1_300_000,
        CONVERSION_TIMEOUT_CYCLES=1_000_000,NVM_TIMEOUT_CYCLES=300_000,
        RETRY_WAIT_CYCLES=1_000_000
)(
    input logic aclk,aresetn,enable,baro_int,
    input logic [63:0] time_ticks,
    output wire transport_resetn,
    output wire [6:0] m_axi_awaddr,m_axi_araddr,
    output wire [31:0] m_axi_wdata,
    output wire [3:0] m_axi_wstrb,
    output wire m_axi_awvalid,m_axi_wvalid,m_axi_bready,m_axi_arvalid,m_axi_rready,
    input logic m_axi_awready,m_axi_wready,m_axi_bvalid,m_axi_arready,m_axi_rvalid,
    input logic [1:0] m_axi_bresp,m_axi_rresp,
    input logic [31:0] m_axi_rdata,
    output wire [511:0] m_axis_tdata,
    output wire [63:0] m_axis_tkeep,
    output wire m_axis_tvalid,m_axis_tlast,
    input logic m_axis_tready,
    output wire initialized,busy,result_pulse,latest_valid,
    output wire [7:0] latest_code,latest_id,
    output wire [31:0] latest_number,success_count,error_count,missed_slots,fifo_drop_count,
    output wire [$clog2(FIFO_DEPTH+1)-1:0] fifo_level,
    output wire [511:0] latest_record,
    output wire [63:0] latest_trigger_ticks,latest_ready_ticks,latest_done_ticks,
    output wire [31:0] latest_period_ticks
);
    (* ASYNC_REG="TRUE" *) logic [1:0] int_sync;
    logic int_previous;
    wire drdy_event=int_sync[1] && !int_previous;
    always_ff @(posedge aclk) begin
        if(!aresetn) begin int_sync<=0;int_previous<=0;end
        else begin int_sync<={int_sync[0],baro_int};int_previous<=int_sync[1];end
    end
    wire req_valid,req_ready,transport_done;
    wire [4:0] req_length;
    wire [127:0] req_tx,rx_bytes;
    wire [7:0] transport_error;
    bmp585_spi_transport #(.WATCHDOG_CYCLES(WATCHDOG_CYCLES)) u_transport(
        .clk(aclk),.resetn(aresetn),.done(transport_done),.error_code(transport_error),.*);
    bmp585_acquisition #(.POWER_WAIT_CYCLES(POWER_WAIT_CYCLES),.RESET_WAIT_CYCLES(RESET_WAIT_CYCLES),
        .STANDBY_WAIT_CYCLES(STANDBY_WAIT_CYCLES),.SAMPLE_PERIOD_CYCLES(SAMPLE_PERIOD_CYCLES),
        .CONVERSION_TIMEOUT_CYCLES(CONVERSION_TIMEOUT_CYCLES),.NVM_TIMEOUT_CYCLES(NVM_TIMEOUT_CYCLES),
        .RETRY_WAIT_CYCLES(RETRY_WAIT_CYCLES)) u_acquisition(
        .clk(aclk),.resetn(aresetn),.*);
    assign latest_code=latest_record[39:32];
    assign latest_valid=latest_record[40];assign latest_id=latest_record[55:48];
    assign latest_number=latest_record[95:64];
    assign latest_trigger_ticks=latest_record[255:192];
    assign latest_ready_ticks=latest_record[319:256];
    assign latest_done_ticks=latest_record[383:320];
    assign latest_period_ticks=latest_record[415:384];
    generate if(ENABLE_FIFO) begin : g_native_fifo
        bmp585_record_fifo #(.DEPTH(FIFO_DEPTH)) u_fifo(
            .clk(aclk),.resetn(aresetn),.push(result_pulse),.record_data(latest_record),
            .drop_count(fifo_drop_count),.level(fifo_level),.*);
    end else begin : g_no_native_fifo
        assign fifo_drop_count=0;assign fifo_level=0;
        assign m_axis_tdata=0;assign m_axis_tkeep=64'hffff_ffff_ffff_ffff;
        assign m_axis_tvalid=0;assign m_axis_tlast=1;
    end endgenerate
endmodule
