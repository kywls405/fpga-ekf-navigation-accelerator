`timescale 1ns/1ps
module icm45686_frontend #(
    parameter int FIFO_DEPTH=16, WATCHDOG_CYCLES=20_000,
        POWER_WAIT_CYCLES=1_000_000, RESET_WAIT_CYCLES=10_000_000,
        SETTING_WAIT_CYCLES=5_000_000, IREG_GAP_CYCLES=500,
        IREG_TIMEOUT_CYCLES=50_000, RETRY_WAIT_CYCLES=1_000_000,
        DRDY_TIMEOUT_CYCLES=250_000
)(
    input logic aclk,aresetn,enable,int1_n,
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
    output wire [31:0] latest_number,success_count,error_count,missed_drdy,fifo_drop_count,
    output wire [$clog2(FIFO_DEPTH+1)-1:0] fifo_level,
    output wire [511:0] latest_record,
    output wire [63:0] latest_sample_ticks,latest_done_ticks,latest_period_ticks
);
    import icm45686_pkg::*;
    (* ASYNC_REG="TRUE" *) logic [1:0] int_sync;
    logic int_previous;
    wire drdy_event=int_previous && !int_sync[1];
    always_ff @(posedge aclk) begin
        if(!aresetn) begin int_sync<=2'b11;int_previous<=1;end
        else begin int_sync<={int_sync[0],int1_n};int_previous<=int_sync[1];end
    end
    wire req_valid,req_ready,transport_done;
    wire [4:0] req_length;
    wire [127:0] req_tx,rx_bytes;
    wire [7:0] transport_error;
    wire signed [31:0] ax,ay,az,gx,gy,gz;
    wire native_result_pulse,native_valid;
    wire [7:0] native_code,native_id;
    wire [31:0] native_number;
    wire [63:0] native_sample_ticks,native_done_ticks,native_period_ticks;
    icm45686_spi_transport #(.WATCHDOG_CYCLES(WATCHDOG_CYCLES)) u_transport(
        .clk(aclk),.resetn(aresetn),.done(transport_done),.error_code(transport_error),.*);
    icm45686_acquisition #(
        .POWER_WAIT_CYCLES(POWER_WAIT_CYCLES),.RESET_WAIT_CYCLES(RESET_WAIT_CYCLES),
        .SETTING_WAIT_CYCLES(SETTING_WAIT_CYCLES),.IREG_GAP_CYCLES(IREG_GAP_CYCLES),
        .IREG_TIMEOUT_CYCLES(IREG_TIMEOUT_CYCLES),.RETRY_WAIT_CYCLES(RETRY_WAIT_CYCLES),
        .DRDY_TIMEOUT_CYCLES(DRDY_TIMEOUT_CYCLES)) u_acquisition(
        .clk(aclk),.resetn(aresetn),.sample_ticks(native_sample_ticks),
        .done_ticks(native_done_ticks),.period_ticks(native_period_ticks),
        .result_pulse(native_result_pulse),.latest_valid(native_valid),
        .latest_code(native_code),.latest_id(native_id),.latest_number(native_number),.*);

    // Capture the entire acquisition result with the six exact products.
    // Sensor/body axis mapping happens ONCE in u_acquisition. Neither six-point
    // scale nor bias is applied here. Original DRDY/done ticks are carried
    // unchanged; conversion publication time never replaces either timestamp.
    wire [511:0] native_record={missed_drdy,native_period_ticks[31:0],native_done_ticks,
        native_sample_ticks,error_count,gz,gy,gx,az,ay,ax,native_number,
        IMU_RECORD_VERSION,native_id,6'b0,initialized,native_valid,native_code,32'h31554D49};
    wire si_result_pulse;
    wire [511:0] published_record;
    wire [31:0] published_period_high;
    icm45686_si_pipeline u_si(
        .aclk(aclk),.aresetn(aresetn),.source_valid(native_result_pulse),
        .source_record(native_record),.source_period_high(native_period_ticks[63:32]),
        .result_pulse(si_result_pulse),.published_record(published_record),
        .published_period_high(published_period_high));
    assign latest_record=published_record;
    assign result_pulse=si_result_pulse;
    assign latest_valid=published_record[40];
    assign latest_code=published_record[39:32];
    // ID remains visible after initialization even before the first sample.
    assign latest_id=latest_number==0 ? native_id : published_record[55:48];
    assign latest_number=published_record[95:64];
    assign latest_sample_ticks=published_record[383:320];
    assign latest_done_ticks=published_record[447:384];
    assign latest_period_ticks={published_period_high,published_record[479:448]};
    icm45686_record_fifo #(.DEPTH(FIFO_DEPTH)) u_fifo(
        .clk(aclk),.resetn(aresetn),.push(result_pulse),.record_data(latest_record),
        .drop_count(fifo_drop_count),.level(fifo_level),.*);
endmodule

// Kept in this existing core source file so the packaged seven-file interface
// and public frontend ports do not change. Four clocked stages, initiation
// interval one; acquisition timestamps and metadata follow every stage.
module icm45686_si_pipeline(
    input logic aclk,aresetn,source_valid,
    input logic [511:0] source_record,
    input logic [31:0] source_period_high,
    output logic result_pulse,
    output logic [511:0] published_record,
    output logic [31:0] published_period_high
);
    import icm45686_pkg::*;
    logic product_valid,scan_valid,normalized_valid;
    (* shreg_extract="no" *) logic [55:0] product[0:5],scanned_product[0:5];
    (* shreg_extract="no" *) logic [5:0] leading[0:5];
    (* shreg_extract="no" *) logic [5:0] product_negative,scanned_negative;
    (* shreg_extract="no" *) si_normalized_t normalized[0:5];
    (* shreg_extract="no" *) logic [319:0] product_metadata,scanned_metadata,normalized_metadata;
    (* shreg_extract="no" *) logic [31:0] product_period_high,scanned_period_high,normalized_period_high;
    always_ff @(posedge aclk) begin
        if(!aresetn) begin
            product_valid<=0;scan_valid<=0;normalized_valid<=0;result_pulse<=0;
            product_negative<=0;scanned_negative<=0;
            product_metadata<=0;scanned_metadata<=0;normalized_metadata<=0;
            product_period_high<=0;scanned_period_high<=0;normalized_period_high<=0;
            published_period_high<=0;published_record<=0;
            published_record[31:0]<=32'h31554D49;
            published_record[63:56]<=IMU_RECORD_VERSION;
            for(integer i=0;i<6;i++) begin
                product[i]<=0;scanned_product[i]<=0;leading[i]<=0;normalized[i]<='0;
            end
        end else begin
            product_valid<=source_valid;
            scan_valid<=product_valid;
            normalized_valid<=scan_valid;
            result_pulse<=normalized_valid;
            if(source_valid) begin
                product_metadata<={source_record[511:288],source_record[95:0]};
                product_period_high<=source_period_high;
                for(integer i=0;i<6;i++) begin
                    product[i]<=si_product($signed(source_record[96+i*32+:32]),i>=3);
                    product_negative[i]<=source_record[127+i*32];
                end
            end
            if(product_valid) begin
                scanned_metadata<=product_metadata;scanned_period_high<=product_period_high;
                scanned_negative<=product_negative;
                for(integer i=0;i<6;i++) begin
                    scanned_product[i]<=product[i];leading[i]<=si_leading(product[i]);
                end
            end
            if(scan_valid) begin
                normalized_metadata<=scanned_metadata;normalized_period_high<=scanned_period_high;
                for(integer i=0;i<6;i++)
                    normalized[i]<=si_normalize(scanned_product[i],leading[i],scanned_negative[i],i>=3);
            end
            if(normalized_valid) begin
                published_record[511:288]<=normalized_metadata[319:96];
                published_record[95:0]<=normalized_metadata[95:0];
                published_period_high<=normalized_period_high;
                for(integer i=0;i<6;i++) published_record[96+i*32+:32]<=si_round(normalized[i]);
            end
        end
    end
endmodule
