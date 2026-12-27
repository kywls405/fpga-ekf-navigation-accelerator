`timescale 1ns/1ps
// Direct, dedicated AXI link to one UART16550. A watchdog resets BOTH ends
// of this isolated link. Do not connect to a shared AXI fabric without isolation.
module max_m10s_frontend #(
    parameter int CLK_HZ=100_000_000,
    parameter int FIFO_DEPTH=16,
    parameter int BOOT_CYCLES=20_000_000,
    parameter int RESPONSE_CYCLES=150_000_000,
    parameter int POLL_CYCLES=100_000_000,
    parameter int GAP_CYCLES=10_000_000,
    parameter int BUS_TIMEOUT_CYCLES=200_000,
    parameter bit PROFILE_10HZ=0,
    parameter logic [31:0] UART_BASEADDR=0
)(
    input logic aclk,aresetn,
    input logic [63:0] time_ticks,
    input logic gnss_pps,
    output wire transport_resetn,
    output wire [31:0] m_axi_awaddr,m_axi_araddr,m_axi_wdata,
    output wire [2:0] m_axi_awprot,m_axi_arprot,
    output wire [3:0] m_axi_wstrb,
    output wire m_axi_awvalid,m_axi_wvalid,m_axi_bready,m_axi_arvalid,m_axi_rready,
    input logic m_axi_awready,m_axi_wready,m_axi_bvalid,m_axi_arready,m_axi_rvalid,
    input logic [1:0] m_axi_bresp,m_axi_rresp,
    input logic [31:0] m_axi_rdata,
    output wire [1023:0] m_axis_tdata,
    output wire [127:0] m_axis_tkeep,
    output wire m_axis_tvalid,m_axis_tlast,
    input logic m_axis_tready,
    output wire link_found,audit_complete,have_record,
    output wire [31:0] detected_baud,scan_count,query_timeouts,
    output wire [319:0] version_text,
    output wire [239:0] firmware_text,protocol_text,
    output wire [767:0] config_values,
    output wire [23:0] config_valid,
    output wire [7:0] profile_status,profile_step,profile_error,
    output wire [1023:0] latest_record,
    output wire [31:0] packet_count,fix_count,duplicate_count,bad_nav_length_count,
    output wire [31:0] checksum_errors,length_errors,gap_errors,
    output wire [31:0] rx_count,line_error_count,bus_error_count,
    output wire [31:0] fifo_drop_count,
    output wire [$clog2(FIFO_DEPTH+1)-1:0] fifo_level,
    output logic [31:0] watchdog_count,pps_count,sat_count,
    output logic pps_seen,
    output logic [63:0] pps_ticks,
    output wire [31:0] sat_itow,
    output wire [7:0] sat_list_mask,sat_track_mask,sat_used_mask,sat_num_svs,sat_used_svs
);
    wire cmd_valid,cmd_ready,cmd_write,rsp_valid,rsp_ready;
    wire [12:0] cmd_addr,local_awaddr,local_araddr;
    wire [31:0] cmd_wdata,rsp_rdata;
    wire [1:0] rsp_resp;
    wire baud_valid,baud_ready,baud_done;
    wire [15:0] baud_divisor;
    wire tx_valid,tx_ready,tx_start,tx_busy,tx_done,rx_valid,line_error,bus_error,parser_clear;
    wire [7:0] tx_data,rx_data,tx_class,tx_id;
    wire [15:0] tx_len;
    wire [127:0] tx_payload;
    wire packet_valid,parser_busy,record_push,sat_valid;
    wire [7:0] packet_class,packet_id;
    wire [15:0] packet_len;
    wire [4095:0] packet_payload;
    wire [63:0] packet_start_ticks,packet_done_ticks;
    logic [5:0] reset_hold;
    logic [31:0] bus_timer;
    (* ASYNC_REG="TRUE" *) logic [1:0] pps_sync;
    logic pps_last;
    assign transport_resetn=aresetn && reset_hold==0;
    assign m_axi_awaddr=UART_BASEADDR+{19'd0,local_awaddr};
    assign m_axi_araddr=UART_BASEADDR+{19'd0,local_araddr};
    assign m_axi_awprot=0;assign m_axi_arprot=0;assign m_axi_wstrb=4'hf;
    always_ff @(posedge aclk) begin
        if(!aresetn) begin reset_hold<=32;bus_timer<=0;watchdog_count<=0;end
        else if(reset_hold!=0) begin reset_hold<=reset_hold-1'b1;bus_timer<=0;end
        else if(bus_error || (!cmd_ready && bus_timer>=BUS_TIMEOUT_CYCLES-1)) begin
            reset_hold<=32;bus_timer<=0;watchdog_count<=watchdog_count+1;
        end else if(cmd_ready) bus_timer<=0;else bus_timer<=bus_timer+1;
    end
    always_ff @(posedge aclk) begin
        if(!aresetn) begin pps_sync<=0;pps_last<=0;pps_seen<=0;pps_ticks<=0;pps_count<=0;sat_count<=0;end
        else begin
            pps_sync<={pps_sync[0],gnss_pps};pps_last<=pps_sync[1];
            if(pps_sync[1] && !pps_last) begin pps_seen<=1;pps_ticks<=time_ticks;pps_count<=pps_count+1;end
            if(sat_valid) sat_count<=sat_count+1;
        end
    end
    max_m10s_axi_lite_master u_master(.clk(aclk),.resetn(transport_resetn),.cmd_wstrb(4'hf),
        .m_axi_awaddr(local_awaddr),.m_axi_araddr(local_araddr),.m_axi_wstrb(),.*);
    max_m10s_uart16550 u_transport(.clk(aclk),.resetn(transport_resetn),.*);
    max_m10s_audit #(.CLK_HZ(CLK_HZ),.BOOT_CYCLES(BOOT_CYCLES),.RESPONSE_CYCLES(RESPONSE_CYCLES),
        .POLL_CYCLES(POLL_CYCLES),.PROFILE_10HZ(PROFILE_10HZ)) u_audit(.clk(aclk),.resetn(transport_resetn),
        .cfg_event(),.cfg_event_index(),.cfg_event_value(),.cfg_event_ok(),.*);
    max_m10s_ubx_tx u_tx(.clk(aclk),.resetn(transport_resetn),.start(tx_start),
        .msg_class(tx_class),.msg_id(tx_id),.msg_len(tx_len),.msg_payload(tx_payload),
        .busy(tx_busy),.byte_valid(tx_valid),.byte_ready(tx_ready),.byte_data(tx_data),.done(tx_done));
    max_m10s_ubx_rx #(.GAP_CYCLES(GAP_CYCLES)) u_rx(.clk(aclk),.resetn(transport_resetn),
        .abort_stream(parser_clear || line_error),.byte_valid(rx_valid),.byte_data(rx_data),.busy(parser_busy),.*);
    max_m10s_nav_records #(.OBSERVE_ONLY(!PROFILE_10HZ)) u_records(.clk(aclk),.resetn(aresetn),.*);
    max_m10s_record_fifo #(.DEPTH(FIFO_DEPTH)) u_fifo(.clk(aclk),.resetn(aresetn),
        .push(record_push),.record_data(latest_record),.drop_count(fifo_drop_count),.level(fifo_level),.*);
endmodule
