`timescale 1ns/1ps
// IP Catalog wrapper: read-only default, explicit RAM-only 10 Hz opt-in.
module max_m10s_frontend_ip #(parameter FIFO_DEPTH=16,parameter PROFILE_10HZ=0)(
    (* X_INTERFACE_INFO="xilinx.com:signal:clock:1.0 aclk CLK", X_INTERFACE_PARAMETER="FREQ_HZ 100000000, ASSOCIATED_BUSIF M_AXI:M_AXIS, ASSOCIATED_RESET aresetn:transport_resetn" *)
    input wire aclk,
    (* X_INTERFACE_INFO="xilinx.com:signal:reset:1.0 aresetn RST", X_INTERFACE_PARAMETER="POLARITY ACTIVE_LOW" *)
    input wire aresetn,
    input wire [63:0] time_ticks,
    input wire gnss_pps,
    (* X_INTERFACE_INFO="xilinx.com:signal:reset:1.0 transport_resetn RST", X_INTERFACE_PARAMETER="POLARITY ACTIVE_LOW" *)
    output wire transport_resetn,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI AWADDR" *)
    output wire [31:0] m_axi_awaddr,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI ARADDR" *)
    output wire [31:0] m_axi_araddr,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI WDATA" *)
    output wire [31:0] m_axi_wdata,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI AWPROT" *)
    output wire [2:0] m_axi_awprot,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI ARPROT" *)
    output wire [2:0] m_axi_arprot,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI WSTRB" *)
    output wire [3:0] m_axi_wstrb,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI AWVALID" *)
    output wire m_axi_awvalid,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI WVALID" *)
    output wire m_axi_wvalid,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI BREADY" *)
    output wire m_axi_bready,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI ARVALID" *)
    output wire m_axi_arvalid,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI RREADY" *)
    output wire m_axi_rready,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI AWREADY" *)
    input wire m_axi_awready,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI WREADY" *)
    input wire m_axi_wready,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI BVALID" *)
    input wire m_axi_bvalid,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI ARREADY" *)
    input wire m_axi_arready,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI RVALID" *)
    input wire m_axi_rvalid,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI BRESP" *)
    input wire [1:0] m_axi_bresp,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI RRESP" *)
    input wire [1:0] m_axi_rresp,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI RDATA" *)
    input wire [31:0] m_axi_rdata,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 M_AXIS TDATA" *)
    output wire [1023:0] m_axis_tdata,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 M_AXIS TKEEP" *)
    output wire [127:0] m_axis_tkeep,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 M_AXIS TVALID" *)
    output wire m_axis_tvalid,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 M_AXIS TLAST" *)
    output wire m_axis_tlast,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 M_AXIS TREADY" *)
    input wire m_axis_tready,
    output wire link_found,
    output wire audit_complete,
    output wire have_record,
    output wire [31:0] detected_baud,
    output wire [31:0] scan_count,
    output wire [31:0] query_timeouts,
    output wire [319:0] version_text,
    output wire [239:0] firmware_text,
    output wire [239:0] protocol_text,
    output wire [767:0] config_values,
    output wire [23:0] config_valid,
    output wire [7:0] profile_status,profile_step,profile_error,
    output wire [1023:0] latest_record,
    output wire [31:0] packet_count,
    output wire [31:0] fix_count,
    output wire [31:0] duplicate_count,
    output wire [31:0] bad_nav_length_count,
    output wire [31:0] checksum_errors,
    output wire [31:0] length_errors,
    output wire [31:0] gap_errors,
    output wire [31:0] rx_count,
    output wire [31:0] line_error_count,
    output wire [31:0] bus_error_count,
    output wire [31:0] fifo_drop_count,
    output wire [$clog2(FIFO_DEPTH+1)-1:0] fifo_level,
    output wire [31:0] watchdog_count,
    output wire [31:0] pps_count,
    output wire [31:0] sat_count,
    output wire pps_seen,
    output wire [63:0] pps_ticks,
    output wire [31:0] sat_itow,
    output wire [7:0] sat_list_mask,
    output wire [7:0] sat_track_mask,
    output wire [7:0] sat_used_mask,
    output wire [7:0] sat_num_svs,
    output wire [7:0] sat_used_svs
);
    max_m10s_frontend #(.FIFO_DEPTH(FIFO_DEPTH),.PROFILE_10HZ(PROFILE_10HZ)) u_core(
        .aclk(aclk),
        .aresetn(aresetn),
        .time_ticks(time_ticks),
        .gnss_pps(gnss_pps),
        .transport_resetn(transport_resetn),
        .m_axi_awaddr(m_axi_awaddr),
        .m_axi_araddr(m_axi_araddr),
        .m_axi_wdata(m_axi_wdata),
        .m_axi_awprot(m_axi_awprot),
        .m_axi_arprot(m_axi_arprot),
        .m_axi_wstrb(m_axi_wstrb),
        .m_axi_awvalid(m_axi_awvalid),
        .m_axi_wvalid(m_axi_wvalid),
        .m_axi_bready(m_axi_bready),
        .m_axi_arvalid(m_axi_arvalid),
        .m_axi_rready(m_axi_rready),
        .m_axi_awready(m_axi_awready),
        .m_axi_wready(m_axi_wready),
        .m_axi_bvalid(m_axi_bvalid),
        .m_axi_arready(m_axi_arready),
        .m_axi_rvalid(m_axi_rvalid),
        .m_axi_bresp(m_axi_bresp),
        .m_axi_rresp(m_axi_rresp),
        .m_axi_rdata(m_axi_rdata),
        .m_axis_tdata(m_axis_tdata),
        .m_axis_tkeep(m_axis_tkeep),
        .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tlast(m_axis_tlast),
        .m_axis_tready(m_axis_tready),
        .link_found(link_found),
        .audit_complete(audit_complete),
        .have_record(have_record),
        .detected_baud(detected_baud),
        .scan_count(scan_count),
        .query_timeouts(query_timeouts),
        .version_text(version_text),
        .firmware_text(firmware_text),
        .protocol_text(protocol_text),
        .config_values(config_values),
        .config_valid(config_valid),
        .profile_status(profile_status),.profile_step(profile_step),.profile_error(profile_error),
        .latest_record(latest_record),
        .packet_count(packet_count),
        .fix_count(fix_count),
        .duplicate_count(duplicate_count),
        .bad_nav_length_count(bad_nav_length_count),
        .checksum_errors(checksum_errors),
        .length_errors(length_errors),
        .gap_errors(gap_errors),
        .rx_count(rx_count),
        .line_error_count(line_error_count),
        .bus_error_count(bus_error_count),
        .fifo_drop_count(fifo_drop_count),
        .fifo_level(fifo_level),
        .watchdog_count(watchdog_count),
        .pps_count(pps_count),
        .sat_count(sat_count),
        .pps_seen(pps_seen),
        .pps_ticks(pps_ticks),
        .sat_itow(sat_itow),
        .sat_list_mask(sat_list_mask),
        .sat_track_mask(sat_track_mask),
        .sat_used_mask(sat_used_mask),
        .sat_num_svs(sat_num_svs),
        .sat_used_svs(sat_used_svs)
    );
endmodule
