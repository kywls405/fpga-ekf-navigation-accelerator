`timescale 1ns/1ps
// IP Catalog boundary: BAR3 binary32 mbar/degC and original source tags.
// The ver1 100 MHz / 13 ms, x8 pressure/x1 temperature acquisition remains inside u_core. Connect M_AXI to ONE dedicated AXI Quad SPI.
// Addresses are local offsets with a zero base, never a shared AXI fabric.
module bmp585_frontend_ip #(
    parameter integer FIFO_DEPTH=16
)(
    (* X_INTERFACE_INFO="xilinx.com:signal:clock:1.0 aclk CLK", X_INTERFACE_PARAMETER="FREQ_HZ 100000000, ASSOCIATED_BUSIF M_AXI:M_AXIS, ASSOCIATED_RESET aresetn:transport_resetn" *)
    input wire aclk,
    (* X_INTERFACE_INFO="xilinx.com:signal:reset:1.0 aresetn RST", X_INTERFACE_PARAMETER="POLARITY ACTIVE_LOW" *)
    input wire aresetn,
    input wire enable,
    input wire baro_int,
    input wire [63:0] time_ticks,
    (* X_INTERFACE_INFO="xilinx.com:signal:reset:1.0 transport_resetn RST", X_INTERFACE_PARAMETER="POLARITY ACTIVE_LOW" *)
    output wire transport_resetn,

    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI AWADDR" *)
    output wire [31:0] m_axi_awaddr,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI AWPROT" *)
    output wire [2:0] m_axi_awprot,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI AWVALID" *)
    output wire m_axi_awvalid,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI AWREADY" *)
    input wire m_axi_awready,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI WDATA" *)
    output wire [31:0] m_axi_wdata,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI WSTRB" *)
    output wire [3:0] m_axi_wstrb,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI WVALID" *)
    output wire m_axi_wvalid,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI WREADY" *)
    input wire m_axi_wready,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI BRESP" *)
    input wire [1:0] m_axi_bresp,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI BVALID" *)
    input wire m_axi_bvalid,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI BREADY" *)
    output wire m_axi_bready,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI ARADDR" *)
    output wire [31:0] m_axi_araddr,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI ARPROT" *)
    output wire [2:0] m_axi_arprot,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI ARVALID" *)
    output wire m_axi_arvalid,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI ARREADY" *)
    input wire m_axi_arready,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI RDATA" *)
    input wire [31:0] m_axi_rdata,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI RRESP" *)
    input wire [1:0] m_axi_rresp,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI RVALID" *)
    input wire m_axi_rvalid,
    (* X_INTERFACE_INFO="xilinx.com:interface:aximm:1.0 M_AXI RREADY" *)
    output wire m_axi_rready,

    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 M_AXIS TDATA" *)
    output wire [511:0] m_axis_tdata,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 M_AXIS TKEEP" *)
    output wire [63:0] m_axis_tkeep,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 M_AXIS TVALID" *)
    output wire m_axis_tvalid,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 M_AXIS TLAST" *)
    output wire m_axis_tlast,
    (* X_INTERFACE_INFO="xilinx.com:interface:axis:1.0 M_AXIS TREADY" *)
    input wire m_axis_tready,

    output wire initialized,busy,result_pulse,latest_valid,
    output wire [7:0] latest_code,latest_id,
    output wire [31:0] latest_number,success_count,error_count,missed_slots,fifo_drop_count,
    output wire [$clog2(FIFO_DEPTH+1)-1:0] fifo_level,
    output wire [511:0] latest_record,
    output wire [63:0] latest_trigger_ticks,latest_ready_ticks,latest_done_ticks,
    output wire [31:0] latest_period_ticks
);
    wire [6:0] local_awaddr,local_araddr;
    assign m_axi_awaddr={25'b0,local_awaddr};
    assign m_axi_araddr={25'b0,local_araddr};
    assign m_axi_awprot=3'b000;
    assign m_axi_arprot=3'b000;

    bmp585_frontend #(.FIFO_DEPTH(FIFO_DEPTH)) u_core(
        .aclk(aclk),.aresetn(aresetn),.enable(enable),.baro_int(baro_int),.time_ticks(time_ticks),
        .transport_resetn(transport_resetn),
        .m_axi_awaddr(local_awaddr),.m_axi_araddr(local_araddr),
        .m_axi_wdata(m_axi_wdata),.m_axi_wstrb(m_axi_wstrb),
        .m_axi_awvalid(m_axi_awvalid),.m_axi_wvalid(m_axi_wvalid),.m_axi_bready(m_axi_bready),
        .m_axi_arvalid(m_axi_arvalid),.m_axi_rready(m_axi_rready),
        .m_axi_awready(m_axi_awready),.m_axi_wready(m_axi_wready),.m_axi_bvalid(m_axi_bvalid),
        .m_axi_arready(m_axi_arready),.m_axi_rvalid(m_axi_rvalid),
        .m_axi_bresp(m_axi_bresp),.m_axi_rresp(m_axi_rresp),.m_axi_rdata(m_axi_rdata),
        .m_axis_tdata(m_axis_tdata),.m_axis_tkeep(m_axis_tkeep),
        .m_axis_tvalid(m_axis_tvalid),.m_axis_tlast(m_axis_tlast),.m_axis_tready(m_axis_tready),
        .initialized(initialized),.busy(busy),.result_pulse(result_pulse),.latest_valid(latest_valid),
        .latest_code(latest_code),.latest_id(latest_id),.latest_number(latest_number),
        .success_count(success_count),.error_count(error_count),.missed_slots(missed_slots),
        .fifo_drop_count(fifo_drop_count),.fifo_level(fifo_level),.latest_record(latest_record),
        .latest_trigger_ticks(latest_trigger_ticks),
        .latest_ready_ticks(latest_ready_ticks),.latest_done_ticks(latest_done_ticks),
        .latest_period_ticks(latest_period_ticks)
    );
endmodule
