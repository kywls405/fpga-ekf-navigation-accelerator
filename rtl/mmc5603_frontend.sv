`timescale 1ns / 1ps
// Reusable FPGA sensor front end. M_AXI connects directly to one dedicated
// AMD AXI IIC. Both ends MUST use transport_resetn and the same aclk.
// A watchdog can reset this isolated AXI link; do not put a shared AXI fabric
// between these endpoints without a reset-isolation bridge.
module mmc5603_frontend #(
    parameter int unsigned CLK_HZ = 100_000_000,
    parameter int unsigned SAMPLE_PERIOD_CYCLES = CLK_HZ / 50,
    parameter int unsigned FIFO_DEPTH = 16,
    parameter logic [6:0] DEVICE_ADDRESS = 7'h30,
    parameter logic [1:0] BANDWIDTH = 2'b01,
    parameter int unsigned POWERUP_WAIT_CYCLES = CLK_HZ / 100,
    parameter int unsigned RESET_WAIT_CYCLES = CLK_HZ / 40,
    parameter int unsigned SET_RESET_WAIT_CYCLES = CLK_HZ / 500,
    parameter int unsigned MEAS_WAIT_CYCLES = CLK_HZ / 200,
    parameter int unsigned READY_TIMEOUT_CYCLES = CLK_HZ / 100,
    parameter int unsigned OTP_TIMEOUT_CYCLES = CLK_HZ / 100,
    parameter int unsigned IIC_TIMEOUT_CYCLES = CLK_HZ / 100,
    parameter int unsigned TRANSPORT_TIMEOUT_CYCLES = CLK_HZ / 50,
    parameter logic [31:0] IIC_BASEADDR = 32'h0000_0000
)(
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF M_AXI:M_AXIS, ASSOCIATED_RESET aresetn, FREQ_HZ 100000000" *)
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 aclk CLK" *)
    input logic aclk,
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 aresetn RST" *)
    input logic aresetn,
    input logic enable,
    input logic [63:0] time_ticks,
    output wire transport_resetn,
    output wire [31:0] m_axi_awaddr,
    output wire [2:0] m_axi_awprot,
    output wire m_axi_awvalid,
    input logic m_axi_awready,
    output wire [31:0] m_axi_wdata,
    output wire [3:0] m_axi_wstrb,
    output wire m_axi_wvalid,
    input logic m_axi_wready,
    input logic [1:0] m_axi_bresp,
    input logic m_axi_bvalid,
    output wire m_axi_bready,
    output wire [31:0] m_axi_araddr,
    output wire [2:0] m_axi_arprot,
    output wire m_axi_arvalid,
    input logic m_axi_arready,
    input logic [31:0] m_axi_rdata,
    input logic [1:0] m_axi_rresp,
    input logic m_axi_rvalid,
    output wire m_axi_rready,
    output wire [511:0] m_axis_tdata,
    output wire [63:0] m_axis_tkeep,
    output wire m_axis_tvalid, m_axis_tlast,
    input logic m_axis_tready,
    output wire irq,
    output wire busy, initialized, result_pulse, have_result,
    output wire [31:0] attempt_count, success_count, error_count, missed_slots, fifo_drop_count,
    output wire [$clog2(FIFO_DEPTH+1)-1:0] fifo_level,
    output wire [31:0] latest_number,
    output wire latest_valid, latest_error, latest_overrun,
    output wire [7:0] latest_id, latest_code, latest_status,
    // IEEE754 binary32 bits: Tesla, body axes, before hard/soft-iron calibration.
    output wire [31:0] latest_x, latest_y, latest_z,
    output wire [63:0] latest_start_ticks, latest_done_ticks, latest_period_ticks, latest_latency_ticks
);
    wire acq_start, acq_done, acq_valid, acq_error;
    wire [7:0] acq_code, acq_id, acq_status;
    wire signed [31:0] acq_x, acq_y, acq_z;
    wire signed [31:0] held_x_count, held_y_count, held_z_count;
    wire capture_result_pulse;
    wire [31:0] capture_number, capture_success_count, capture_error_count;
    wire capture_valid, capture_error, capture_overrun;
    wire [7:0] capture_id, capture_code, capture_status;
    wire [63:0] capture_start_ticks, capture_done_ticks;
    wire [63:0] capture_period_ticks, capture_latency_ticks;
    wire [31:0] converted_x, converted_y, converted_z;
    wire convert_busy_x, convert_busy_y, convert_busy_z;
    wire convert_done_x, convert_done_y, convert_done_z;
    logic [511:0] pending_record, published_record;
    logic [63:0] pending_latency_ticks, published_latency_ticks;
    logic published_pulse, published_have_result;
    wire conversion_occupied = convert_busy_x || convert_busy_y || convert_busy_z ||
        convert_done_x || convert_done_y || convert_done_z || capture_result_pulse || published_pulse;
    wire bus_start, bus_write, bus_busy, bus_done, bus_error;
    wire [6:0] bus_dev_addr;
    wire [7:0] bus_reg_addr, bus_wdata, bus_error_code;
    wire [4:0] bus_read_len, bus_read_count;
    wire [127:0] bus_rdata;
    wire cmd_valid, cmd_ready, cmd_write, rsp_valid, rsp_ready;
    wire [8:0] cmd_addr, local_awaddr, local_araddr;
    wire [31:0] cmd_wdata, rsp_rdata;
    wire [3:0] cmd_wstrb;
    wire [1:0] rsp_resp;
    logic [5:0] reset_count;
    // The watchdog resets at LIMIT-1, never incrementing past that value.
    localparam int unsigned WATCHDOG_LIMIT =
        TRANSPORT_TIMEOUT_CYCLES < 1 ? 1 : TRANSPORT_TIMEOUT_CYCLES;
    localparam int WATCHDOG_WIDTH = WATCHDOG_LIMIT <= 1 ? 1 : $clog2(WATCHDOG_LIMIT);
    logic [WATCHDOG_WIDTH-1:0] watchdog_count;
    logic transport_abort;
    assign transport_resetn = aresetn && reset_count == 0;
    assign m_axi_awaddr = IIC_BASEADDR + {23'd0,local_awaddr};
    assign m_axi_araddr = IIC_BASEADDR + {23'd0,local_araddr};
    assign m_axi_awprot = 3'd0;
    assign m_axi_arprot = 3'd0;
    assign irq = m_axis_tvalid;

    always_ff @(posedge aclk) begin
        if (!aresetn) begin reset_count <= 0; watchdog_count <= 0; transport_abort <= 0; end
        else begin
            transport_abort <= 0;
            if (reset_count != 0) begin reset_count <= reset_count - 1'b1; watchdog_count <= 0; end
            else if (!bus_busy || bus_done) watchdog_count <= 0;
            else if (watchdog_count >= (TRANSPORT_TIMEOUT_CYCLES < 1 ? 1 : TRANSPORT_TIMEOUT_CYCLES)-1) begin
                reset_count <= 32; watchdog_count <= 0; transport_abort <= 1;
            end else watchdog_count <= watchdog_count + 1;
        end
    end

    mmc5603_acquisition #(
        .CLK_HZ(CLK_HZ), .DEVICE_ADDRESS(DEVICE_ADDRESS), .BANDWIDTH(BANDWIDTH),
        .POWERUP_WAIT_CYCLES(POWERUP_WAIT_CYCLES), .RESET_WAIT_CYCLES(RESET_WAIT_CYCLES),
        .SET_RESET_WAIT_CYCLES(SET_RESET_WAIT_CYCLES), .MEAS_WAIT_CYCLES(MEAS_WAIT_CYCLES),
        .READY_TIMEOUT_CYCLES(READY_TIMEOUT_CYCLES), .OTP_TIMEOUT_CYCLES(OTP_TIMEOUT_CYCLES)
    ) u_acquisition (
        .clk(aclk), .resetn(aresetn), .start(acq_start), .busy(busy), .done(acq_done),
        .sample_valid(acq_valid), .initialized(initialized), .error(acq_error),
        .error_code(acq_code), .product_id(acq_id), .last_status(acq_status),
        .mag_x(acq_x), .mag_y(acq_y), .mag_z(acq_z),
        .raw_s_x(), .raw_s_y(), .raw_s_z(), .raw_r_x(), .raw_r_y(), .raw_r_z(),
        .bus_start(bus_start), .bus_write(bus_write), .bus_dev_addr(bus_dev_addr),
        .bus_reg_addr(bus_reg_addr), .bus_wdata(bus_wdata), .bus_read_len(bus_read_len),
        .bus_busy(bus_busy || !transport_resetn), .bus_done(bus_done || transport_abort),
        .bus_error(bus_error || transport_abort),
        .bus_error_code(transport_abort ? 8'h36 : bus_error_code),
        .bus_rdata(bus_rdata), .bus_read_count(bus_read_count)
    );
    mmc5603_capture_scheduler #(.PERIOD_CYCLES(SAMPLE_PERIOD_CYCLES)) u_capture (
        .clk(aclk), .resetn(aresetn), .enable(enable), .time_ticks(time_ticks),
        .acq_busy(busy || conversion_occupied), .bus_busy(bus_busy || !transport_resetn), .acq_done(acq_done),
        .acq_sample_valid(acq_valid), .acq_error(acq_error), .acq_error_code(acq_code),
        .acq_product_id(acq_id), .acq_status(acq_status), .acq_x(acq_x), .acq_y(acq_y), .acq_z(acq_z),
        .acq_start(acq_start), .result_pulse(capture_result_pulse), .have_result(),
        .attempt_count(attempt_count), .success_count(capture_success_count), .error_count(capture_error_count),
        .missed_slots(missed_slots), .latest_number(capture_number), .latest_valid(capture_valid),
        .latest_error(capture_error), .latest_overrun(capture_overrun), .latest_id(capture_id),
        .latest_code(capture_code), .latest_status(capture_status),
        .latest_x(held_x_count), .latest_y(held_y_count), .latest_z(held_z_count),
        .latest_start_ticks(capture_start_ticks), .latest_done_ticks(capture_done_ticks),
        .latest_period_ticks(capture_period_ticks), .latest_latency_ticks(capture_latency_ticks)
    );
    mmc5603_axi_iic_register_master #(.CLK_HZ(CLK_HZ), .TIMEOUT_CYCLES(IIC_TIMEOUT_CYCLES)) u_register (
        .clk(aclk), .resetn(transport_resetn), .start(bus_start), .write_en(bus_write),
        .dev_addr(bus_dev_addr), .reg_addr(bus_reg_addr), .write_data(bus_wdata), .read_len(bus_read_len),
        .busy(bus_busy), .done(bus_done), .error(bus_error), .error_code(bus_error_code),
        .read_data(bus_rdata), .read_count(bus_read_count),
        .cmd_valid(cmd_valid), .cmd_ready(cmd_ready), .cmd_write(cmd_write), .cmd_addr(cmd_addr),
        .cmd_wdata(cmd_wdata), .cmd_wstrb(cmd_wstrb), .rsp_valid(rsp_valid), .rsp_ready(rsp_ready),
        .rsp_rdata(rsp_rdata), .rsp_resp(rsp_resp)
    );
    mmc5603_axi_lite_master #(.ADDR_WIDTH(9)) u_axi (
        .clk(aclk), .resetn(transport_resetn), .cmd_valid(cmd_valid), .cmd_ready(cmd_ready),
        .cmd_write(cmd_write), .cmd_addr(cmd_addr), .cmd_wdata(cmd_wdata), .cmd_wstrb(cmd_wstrb),
        .rsp_valid(rsp_valid), .rsp_ready(rsp_ready), .rsp_rdata(rsp_rdata), .rsp_resp(rsp_resp),
        .m_axi_awaddr(local_awaddr), .m_axi_awvalid(m_axi_awvalid), .m_axi_awready(m_axi_awready),
        .m_axi_wdata(m_axi_wdata), .m_axi_wstrb(m_axi_wstrb), .m_axi_wvalid(m_axi_wvalid), .m_axi_wready(m_axi_wready),
        .m_axi_bresp(m_axi_bresp), .m_axi_bvalid(m_axi_bvalid), .m_axi_bready(m_axi_bready),
        .m_axi_araddr(local_araddr), .m_axi_arvalid(m_axi_arvalid), .m_axi_arready(m_axi_arready),
        .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp), .m_axi_rvalid(m_axi_rvalid), .m_axi_rready(m_axi_rready)
    );
    mmc5603_tesla_binary32 u_tesla_x (.clk(aclk), .resetn(aresetn),
        .start(capture_result_pulse), .count(held_x_count),
        .binary32(converted_x), .busy(convert_busy_x), .done(convert_done_x));
    mmc5603_tesla_binary32 u_tesla_y (.clk(aclk), .resetn(aresetn),
        .start(capture_result_pulse), .count(held_y_count),
        .binary32(converted_y), .busy(convert_busy_y), .done(convert_done_y));
    mmc5603_tesla_binary32 u_tesla_z (.clk(aclk), .resetn(aresetn),
        .start(capture_result_pulse), .count(held_z_count),
        .binary32(converted_z), .busy(convert_busy_z), .done(convert_done_z));

    // Capture the entire source record once. Neither UART/FIFO backpressure nor
    // live counters can change its tags while the three axes are converting.
    // Original acquisition completion and latency are never publication times.
    always_ff @(posedge aclk) begin
        if (!aresetn) begin
            pending_record<=0; published_record<=0;
            pending_latency_ticks<=0; published_latency_ticks<=0;
            published_pulse<=0; published_have_result<=0;
        end else begin
            published_pulse<=0;
            if (capture_result_pulse) begin
                pending_record<={
                    capture_period_ticks, fifo_drop_count, missed_slots,
                    capture_error_count, capture_success_count,
                    capture_status, capture_id, capture_code,
                    5'd0,capture_overrun,capture_error,capture_valid,96'd0,
                    capture_done_ticks,capture_start_ticks,capture_number,32'h4D41_4702
                };
                pending_latency_ticks<=capture_latency_ticks;
            end
            if (convert_done_x && convert_done_y && convert_done_z) begin
                published_record<={pending_record[511:288],converted_z,converted_y,converted_x,
                                   pending_record[191:0]};
                published_latency_ticks<=pending_latency_ticks;
                published_pulse<=1; published_have_result<=1;
            end
        end
    end
    assign result_pulse=published_pulse;
    assign have_result=published_have_result;
    assign latest_number=published_record[63:32];
    assign latest_start_ticks=published_record[127:64];
    assign latest_done_ticks=published_record[191:128];
    assign latest_x=published_record[223:192];
    assign latest_y=published_record[255:224];
    assign latest_z=published_record[287:256];
    assign latest_valid=published_record[288];
    assign latest_error=published_record[289];
    assign latest_overrun=published_record[290];
    assign latest_code=published_record[303:296];
    assign latest_id=published_record[311:304];
    assign latest_status=published_record[319:312];
    assign success_count=published_record[351:320];
    assign error_count=published_record[383:352];
    assign latest_period_ticks=published_record[511:448];
    assign latest_latency_ticks=published_latency_ticks;
    mmc5603_record_fifo #(.DEPTH(FIFO_DEPTH)) u_fifo (
        .clk(aclk), .resetn(aresetn), .push(result_pulse), .record_data(published_record),
        .drop_count(fifo_drop_count), .level(fifo_level), .m_axis_tdata(m_axis_tdata),
        .m_axis_tkeep(m_axis_tkeep), .m_axis_tvalid(m_axis_tvalid),
        .m_axis_tlast(m_axis_tlast), .m_axis_tready(m_axis_tready)
    );
endmodule
