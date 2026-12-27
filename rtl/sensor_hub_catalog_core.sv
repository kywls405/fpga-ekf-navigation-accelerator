`timescale 1ns/1ps
// Catalog IPs and their dedicated zero-base transports are instantiated in the BD.
module sensor_hub_catalog_core #(
    parameter integer DEBUG_FIFO_DEPTH=16, DEBUG_BAUD=2000000,
    parameter integer DEBUG_UART_FORMAT=0, DEBUG_REPORT_CYCLES=10000000
)( 
    input wire aclk,aresetn,enable,debug_enable,
    input wire [63:0] time_ticks,
    input wire gnss_rx,gnss_pps,imu_miso,imu_int1_n,baro_miso,baro_int,
    inout wire mmc_scl,mmc_sda,
    output wire gnss_tx,imu_cs_n,imu_sclk,imu_mosi,baro_cs_n,baro_sclk,baro_mosi,uart_tx,
    output wire [1023:0] m_axis_tdata,
    output wire [127:0] m_axis_tkeep,
    output wire [7:0] m_axis_source,
    output wire m_axis_tvalid,m_axis_tlast,
    input wire m_axis_tready,
    output wire [3:0] initialized,have_record,latest_valid,
    output wire [127:0] accepted_counts,valid_counts,invalid_counts,sensor_fifo_drops,sensor_error_counts,
    output wire [31:0] bad_format_count,debug_drop_count,debug_sent_count,
    output wire [4095:0] latest_records,
    output wire [255:0] latest_source_ticks,latest_accept_ticks
);

    wire [511:0] imu_data,mag_data,baro_data;
    wire [1023:0] gnss_data;
    wire [63:0] imu_keep,mag_keep,baro_keep;
    wire [127:0] gnss_keep;
    wire [3:0] v,last,ready;
    wire gnss_link_found,gnss_audit_complete;
    assign initialized[1]=gnss_link_found && gnss_audit_complete;
    wire scl_i,scl_o,scl_t,sda_i,sda_o,sda_t;
    IOBUF u_scl(.I(scl_o),.O(scl_i),.T(scl_t),.IO(mmc_scl));
    IOBUF u_sda(.I(sda_o),.O(sda_i),.T(sda_t),.IO(mmc_sda));
    wire imu_sck_o,imu_sck_t,imu_ss_o,imu_ss_t,imu_mosi_o,imu_mosi_t;
    wire baro_sck_o,baro_sck_t,baro_ss_o,baro_ss_t,baro_mosi_o,baro_mosi_t;
    assign imu_cs_n=imu_ss_t ? 1'b1 : imu_ss_o;
    assign imu_sclk=imu_sck_t ? 1'b1 : imu_sck_o;
    assign imu_mosi=imu_mosi_t ? 1'b0 : imu_mosi_o;
    assign baro_cs_n=baro_ss_t ? 1'b1 : baro_ss_o;
    assign baro_sclk=baro_sck_t ? 1'b1 : baro_sck_o;
    assign baro_mosi=baro_mosi_t ? 1'b0 : baro_mosi_o;
    // All are the same physical clock. Separate nets permit TB-only idle gating.
    wire imu_ip_clock,mag_ip_clock,baro_ip_clock;
    assign imu_ip_clock=aclk;
    assign mag_ip_clock=aclk;
    assign baro_ip_clock=aclk;
    sensor_hub_sensors_wrapper u_sensors(
        .aclk(aclk),.aresetn(aresetn),.enable(enable),.time_ticks(time_ticks),
        .imu_ip_clock(imu_ip_clock),.mag_ip_clock(mag_ip_clock),.baro_ip_clock(baro_ip_clock),
        .gnss_rx(gnss_rx),.gnss_tx(gnss_tx),.gnss_pps(gnss_pps),
        .imu_int1_n(imu_int1_n),.imu_miso(imu_miso),
        .imu_sck_o(imu_sck_o),.imu_sck_t(imu_sck_t),.imu_ss_o(imu_ss_o),.imu_ss_t(imu_ss_t),
        .imu_mosi_o(imu_mosi_o),.imu_mosi_t(imu_mosi_t),
        .baro_int(baro_int),.baro_miso(baro_miso),
        .baro_sck_o(baro_sck_o),.baro_sck_t(baro_sck_t),.baro_ss_o(baro_ss_o),.baro_ss_t(baro_ss_t),
        .baro_mosi_o(baro_mosi_o),.baro_mosi_t(baro_mosi_t),
        .mag_scl_i(scl_i),.mag_scl_o(scl_o),.mag_scl_t(scl_t),
        .mag_sda_i(sda_i),.mag_sda_o(sda_o),.mag_sda_t(sda_t),
        .imu_initialized(initialized[0]),.gnss_link_found(gnss_link_found),.gnss_audit_complete(gnss_audit_complete),
        .mag_initialized(initialized[2]),.baro_initialized(initialized[3]),
        .imu_fifo_drops(sensor_fifo_drops[0+:32]),.imu_errors(sensor_error_counts[0+:32]),
        .IMU_AXIS_tdata(imu_data),.IMU_AXIS_tkeep(imu_keep),
        .IMU_AXIS_tvalid(v[0]),.IMU_AXIS_tlast(last[0]),.IMU_AXIS_tready(ready[0]),
        .gnss_fifo_drops(sensor_fifo_drops[32+:32]),.gnss_errors(sensor_error_counts[32+:32]),
        .GNSS_AXIS_tdata(gnss_data),.GNSS_AXIS_tkeep(gnss_keep),
        .GNSS_AXIS_tvalid(v[1]),.GNSS_AXIS_tlast(last[1]),.GNSS_AXIS_tready(ready[1]),
        .mag_fifo_drops(sensor_fifo_drops[64+:32]),.mag_errors(sensor_error_counts[64+:32]),
        .MAG_AXIS_tdata(mag_data),.MAG_AXIS_tkeep(mag_keep),
        .MAG_AXIS_tvalid(v[2]),.MAG_AXIS_tlast(last[2]),.MAG_AXIS_tready(ready[2]),
        .baro_fifo_drops(sensor_fifo_drops[96+:32]),.baro_errors(sensor_error_counts[96+:32]),
        .BARO_AXIS_tdata(baro_data),.BARO_AXIS_tkeep(baro_keep),
        .BARO_AXIS_tvalid(v[3]),.BARO_AXIS_tlast(last[3]),.BARO_AXIS_tready(ready[3])
    );
    sensor_hub_axis_join #(.DEBUG_FIFO_DEPTH(DEBUG_FIFO_DEPTH),.DEBUG_BAUD(DEBUG_BAUD),
        .DEBUG_UART_FORMAT(DEBUG_UART_FORMAT),.DEBUG_REPORT_CYCLES(DEBUG_REPORT_CYCLES)) u_stream(.*);
endmodule
