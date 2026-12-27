`timescale 1ns/1ps
// Native record boundary shared by the four catalog sensor IPs.
// Consumer acceptance, diagnostics and UART copies all observe the same beat.
module sensor_hub_axis_join #(
    parameter integer DEBUG_FIFO_DEPTH=16, DEBUG_BAUD=2000000,
    parameter integer DEBUG_UART_FORMAT=0, DEBUG_REPORT_CYCLES=10000000
)(
    input wire aclk,aresetn,debug_enable,
    input wire [63:0] time_ticks,
    input wire [511:0] imu_data,mag_data,baro_data,
    input wire [1023:0] gnss_data,
    input wire [63:0] imu_keep,mag_keep,baro_keep,
    input wire [127:0] gnss_keep,
    input wire [3:0] v,last,
    output wire [3:0] ready,
    output wire uart_tx,
    output wire [1023:0] m_axis_tdata,
    output wire [127:0] m_axis_tkeep,
    output wire [7:0] m_axis_source,
    output wire m_axis_tvalid,m_axis_tlast,
    input wire m_axis_tready,
    output wire [3:0] have_record,latest_valid,
    output wire [127:0] accepted_counts,valid_counts,invalid_counts,
    output wire [31:0] bad_format_count,debug_drop_count,debug_sent_count,
    output wire [4095:0] latest_records,
    output wire [255:0] latest_source_ticks,latest_accept_ticks
);
    wire [127:0] latest_sequences;
    sensor_hub_stream_mux u_mux(
        .aclk(aclk),.aresetn(aresetn),
        .s_data({512'b0,baro_data,512'b0,mag_data,gnss_data,512'b0,imu_data}),
        .s_keep({64'b0,baro_keep,64'b0,mag_keep,gnss_keep,64'b0,imu_keep}),
        .s_valid(v),.s_last(last),.s_ready(ready),
        .m_data(m_axis_tdata),.m_keep(m_axis_tkeep),.m_source(m_axis_source),
        .m_valid(m_axis_tvalid),.m_last(m_axis_tlast),.m_ready(m_axis_tready));
    wire native_accept=m_axis_tvalid && m_axis_tready;
    sensor_hub_capture u_capture(
        .aclk(aclk),.aresetn(aresetn),.time_ticks(time_ticks),.accept(native_accept),
        .source(m_axis_source),.data(m_axis_tdata),.keep(m_axis_tkeep),.last(m_axis_tlast),
        .accepted_counts(accepted_counts),.valid_counts(valid_counts),.invalid_counts(invalid_counts),
        .latest_records(latest_records),.latest_source_ticks(latest_source_ticks),
        .latest_accept_ticks(latest_accept_ticks),.latest_sequences(latest_sequences),
        .have_record(have_record),.latest_valid(latest_valid),.bad_format_count(bad_format_count));
    initial if(DEBUG_UART_FORMAT<0 || DEBUG_UART_FORMAT>1) $fatal(1,"Invalid debug UART format");
    generate if(DEBUG_UART_FORMAT==0) begin:g_binary
        sensor_hub_raw_uart #(.BAUD(DEBUG_BAUD),.FIFO_DEPTH(DEBUG_FIFO_DEPTH)) u_debug(
            .aclk(aclk),.aresetn(aresetn),.enable(debug_enable),.accept(native_accept),
            .source(m_axis_source),.data(m_axis_tdata),.keep(m_axis_tkeep),.last(m_axis_tlast),
            .time_ticks(time_ticks),.uart_tx(uart_tx),
            .attempt_count(),.drop_count(debug_drop_count),.disabled_count(),.sent_count(debug_sent_count),
            .frame_start(),.frame_done(),.tx_snapshot(),.tx_length(),.fifo_level());
    end else begin:g_ascii_disabled
        // Format 1 is retained as an explicit disabled legacy selection.
        // Do not silently route binary HUB1 bytes to former ASCII consumers.
        assign uart_tx=1'b1;
        assign debug_drop_count=32'd0;
        assign debug_sent_count=32'd0;
    end endgenerate
endmodule
