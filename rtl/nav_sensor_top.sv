`timescale 1ns/1ps
// Acquisition integration wrapper. Reuses the existing Sensor HUB BD as-is.
// Clock/reset/time/session provisioning remain outside this logical wrapper.
module nav_sensor_top #(
    parameter integer CS_SETUP_CYCLES=10,
    parameter bit UNIT_STEP_TICKS=1'b0
) (
    input wire aclk,aresetn,phy_aresetn,enable,test_mode,debug_enable,sensor_debug_enable,
    input wire [63:0] time_ticks,
    input wire [31:0] run_epoch,
    input wire run_epoch_valid,
    input wire gnss_rx,gnss_pps,imu_miso,imu_int1_n,baro_miso,baro_int,
    inout wire mmc_scl,mmc_sda,
    output wire gnss_tx,imu_cs_n,imu_sclk,imu_mosi,baro_cs_n,baro_sclk,baro_mosi,
    output wire sensor_uart_tx,
    input wire session_load_valid,
    output wire session_load_ready,
    input wire [63:0] session_load_id,
    input wire link_resume,abandon_valid,
    output wire abandon_ready,
    input wire [63:0] abandon_session,
    input wire [31:0] abandon_frame_id,abandon_reason,
    output wire stm_cs_n,stm_sclk,stm_mosi,uart_tx,
    output wire run_enabled,faulted,session_confirmed,peer_lost,link_fault,
    output wire [31:0] fault_flags,init_stage,reserve_count,launch_count,response_count,
    output wire [31:0] queue_occupied,enqueued_count,released_count,abandoned_count,
    output wire [127:0] ingress_levels,ingress_accepted,ingress_popped,ingress_blocked,
    output wire [127:0] inactive_counts,prestage_counts,dispatched_counts,
    output wire [3:0] initialized,have_record,latest_valid,
    output wire [127:0] sensor_accepted_counts,sensor_valid_counts,sensor_invalid_counts,
    output wire [127:0] sensor_fifo_drops,sensor_error_counts,
    output wire [31:0] sensor_bad_format_count,sensor_debug_drop_count,sensor_debug_sent_count
);
    wire [1023:0] native_data;
    wire [127:0] native_keep;
    wire [7:0] native_source;
    wire native_valid,native_last,native_ready;
    wire [1023:0] hub_data;
    wire [127:0] hub_keep;
    wire [7:0] hub_source;
    wire hub_valid,hub_last,hub_ready;
    nav_ingress_stream_cut sensor_ingress_cut(
        .aclk(aclk),.aresetn(aresetn),
        .s_payload({hub_data,hub_keep,hub_source,hub_last}),.s_valid(hub_valid),.s_ready(hub_ready),
        .m_payload({native_data,native_keep,native_source,native_last}),
        .m_valid(native_valid),.m_ready(native_ready));
    sensor_hub_catalog_core sensors(
        .aclk(aclk),.aresetn(aresetn),.enable(enable),.debug_enable(sensor_debug_enable),.time_ticks(time_ticks),
        .gnss_rx(gnss_rx),.gnss_pps(gnss_pps),.imu_miso(imu_miso),.imu_int1_n(imu_int1_n),
        .baro_miso(baro_miso),.baro_int(baro_int),.mmc_scl(mmc_scl),.mmc_sda(mmc_sda),
        .gnss_tx(gnss_tx),.imu_cs_n(imu_cs_n),.imu_sclk(imu_sclk),.imu_mosi(imu_mosi),
        .baro_cs_n(baro_cs_n),.baro_sclk(baro_sclk),.baro_mosi(baro_mosi),.uart_tx(sensor_uart_tx),
        .m_axis_tdata(hub_data),.m_axis_tkeep(hub_keep),.m_axis_source(hub_source),
        .m_axis_tvalid(hub_valid),.m_axis_tlast(hub_last),.m_axis_tready(hub_ready),
        .initialized(initialized),.have_record(have_record),.latest_valid(latest_valid),
        .accepted_counts(sensor_accepted_counts),.valid_counts(sensor_valid_counts),
        .invalid_counts(sensor_invalid_counts),.sensor_fifo_drops(sensor_fifo_drops),
        .sensor_error_counts(sensor_error_counts),.bad_format_count(sensor_bad_format_count),
        .debug_drop_count(sensor_debug_drop_count),.debug_sent_count(sensor_debug_sent_count),
        .latest_records(),.latest_source_ticks(),.latest_accept_ticks());
    nav_top #(.TX_ONLY(1),.CS_SETUP_CYCLES(CS_SETUP_CYCLES),.UNIT_STEP_TICKS(UNIT_STEP_TICKS)) navigation(
        .aclk(aclk),.aresetn(aresetn),.phy_aresetn(phy_aresetn),.enable(enable),.test_mode(test_mode),
        .debug_enable(debug_enable),.time_ticks(time_ticks),.run_epoch(run_epoch),.run_epoch_valid(run_epoch_valid),
        .s_data(native_data),.s_keep(native_keep),.s_source(native_source),.s_valid(native_valid),
        .s_last(native_last),.s_ready(native_ready),.session_load_valid(session_load_valid),
        .session_load_ready(session_load_ready),.session_load_id(session_load_id),.link_resume(link_resume),
        .abandon_valid(abandon_valid),.abandon_ready(abandon_ready),.abandon_session(abandon_session),
        .abandon_frame_id(abandon_frame_id),.abandon_reason(abandon_reason),
        .stm_rx_ready(1'b0),.stm_miso(1'b0),.stm_cs_n(stm_cs_n),.stm_sclk(stm_sclk),
        .stm_mosi(stm_mosi),.uart_tx(uart_tx),.run_enabled(run_enabled),.faulted(faulted),
        .session_confirmed(session_confirmed),.peer_lost(peer_lost),.link_fault(link_fault),
        .fault_flags(fault_flags),.init_stage(init_stage),.reserve_count(reserve_count),.launch_count(launch_count),
        .response_count(response_count),.queue_occupied(queue_occupied),.enqueued_count(enqueued_count),
        .released_count(released_count),.abandoned_count(abandoned_count),
        .ingress_levels(ingress_levels),.ingress_accepted(ingress_accepted),.ingress_popped(ingress_popped),
        .ingress_blocked(ingress_blocked),.inactive_counts(inactive_counts),.prestage_counts(prestage_counts),
        .dispatched_counts(dispatched_counts));
endmodule
