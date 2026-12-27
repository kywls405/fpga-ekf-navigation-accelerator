`timescale 1ns/1ps
// Logical top: Sensor HUB's native AXIS is the acquisition boundary.
// The later board wrapper owns physical sensor pins, clock and session supply.
module nav_top #(
    parameter integer INGRESS_DEPTH=16, IMU_BURST_LIMIT=4,
    parameter integer EKF_ENGINE_TIMEOUT_CYCLES=10000000,
    parameter integer SCK_PERIOD_CYCLES=5, CS_SETUP_CYCLES=10, CS_HOLD_CYCLES=10,
    parameter integer LINK_TIMEOUT_CYCLES=1000000, POLL_INTERVAL_CYCLES=100,
    parameter integer DEBUG_BAUD=2000000,
    parameter integer TX_ONLY=0,
    parameter bit UNIT_STEP_TICKS=1'b0
)(
    input wire aclk,aresetn,phy_aresetn,enable,test_mode,debug_enable,
    input wire [63:0] time_ticks,
    input wire [31:0] run_epoch,
    input wire run_epoch_valid,
    input wire [1023:0] s_data,
    input wire [127:0] s_keep,
    input wire [7:0] s_source,
    input wire s_valid,s_last,
    output wire s_ready,
    input wire session_load_valid,
    output wire session_load_ready,
    input wire [63:0] session_load_id,
    input wire link_resume,
    input wire abandon_valid,
    output wire abandon_ready,
    input wire [63:0] abandon_session,
    input wire [31:0] abandon_frame_id,abandon_reason,
    input wire stm_rx_ready,stm_miso,
    output wire stm_cs_n,stm_sclk,stm_mosi,uart_tx,
    output wire run_enabled,faulted,session_confirmed,peer_lost,link_fault,
    output wire [31:0] fault_flags,init_stage,reserve_count,launch_count,response_count,
    output wire [31:0] queue_occupied,enqueued_count,released_count,abandoned_count,
    output wire [127:0] ingress_levels,ingress_accepted,ingress_popped,ingress_blocked,
    output wire [127:0] inactive_counts,prestage_counts,dispatched_counts
);
    wire phy_pending,wire_active;
    wire  tx_cmd_valid;
    wire  tx_cmd_ready;
    wire [31:0] tx_transfer_id;
    wire [31:0] tx_generation;
    wire [15:0] tx_length;
    wire  tx_byte_valid;
    wire  tx_byte_ready;
    wire [7:0] tx_byte_data;
    wire  tx_byte_last;
    wire  tx_fault_valid;
    wire  tx_fault_ready;
    wire [31:0] tx_fault_id;
    wire [31:0] tx_fault_generation;
    wire [7:0] tx_fault_status;
    wire [15:0] tx_fault_length;
    wire  tx_cancel_valid;
    wire  tx_cancel_ready;
    wire [31:0] tx_cancel_id;
    wire [31:0] tx_cancel_generation;
    wire  tx_cancelled_valid;
    wire  tx_cancelled_ready;
    wire [31:0] tx_cancelled_id;
    wire [31:0] tx_cancelled_generation;
    wire  tx_start;
    wire  tx_done_pulse;
    wire [31:0] tx_done_id;
    wire [31:0] tx_done_generation;
    wire [7:0] tx_done_status;
    wire [15:0] tx_done_clocked_length;
    wire  tx_done_wire_quiescent;
    wire  rx_meta_valid;
    wire  rx_meta_ready;
    wire [31:0] rx_transfer_id;
    wire [31:0] rx_generation;
    wire [15:0] rx_request_length;
    wire [15:0] rx_length;
    wire [7:0] rx_status;
    wire  rx_byte_valid;
    wire  rx_byte_ready;
    wire [7:0] rx_byte_data;
    wire  rx_byte_last;
    wire  rx_discard_valid;
    wire  rx_discard_ready;
    wire [31:0] rx_discard_id;
    wire [31:0] rx_discard_generation;
    wire  phy_resync_valid;
    wire  phy_resync_ready;
    wire  phy_resync_done;
    nav_compute_top #(.INGRESS_DEPTH(INGRESS_DEPTH),.IMU_BURST_LIMIT(IMU_BURST_LIMIT),
        .EKF_ENGINE_TIMEOUT_CYCLES(EKF_ENGINE_TIMEOUT_CYCLES),.LINK_TIMEOUT_CYCLES(LINK_TIMEOUT_CYCLES),
        .POLL_INTERVAL_CYCLES(POLL_INTERVAL_CYCLES),.DEBUG_BAUD(DEBUG_BAUD),.TX_ONLY(TX_ONLY),
        .UNIT_STEP_TICKS(UNIT_STEP_TICKS)) compute(
        .aclk(aclk),
        .aresetn(aresetn),
        .enable(enable),
        .test_mode(test_mode),
        .debug_enable(debug_enable),
        .time_ticks(time_ticks),
        .run_epoch(run_epoch),
        .run_epoch_valid(run_epoch_valid),
        .s_data(s_data),
        .s_keep(s_keep),
        .s_source(s_source),
        .s_valid(s_valid),
        .s_last(s_last),
        .s_ready(s_ready),
        .session_load_valid(session_load_valid),
        .session_load_ready(session_load_ready),
        .session_load_id(session_load_id),
        .link_resume(link_resume),
        .abandon_valid(abandon_valid),
        .abandon_ready(abandon_ready),
        .abandon_session(abandon_session),
        .abandon_frame_id(abandon_frame_id),
        .abandon_reason(abandon_reason),
        .uart_tx(uart_tx),
        .run_enabled(run_enabled),
        .faulted(faulted),
        .session_confirmed(session_confirmed),
        .peer_lost(peer_lost),
        .link_fault(link_fault),
        .fault_flags(fault_flags),
        .init_stage(init_stage),
        .reserve_count(reserve_count),
        .launch_count(launch_count),
        .response_count(response_count),
        .queue_occupied(queue_occupied),
        .enqueued_count(enqueued_count),
        .released_count(released_count),
        .abandoned_count(abandoned_count),
        .ingress_levels(ingress_levels),
        .ingress_accepted(ingress_accepted),
        .ingress_popped(ingress_popped),
        .ingress_blocked(ingress_blocked),
        .inactive_counts(inactive_counts),
        .prestage_counts(prestage_counts),
        .dispatched_counts(dispatched_counts),
        .tx_cmd_valid(tx_cmd_valid),
        .tx_cmd_ready(tx_cmd_ready),
        .tx_transfer_id(tx_transfer_id),
        .tx_generation(tx_generation),
        .tx_length(tx_length),
        .tx_byte_valid(tx_byte_valid),
        .tx_byte_ready(tx_byte_ready),
        .tx_byte_data(tx_byte_data),
        .tx_byte_last(tx_byte_last),
        .tx_fault_valid(tx_fault_valid),
        .tx_fault_ready(tx_fault_ready),
        .tx_fault_id(tx_fault_id),
        .tx_fault_generation(tx_fault_generation),
        .tx_fault_status(tx_fault_status),
        .tx_fault_length(tx_fault_length),
        .tx_cancel_valid(tx_cancel_valid),
        .tx_cancel_ready(tx_cancel_ready),
        .tx_cancel_id(tx_cancel_id),
        .tx_cancel_generation(tx_cancel_generation),
        .tx_cancelled_valid(tx_cancelled_valid),
        .tx_cancelled_ready(tx_cancelled_ready),
        .tx_cancelled_id(tx_cancelled_id),
        .tx_cancelled_generation(tx_cancelled_generation),
        .tx_start(tx_start),
        .tx_done_pulse(tx_done_pulse),
        .tx_done_id(tx_done_id),
        .tx_done_generation(tx_done_generation),
        .tx_done_status(tx_done_status),
        .tx_done_clocked_length(tx_done_clocked_length),
        .tx_done_wire_quiescent(tx_done_wire_quiescent),
        .rx_meta_valid(rx_meta_valid),
        .rx_meta_ready(rx_meta_ready),
        .rx_transfer_id(rx_transfer_id),
        .rx_generation(rx_generation),
        .rx_request_length(rx_request_length),
        .rx_length(rx_length),
        .rx_status(rx_status),
        .rx_byte_valid(rx_byte_valid),
        .rx_byte_ready(rx_byte_ready),
        .rx_byte_data(rx_byte_data),
        .rx_byte_last(rx_byte_last),
        .rx_discard_valid(rx_discard_valid),
        .rx_discard_ready(rx_discard_ready),
        .rx_discard_id(rx_discard_id),
        .rx_discard_generation(rx_discard_generation),
        .phy_resync_valid(phy_resync_valid),
        .phy_resync_ready(phy_resync_ready),
        .phy_resync_done(phy_resync_done),
        .phy_pending(phy_pending),.wire_active(wire_active));
    fpga_stm_link #(.MAX_BYTES(769),.SCK_PERIOD_CYCLES(SCK_PERIOD_CYCLES),
        .CS_SETUP_CYCLES(CS_SETUP_CYCLES),.CS_HOLD_CYCLES(CS_HOLD_CYCLES),.TX_ONLY(TX_ONLY)) phy(
        .aclk(aclk),.aresetn(aresetn && phy_aresetn),.enable(enable),
        .tx_cmd_valid(tx_cmd_valid),
        .tx_cmd_ready(tx_cmd_ready),
        .tx_transfer_id(tx_transfer_id),
        .tx_generation(tx_generation),
        .tx_length(tx_length),
        .tx_byte_valid(tx_byte_valid),
        .tx_byte_ready(tx_byte_ready),
        .tx_byte_data(tx_byte_data),
        .tx_byte_last(tx_byte_last),
        .tx_fault_valid(tx_fault_valid),
        .tx_fault_ready(tx_fault_ready),
        .tx_fault_id(tx_fault_id),
        .tx_fault_generation(tx_fault_generation),
        .tx_fault_status(tx_fault_status),
        .tx_fault_length(tx_fault_length),
        .tx_cancel_valid(tx_cancel_valid),
        .tx_cancel_ready(tx_cancel_ready),
        .tx_cancel_id(tx_cancel_id),
        .tx_cancel_generation(tx_cancel_generation),
        .tx_cancelled_valid(tx_cancelled_valid),
        .tx_cancelled_ready(tx_cancelled_ready),
        .tx_cancelled_id(tx_cancelled_id),
        .tx_cancelled_generation(tx_cancelled_generation),
        .tx_start(tx_start),
        .tx_done_pulse(tx_done_pulse),
        .tx_done_id(tx_done_id),
        .tx_done_generation(tx_done_generation),
        .tx_done_status(tx_done_status),
        .tx_done_clocked_length(tx_done_clocked_length),
        .tx_done_wire_quiescent(tx_done_wire_quiescent),
        .rx_meta_valid(rx_meta_valid),
        .rx_meta_ready(rx_meta_ready),
        .rx_transfer_id(rx_transfer_id),
        .rx_generation(rx_generation),
        .rx_request_length(rx_request_length),
        .rx_length(rx_length),
        .rx_status(rx_status),
        .rx_byte_valid(rx_byte_valid),
        .rx_byte_ready(rx_byte_ready),
        .rx_byte_data(rx_byte_data),
        .rx_byte_last(rx_byte_last),
        .rx_discard_valid(rx_discard_valid),
        .rx_discard_ready(rx_discard_ready),
        .rx_discard_id(rx_discard_id),
        .rx_discard_generation(rx_discard_generation),
        .phy_resync_valid(phy_resync_valid),
        .phy_resync_ready(phy_resync_ready),
        .phy_resync_done(phy_resync_done),
        .stm_rx_ready(stm_rx_ready),.stm_miso(stm_miso),.stm_cs_n(stm_cs_n),.stm_sclk(stm_sclk),.stm_mosi(stm_mosi),
        .pending(phy_pending),.wire_active(wire_active),.rx_timeout_pulse(),
        .accepted_count(),.completed_count(),.failed_count(),.fault_count(),.cancel_count(),
        .ready_timeout_count(),.wire_timeout_count(),.rx_timeout_count(),.rx_discard_count());
endmodule
