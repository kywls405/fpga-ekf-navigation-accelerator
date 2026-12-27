`timescale 1ns/1ps
// Arty A7-100T transmit-only board candidate with the existing manual VIO controls.
module nav_sensor_board_tx_only (
    input wire clk100MHz, reset_btn,
    input wire gnss_rx,gnss_pps,imu_miso,imu_int1_n,baro_miso,baro_int,
    inout wire mmc_scl,mmc_sda,
    output wire gnss_tx,imu_cs_n,imu_sclk,imu_mosi,baro_cs_n,baro_sclk,baro_mosi,
    output wire stm_cs_n,stm_sclk,stm_mosi,
    output wire uart_tx,sensor_uart_tx,
    output wire [3:0] led
);
    // Button assertion is asynchronous; release is synchronized to 100 MHz.
    (* ASYNC_REG = "TRUE" *) logic [1:0] reset_release=2'b00;
    always @(posedge clk100MHz or posedge reset_btn) begin
        if(reset_btn)reset_release<=2'b00;
        else reset_release<={reset_release[0],1'b1};
    end
    wire aresetn=reset_release[1];

    // One counter is shared with the sensor HUB and navigation logic.
    logic [63:0] time_ticks=64'd0;
    always @(posedge clk100MHz)begin
        if(!aresetn)time_ticks<=64'd0;
        else time_ticks<=time_ticks+64'd1;
    end

    wire [63:0] manual_session;
    wire [31:0] manual_epoch;
    wire [7:0] manual_control;
    // VIO outputs do not reset with the button. Require every control to be
    // observed low after a global reset before honoring a new command.
    logic controls_armed=1'b0;
    always @(posedge clk100MHz)begin
        if(!aresetn)controls_armed<=1'b0;
        else if(manual_control==8'd0)controls_armed<=1'b1;
    end
    wire enable=controls_armed && manual_control[0];
    wire debug_enable=controls_armed && manual_control[1];
    wire sensor_debug_enable=controls_armed && manual_control[2];
    wire test_mode=controls_armed && manual_control[3];
    wire run_epoch_valid=controls_armed && manual_control[4];
    wire session_load_valid=controls_armed && manual_control[5];
    wire phy_aresetn=aresetn && !(controls_armed && manual_control[6]);
    wire link_resume=controls_armed && manual_control[7];

    wire session_load_ready,run_enabled,faulted,session_confirmed,peer_lost,link_fault;
    wire [31:0] fault_flags,init_stage,reserve_count,launch_count,response_count;
    wire [31:0] queue_occupied,enqueued_count,released_count,abandoned_count;
    wire [127:0] ingress_levels,ingress_accepted,ingress_popped,ingress_blocked;
    wire [127:0] inactive_counts,prestage_counts,dispatched_counts;
    wire [3:0] initialized,have_record,latest_valid;
    wire [127:0] sensor_accepted_counts,sensor_valid_counts,sensor_invalid_counts;
    wire [127:0] sensor_fifo_drops,sensor_error_counts;
    wire [31:0] sensor_bad_format_count,sensor_debug_drop_count,sensor_debug_sent_count;

    // Leave room for STM32F405 SPI3 NSS setup after FPGA pad skew.
    // The counter above advances one tick per clock and shares this reset.
    nav_sensor_top #(.CS_SETUP_CYCLES(12),.UNIT_STEP_TICKS(1)) navigation(
        .aclk(clk100MHz),.aresetn(aresetn),.phy_aresetn(phy_aresetn),
        .enable(enable),.test_mode(test_mode),.debug_enable(debug_enable),.sensor_debug_enable(sensor_debug_enable),
        .time_ticks(time_ticks),.run_epoch(manual_epoch),.run_epoch_valid(run_epoch_valid),
        .gnss_rx(gnss_rx),.gnss_pps(gnss_pps),.imu_miso(imu_miso),.imu_int1_n(imu_int1_n),
        .baro_miso(baro_miso),.baro_int(baro_int),.mmc_scl(mmc_scl),.mmc_sda(mmc_sda),
        .gnss_tx(gnss_tx),.imu_cs_n(imu_cs_n),.imu_sclk(imu_sclk),.imu_mosi(imu_mosi),
        .baro_cs_n(baro_cs_n),.baro_sclk(baro_sclk),.baro_mosi(baro_mosi),.sensor_uart_tx(sensor_uart_tx),
        .session_load_valid(session_load_valid),.session_load_ready(session_load_ready),.session_load_id(manual_session),
        .link_resume(link_resume),.abandon_valid(1'b0),.abandon_ready(),.abandon_session(64'd0),.abandon_frame_id(32'd0),.abandon_reason(32'd0),
        .stm_cs_n(stm_cs_n),.stm_sclk(stm_sclk),.stm_mosi(stm_mosi),.uart_tx(uart_tx),
        .run_enabled(run_enabled),.faulted(faulted),.session_confirmed(session_confirmed),.peer_lost(peer_lost),.link_fault(link_fault),
        .fault_flags(fault_flags),.init_stage(init_stage),.reserve_count(reserve_count),.launch_count(launch_count),.response_count(response_count),
        .queue_occupied(queue_occupied),.enqueued_count(enqueued_count),.released_count(released_count),.abandoned_count(abandoned_count),
        .ingress_levels(ingress_levels),.ingress_accepted(ingress_accepted),.ingress_popped(ingress_popped),.ingress_blocked(ingress_blocked),
        .inactive_counts(inactive_counts),.prestage_counts(prestage_counts),.dispatched_counts(dispatched_counts),
        .initialized(initialized),.have_record(have_record),.latest_valid(latest_valid),
        .sensor_accepted_counts(sensor_accepted_counts),.sensor_valid_counts(sensor_valid_counts),.sensor_invalid_counts(sensor_invalid_counts),
        .sensor_fifo_drops(sensor_fifo_drops),.sensor_error_counts(sensor_error_counts),.sensor_bad_format_count(sensor_bad_format_count),
        .sensor_debug_drop_count(sensor_debug_drop_count),.sensor_debug_sent_count(sensor_debug_sent_count));

    assign led={link_fault || peer_lost,session_confirmed,faulted,run_enabled};
    // VIO IP must be generated with exactly these widths and zero initial
    // values for all output probes. This module has no default fake responses.
    nav_board_vio manual_io(
        .clk(clk100MHz),
        .probe_out0(manual_session),.probe_out1(manual_epoch),.probe_out2(manual_control),
        .probe_in0({aresetn,controls_armed,session_load_ready,session_confirmed,peer_lost,link_fault,run_enabled,faulted}),
        .probe_in1(fault_flags),.probe_in2(init_stage),.probe_in3(ingress_levels),
        .probe_in4({reserve_count,launch_count,response_count,queue_occupied}),
        .probe_in5({sensor_fifo_drops,initialized,have_record,latest_valid}),
        .probe_in6({ingress_accepted,ingress_popped}),
        .probe_in7({ingress_blocked,inactive_counts}),
        .probe_in8({prestage_counts,dispatched_counts}),
        .probe_in9({sensor_accepted_counts,sensor_valid_counts}),
        .probe_in10({sensor_invalid_counts,sensor_error_counts}),
        .probe_in11({sensor_bad_format_count,sensor_debug_drop_count,sensor_debug_sent_count,
                     enqueued_count,released_count,abandoned_count}));
endmodule
