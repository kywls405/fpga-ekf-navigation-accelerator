`timescale 1ns/1ps
// One reserved result slot. Does not launch EKF_ENGINE, own sensor FIFOs, or feed PKT2.
// TOP must reserve on one edge BEFORE asserting ap_start, and retain all EKF_ENGINE
// inputs/start through ap_ready. Capture and EKF_ENGINE use the same clock/reset epoch.
module packet_ekf_engine_capture (
    input wire clk, resetn,
    input wire reserve_valid,
    output wire reserve_ready,
    input packet_ekf_engine_pkg::ekf_engine_context_t reserve_context,
    input wire reserve_init_imu_tag_valid,
    input wire [128:0] reserve_init_imu_tag,
    input wire ekf_engine_ap_start, ekf_engine_ap_ready, ekf_engine_ap_done,
    input wire ekf_engine_init_record,
    input wire [31:0] ekf_engine_command,
    input packet_ekf_engine_pkg::ekf_engine_raw_t ekf_engine_outputs,
    output wire ekf_engine_ap_continue,
    output wire snapshot_valid,
    input wire snapshot_ready,
    output packet_ekf_engine_pkg::ekf_engine_snapshot_t snapshot,
    output wire [2462:0] initial_record,
    output wire initial_record_available, init_complete,
    output wire numeric_commit, load_applied,
    output wire producer_busy, faulted,
    output logic [31:0] capture_count, ack_count, pop_count, protocol_error_count
);
    import packet_ekf_engine_pkg::*;
    typedef enum logic [2:0] {IDLE, RESERVED, ACTIVE, ACK, WAIT_CLEAR, FAULT} phase_t;
    phase_t phase;
    ekf_engine_snapshot_t saved;
    logic full, ready_seen;
    logic expected_init_imu_valid;
    logic [128:0] expected_init_imu_tag;
    logic [31:0] active_faults, input_faults, terminal_faults;
    wire pop = snapshot_valid && snapshot_ready;
    assign reserve_ready = resetn && phase==IDLE && !ekf_engine_ap_done &&
                           !ekf_engine_ap_start && (!full || snapshot_ready);
    assign snapshot_valid = resetn && full;
    assign snapshot = saved;
    // Copy is registered on the preceding edge. Exactly one common ACK cycle.
    assign ekf_engine_ap_continue = resetn && phase==ACK && ekf_engine_ap_done;
    assign producer_busy = resetn && phase!=IDLE;
    assign faulted = resetn && phase==FAULT;
    assign initial_record = {saved.raw.baro_reference,saved.raw.gps_reference,
        saved.raw.mag_tag,saved.raw.imu_tag,saved.raw.pdiag_bits,
        saved.raw.state_bits,saved.raw.state_stamp,saved.raw.info[257]};
    assign initial_record_available = snapshot_valid && saved.request.init_record && saved.raw.info[257];
    assign init_complete = initial_record_available && saved.faults==0 &&
        saved.raw.info[224:193]==5 && saved.raw.info[31:0]==1;
    // These classify status only; they are NOT a packet_result_t or enqueue ACK.
    assign numeric_commit = snapshot_valid && !saved.request.init_record &&
        sensor_command(saved.request.command) && saved.request.check_echo &&
        saved.faults==0 && saved.raw.result[31:0]==1 && saved.raw.result[35];
    assign load_applied = snapshot_valid && !saved.request.init_record &&
        saved.request.command==0 && saved.faults==0 &&
        saved.raw.result[31:0]==1 && saved.raw.result[32];

    always_comb begin
        input_faults=0;
        if (ekf_engine_init_record != saved.request.init_record) input_faults |= F_MODE;
        if (ekf_engine_command != saved.request.command) input_faults |= F_COMMAND;
        if (phase==ACTIVE && !ready_seen && !ekf_engine_ap_ready && !ekf_engine_ap_start)
            input_faults |= F_START;
        // Inputs may be released after ready; use the reserved mode, never live mode.
        if (phase==ACTIVE && (ready_seen || ekf_engine_ap_ready)) input_faults=0;
        terminal_faults=active_faults | input_faults;
        if (!ready_seen && !ekf_engine_ap_ready) terminal_faults |= F_DONE_BEFORE_READY;
        if (saved.request.init_record) begin
            terminal_faults |= init_echo_faults(saved.request,ekf_engine_outputs);
            if (init_final_result(saved.request,ekf_engine_outputs)) begin
                if (expected_init_imu_valid !== 1'b1) terminal_faults |= F_INIT_PROVENANCE;
                else if (ekf_engine_outputs.imu_tag !== expected_init_imu_tag) terminal_faults |= F_TAG;
            end
        end else if (saved.request.check_echo) begin
                if (ekf_engine_outputs.result[384:256] != descriptor_tag(saved.request.descriptor))
                    terminal_faults |= F_TAG;
                if (ekf_engine_outputs.result[127:96] != {24'b0,saved.request.descriptor.source})
                    terminal_faults |= F_SOURCE;
        end
    end
    always_ff @(posedge clk) begin
        if (!resetn) begin
            phase<=IDLE; saved<='0; full<=0; ready_seen<=0; active_faults<=0;
            expected_init_imu_valid<=0;expected_init_imu_tag<='0;
            capture_count<=0; ack_count<=0; pop_count<=0; protocol_error_count<=0;
        end else begin
            if (pop) begin full<=0; pop_count<=pop_count+1; end
            case(phase)
                IDLE: begin
                    if (ekf_engine_ap_start || ekf_engine_ap_done) begin
                        // No owner: never ACK or attach this event to a new descriptor.
                        phase<=FAULT; protocol_error_count<=protocol_error_count+1;
                    end else if (reserve_valid && reserve_ready) begin
                        saved.request<=reserve_context;
                        expected_init_imu_valid<=reserve_init_imu_tag_valid;
                        expected_init_imu_tag<=reserve_init_imu_tag;
                        active_faults<=context_faults(reserve_context);
                        ready_seen<=0; phase<=RESERVED;
                    end
                end
                RESERVED: begin
                    if (ekf_engine_ap_done) begin
                        phase<=FAULT; protocol_error_count<=protocol_error_count+1;
                    end else if (ekf_engine_ap_start) begin
                        active_faults<=active_faults | input_faults;
                        ready_seen<=ekf_engine_ap_ready; phase<=ACTIVE;
                    end
                end
                ACTIVE: begin
                    active_faults<=active_faults | input_faults;
                    if (ekf_engine_ap_ready) ready_seen<=1;
                    if (ekf_engine_ap_done) begin
                        saved.raw<=ekf_engine_outputs;
                        saved.valid_groups<=saved.request.init_record ? EKF_ENGINE_INIT_GROUPS : EKF_ENGINE_RUN_GROUPS;
                        saved.faults<=terminal_faults;
                        full<=1; capture_count<=capture_count+1; phase<=ACK;
                        if (terminal_faults!=0) protocol_error_count<=protocol_error_count+1;
                    end
                end
                ACK: begin
                    if (ekf_engine_ap_done) ack_count<=ack_count+1;
                    else protocol_error_count<=protocol_error_count+1;
                    phase<=WAIT_CLEAR;
                end
                WAIT_CLEAR: if (!ekf_engine_ap_done && !ekf_engine_ap_start) phase<=IDLE;
                FAULT: begin end // A coordinated reset, not an invented EKF_ENGINE cancel, recovers.
                default: phase<=FAULT;
            endcase
        end
    end
endmodule
