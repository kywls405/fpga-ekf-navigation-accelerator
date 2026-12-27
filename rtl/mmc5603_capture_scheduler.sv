`timescale 1ns / 1ps
// Fixed start slots; an occupied slot is counted and skipped, never queued.
// time_ticks is sampled on the edge on which acquisition accepts acq_start.
module mmc5603_capture_scheduler #(
    parameter int unsigned PERIOD_CYCLES = 2_000_000
)(
    input logic clk, resetn, enable,
    input logic [63:0] time_ticks,
    input logic acq_busy, bus_busy, acq_done, acq_sample_valid, acq_error,
    input logic [7:0] acq_error_code, acq_product_id, acq_status,
    input logic signed [31:0] acq_x, acq_y, acq_z,
    output logic acq_start, result_pulse, have_result,
    output logic [31:0] attempt_count, success_count, error_count, missed_slots,
    output logic [31:0] latest_number,
    output logic latest_valid, latest_error, latest_overrun,
    output logic [7:0] latest_id, latest_code, latest_status,
    output logic signed [31:0] latest_x, latest_y, latest_z,
    output logic [63:0] latest_start_ticks, latest_done_ticks,
    output logic [63:0] latest_period_ticks, latest_latency_ticks
);
    localparam int unsigned PERIOD = PERIOD_CYCLES < 2 ? 2 : PERIOD_CYCLES;
    // Reload is PERIOD-1 and subtraction is guarded against zero.
    localparam int PHASE_WIDTH = PERIOD <= 2 ? 1 : $clog2(PERIOD);
    logic [PHASE_WIDTH-1:0] phase_count;
    logic waiting, have_start;
    logic [63:0] start_ticks, previous_start_ticks, period_ticks;
    wire result_ok = acq_sample_valid && !acq_error && acq_error_code == 0;
    always_ff @(posedge clk) begin
        if (!resetn) begin
            phase_count <= 0; waiting <= 0; have_start <= 0;
            acq_start <= 0; result_pulse <= 0; have_result <= 0;
            attempt_count <= 0; success_count <= 0; error_count <= 0; missed_slots <= 0;
            latest_number <= 0; latest_valid <= 0; latest_error <= 0; latest_overrun <= 0;
            latest_id <= 0; latest_code <= 0; latest_status <= 0;
            latest_x <= 0; latest_y <= 0; latest_z <= 0;
            latest_start_ticks <= 0; latest_done_ticks <= 0;
            latest_period_ticks <= 0; latest_latency_ticks <= 0;
            start_ticks <= 0; previous_start_ticks <= 0; period_ticks <= 0;
        end else begin
            acq_start <= 0; result_pulse <= 0;
            if (acq_start) begin
                attempt_count <= attempt_count + 1;
                start_ticks <= time_ticks;
                period_ticks <= have_start ? time_ticks - previous_start_ticks : 64'd0;
                previous_start_ticks <= time_ticks; have_start <= 1;
            end
            if (waiting && acq_done && !acq_start) begin
                waiting <= 0; result_pulse <= 1; have_result <= 1;
                latest_number <= attempt_count;
                latest_valid <= result_ok; latest_error <= !result_ok;
                latest_overrun <= (time_ticks - start_ticks) > PERIOD;
                latest_id <= acq_product_id;
                latest_code <= result_ok ? 8'h00 : (acq_error_code != 0 ? acq_error_code : 8'h44);
                latest_status <= acq_status;
                latest_start_ticks <= start_ticks; latest_done_ticks <= time_ticks;
                latest_period_ticks <= period_ticks;
                latest_latency_ticks <= time_ticks - start_ticks;
                if (result_ok) begin
                    latest_x <= acq_x; latest_y <= acq_y; latest_z <= acq_z;
                    success_count <= success_count + 1;
                end else error_count <= error_count + 1;
            end
            if (!enable) phase_count <= 0;
            else if (phase_count != 0) phase_count <= phase_count - 1;
            else begin
                phase_count <= PERIOD - 1;
                if (!waiting && !acq_start && !acq_busy && !bus_busy && !acq_done) begin
                    acq_start <= 1; waiting <= 1;
                end else missed_slots <= missed_slots + 1;
            end
        end
    end
endmodule
