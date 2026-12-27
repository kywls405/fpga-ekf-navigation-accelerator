`timescale 1ns / 1ps
// Electra-compatible single-shot SET/RESET pair. One accepted start produces
// exactly one done pulse. Published XYZ are body-axis signed S-R counts;
// multiply by 100e-6/(2*16384) for tesla. No per-board calibration is applied.
module mmc5603_acquisition #(
    parameter int unsigned CLK_HZ = 100_000_000,
    parameter logic [6:0] DEVICE_ADDRESS = 7'h30,
    parameter logic [1:0] BANDWIDTH = 2'b01,
    parameter int unsigned POWERUP_WAIT_CYCLES = CLK_HZ / 100,
    parameter int unsigned RESET_WAIT_CYCLES = CLK_HZ / 40,
    parameter int unsigned SET_RESET_WAIT_CYCLES = CLK_HZ / 500,
    parameter int unsigned MEAS_WAIT_CYCLES = CLK_HZ / 200,
    parameter int unsigned READY_TIMEOUT_CYCLES = CLK_HZ / 100,
    parameter int unsigned OTP_TIMEOUT_CYCLES = CLK_HZ / 100,
    parameter bit REJECT_ZERO_PAIR = 1'b1
)(
    input logic clk, resetn, start,
    output logic busy, done, sample_valid, initialized, error,
    output logic [7:0] error_code, product_id, last_status,
    output logic signed [31:0] mag_x, mag_y, mag_z,
    output logic [19:0] raw_s_x, raw_s_y, raw_s_z,
    output logic [19:0] raw_r_x, raw_r_y, raw_r_z,
    output logic bus_start, bus_write,
    output logic [6:0] bus_dev_addr,
    output logic [7:0] bus_reg_addr, bus_wdata,
    output logic [4:0] bus_read_len,
    input logic bus_busy, bus_done, bus_error,
    input logic [7:0] bus_error_code,
    input logic [127:0] bus_rdata,
    input logic [4:0] bus_read_count
);
    typedef enum logic [2:0] {
        IDLE, DELAY, PREPARE, ISSUE, WAIT_RESPONSE, FINISH
    } state_t;
    typedef enum logic [3:0] {
        SOFT_RESET, OTP_STATUS, WRITE_BW, WRITE_MODE, READ_ID,
        CLEAR_DATA, SET_RESET, TRIGGER, MEAS_STATUS, READ_DATA
    } operation_t;
    state_t state;
    operation_t operation;
    logic start_pulse, reset_phase, timer_active;
    // Only the bounded delay/timeout state is narrowed. Public raw samples,
    // 32-bit diagnostics and all 64-bit timestamps retain their original width.
    localparam int unsigned DELAY_MAX_A =
        POWERUP_WAIT_CYCLES > RESET_WAIT_CYCLES ? POWERUP_WAIT_CYCLES : RESET_WAIT_CYCLES;
    localparam int unsigned DELAY_MAX_B =
        SET_RESET_WAIT_CYCLES > MEAS_WAIT_CYCLES ? SET_RESET_WAIT_CYCLES : MEAS_WAIT_CYCLES;
    localparam int unsigned DELAY_MAX =
        DELAY_MAX_A > DELAY_MAX_B ? DELAY_MAX_A : DELAY_MAX_B;
    localparam int DELAY_WIDTH = DELAY_MAX == 0 ? 1 : $clog2({1'b0,DELAY_MAX}+33'd1);
    localparam int unsigned TIME_MAX_RAW =
        READY_TIMEOUT_CYCLES > OTP_TIMEOUT_CYCLES ? READY_TIMEOUT_CYCLES : OTP_TIMEOUT_CYCLES;
    localparam int unsigned TIME_MAX = TIME_MAX_RAW < 1 ? 1 : TIME_MAX_RAW;
    // The saturating counter reaches the inclusive timeout value. Widen the
    // constant addition so UINT32_MAX remains representable with 32 bits.
    localparam int TIMER_WIDTH = $clog2({1'b0,TIME_MAX}+33'd1);
    logic [DELAY_WIDTH-1:0] delay_remaining;
    logic [TIMER_WIDTH-1:0] timer_count, timer_limit;
    logic [19:0] set_x, set_y, set_z;
    wire expired = timer_count >= timer_limit;
    wire [19:0] decoded_x = {bus_rdata[7:0], bus_rdata[15:8], bus_rdata[55:52]};
    wire [19:0] decoded_y = {bus_rdata[23:16], bus_rdata[31:24], bus_rdata[63:60]};
    wire [19:0] decoded_z = {bus_rdata[39:32], bus_rdata[47:40], bus_rdata[71:68]};
    wire signed [31:0] delta_x = $signed({12'd0,set_x}) - $signed({12'd0,decoded_x});
    wire signed [31:0] delta_y = $signed({12'd0,decoded_y}) - $signed({12'd0,set_y});
    wire signed [31:0] delta_z = $signed({12'd0,decoded_z}) - $signed({12'd0,set_z});

    assign busy = resetn && state != IDLE;
    assign bus_start = resetn && start_pulse;
    assign bus_dev_addr = DEVICE_ADDRESS;

    task automatic fail(input logic [7:0] code);
        error <= 1;
        error_code <= code;
        initialized <= 0;
        timer_active <= 0;
        state <= FINISH;
    endtask

    always_ff @(posedge clk) begin
        if (!resetn) begin
            state <= IDLE; operation <= SOFT_RESET;
            start_pulse <= 0; reset_phase <= 0; timer_active <= 0;
            delay_remaining <= 0; timer_count <= 0; timer_limit <= 1;
            set_x <= 0; set_y <= 0; set_z <= 0;
            bus_write <= 0; bus_reg_addr <= 0; bus_wdata <= 0; bus_read_len <= 0;
            done <= 0; sample_valid <= 0; initialized <= 0; error <= 0;
            error_code <= 0; product_id <= 0; last_status <= 0;
            mag_x <= 0; mag_y <= 0; mag_z <= 0;
            raw_s_x <= 0; raw_s_y <= 0; raw_s_z <= 0;
            raw_r_x <= 0; raw_r_y <= 0; raw_r_z <= 0;
        end else begin
            start_pulse <= 0; done <= 0; sample_valid <= 0;
            if (timer_active && !expired) timer_count <= timer_count + 1;
            case (state)
                IDLE: if (start) begin
                    error <= 0; error_code <= 0; last_status <= 0;
                    reset_phase <= 0; timer_active <= 0; timer_count <= 0;
                    operation <= initialized ? CLEAR_DATA : SOFT_RESET;
                    delay_remaining <= initialized ? 0 : POWERUP_WAIT_CYCLES;
                    state <= initialized ? PREPARE : DELAY;
                end
                DELAY: begin
                    if (timer_active && expired) fail(operation == OTP_STATUS ? 8'h47 : 8'h43);
                    else if (delay_remaining <= 1) state <= PREPARE;
                    else delay_remaining <= delay_remaining - 1;
                end
                PREPARE: begin
                    bus_write <= 1; bus_wdata <= 0; bus_read_len <= 0;
                    state <= ISSUE;
                    case (operation)
                        SOFT_RESET: begin bus_reg_addr <= 8'h1C; bus_wdata <= 8'h80; end
                        WRITE_BW: begin bus_reg_addr <= 8'h1C; bus_wdata <= {6'd0,BANDWIDTH}; end
                        WRITE_MODE: begin bus_reg_addr <= 8'h1D; bus_wdata <= 0; end
                        READ_ID: begin bus_write <= 0; bus_reg_addr <= 8'h39; bus_read_len <= 1; end
                        OTP_STATUS, MEAS_STATUS: begin
                            bus_write <= 0; bus_reg_addr <= 8'h18; bus_read_len <= 1;
                        end
                        CLEAR_DATA, READ_DATA: begin
                            bus_write <= 0; bus_reg_addr <= 0; bus_read_len <= 9;
                        end
                        SET_RESET: begin bus_reg_addr <= 8'h1B; bus_wdata <= reset_phase ? 8'h10 : 8'h08; end
                        TRIGGER: begin bus_reg_addr <= 8'h1B; bus_wdata <= 8'h01; end
                        default: fail(8'h7F);
                    endcase
                end
                ISSUE: begin
                    if (timer_active && expired) fail(operation == OTP_STATUS ? 8'h47 : 8'h43);
                    else if (!bus_busy && !bus_done) begin
                        start_pulse <= 1; state <= WAIT_RESPONSE;
                    end
                end
                WAIT_RESPONSE: if (bus_done) begin
                    // Never abandon an issued lower-layer transaction on a timer.
                    state <= PREPARE;
                    if (bus_error) fail(bus_error_code != 0 ? bus_error_code : 8'h44);
                    else if (bus_error_code != 0) fail(8'h44);
                    else if (bus_read_count != (bus_write ? 5'd0 : bus_read_len)) fail(8'h42);
                    else case (operation)
                        SOFT_RESET: begin
                            operation <= OTP_STATUS; state <= DELAY;
                            delay_remaining <= RESET_WAIT_CYCLES;
                            timer_active <= 0;
                        end
                        OTP_STATUS: begin
                            last_status <= bus_rdata[7:0];
                            if (!timer_active) begin
                                timer_active <= 1; timer_count <= 0;
                                timer_limit <= OTP_TIMEOUT_CYCLES < 1 ? 1 : OTP_TIMEOUT_CYCLES;
                            end
                            if (timer_active && expired) fail(8'h47);
                            else if (bus_rdata[4]) begin timer_active <= 0; operation <= WRITE_BW; end
                            else operation <= OTP_STATUS;
                        end
                        WRITE_BW: operation <= WRITE_MODE;
                        WRITE_MODE: operation <= READ_ID;
                        READ_ID: begin
                            product_id <= bus_rdata[7:0];
                            if (bus_rdata[7:0] != 8'h10) fail(8'h40);
                            else begin initialized <= 1; operation <= CLEAR_DATA; end
                        end
                        CLEAR_DATA: operation <= SET_RESET;
                        SET_RESET: begin
                            operation <= TRIGGER; state <= DELAY;
                            delay_remaining <= SET_RESET_WAIT_CYCLES;
                        end
                        TRIGGER: begin
                            operation <= MEAS_STATUS; state <= DELAY;
                            delay_remaining <= MEAS_WAIT_CYCLES;
                            timer_active <= 1; timer_count <= 0;
                            timer_limit <= READY_TIMEOUT_CYCLES < 1 ? 1 : READY_TIMEOUT_CYCLES;
                        end
                        MEAS_STATUS: begin
                            last_status <= bus_rdata[7:0];
                            if (expired) fail(8'h43);
                            else if (bus_rdata[6]) begin timer_active <= 0; operation <= READ_DATA; end
                            else operation <= MEAS_STATUS;
                        end
                        READ_DATA: begin
                            if (!reset_phase) begin
                                set_x <= decoded_x; set_y <= decoded_y; set_z <= decoded_z;
                                reset_phase <= 1; operation <= SET_RESET;
                            end else if (REJECT_ZERO_PAIR &&
                                ({set_x,set_y,set_z,decoded_x,decoded_y,decoded_z} == 120'd0)) begin
                                // A zero field is valid (S=R near midscale). Two all-zero
                                // raw frames are instead reported as a diagnostic fault.
                                fail(8'h45);
                            end else begin
                                raw_s_x <= set_x; raw_s_y <= set_y; raw_s_z <= set_z;
                                raw_r_x <= decoded_x; raw_r_y <= decoded_y; raw_r_z <= decoded_z;
                                mag_x <= delta_x; mag_y <= delta_y; mag_z <= delta_z;
                                state <= FINISH;
                            end
                        end
                        default: fail(8'h7F);
                    endcase
                end
                FINISH: begin
                    done <= 1; sample_valid <= !error;
                    timer_active <= 0; state <= IDLE;
                end
                default: fail(8'h7F);
            endcase
        end
    end
endmodule
