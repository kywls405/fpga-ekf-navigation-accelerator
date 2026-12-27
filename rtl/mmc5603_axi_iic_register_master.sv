`timescale 1ns / 1ps
// Reused from the verified 2026-10-11 sensor bring-up.
module mmc5603_axi_iic_register_master #(
    parameter int unsigned CLK_HZ = 100_000_000,

    // Default: 10 ms.
    // This limits I2C polling, not an indefinitely stalled AXI response.
    parameter int unsigned TIMEOUT_CYCLES = CLK_HZ / 100
)(
    input  logic         clk,
    input  logic         resetn,

    input  logic         start,
    input  logic         write_en,
    input  logic [6:0]   dev_addr,
    input  logic [7:0]   reg_addr,
    input  logic [7:0]   write_data,
    input  logic [4:0]   read_len,

    output logic         busy,
    output logic         done,
    output logic         error,
    output logic [7:0]   error_code,

    // Byte 0 is read_data[7:0].
    // Unused upper bytes remain zero.
    output logic [127:0] read_data,
    output logic [4:0]   read_count,

    output logic         cmd_valid,
    input  logic         cmd_ready,
    output logic         cmd_write,
    output logic [8:0]   cmd_addr,
    output logic [31:0]  cmd_wdata,
    output logic [3:0]   cmd_wstrb,

    input  logic         rsp_valid,
    output logic         rsp_ready,
    input  logic [31:0]  rsp_rdata,
    input  logic [1:0]   rsp_resp
);

    localparam logic [8:0] REG_ISR   = 9'h020;
    localparam logic [8:0] REG_SOFTR = 9'h040;
    localparam logic [8:0] REG_CR    = 9'h100;
    localparam logic [8:0] REG_SR    = 9'h104;
    localparam logic [8:0] REG_TX    = 9'h108;
    localparam logic [8:0] REG_RX    = 9'h10C;
    localparam logic [8:0] REG_RFD   = 9'h120;

    localparam logic [7:0] ERR_STATUS   = 8'h20;
    localparam logic [7:0] ERR_NACK     = 8'h31;
    localparam logic [7:0] ERR_ARB      = 8'h32;
    localparam logic [7:0] ERR_STOP     = 8'h33;
    localparam logic [7:0] ERR_EXTRA_RX = 8'h34;
    localparam logic [7:0] ERR_TIMEOUT  = 8'h35;
    localparam logic [7:0] ERR_LENGTH   = 8'h41;
    localparam logic [7:0] ERR_INTERNAL = 8'h7F;

    localparam int unsigned TIME_LIMIT =
        (TIMEOUT_CYCLES < 1) ? 1 : TIMEOUT_CYCLES;
    
    // At least 5 us before issuing a new I2C START.
    localparam int unsigned BUS_FREE_CYCLES =
        (CLK_HZ + 199_999) / 200_000;

    // Retain the original unsigned BUS_FREE_CYCLES==0 underflow behavior:
    // BUS_FREE_CYCLES-1 is then UINT32_MAX, so that corner keeps all 32 bits.
    localparam int BUS_FREE_WIDTH = BUS_FREE_CYCLES == 0 ? 32 :
        (BUS_FREE_CYCLES <= 1 ? 1 : $clog2(BUS_FREE_CYCLES));
    logic [BUS_FREE_WIDTH-1:0] bus_free_count;
    
    typedef enum logic [2:0] {
        ST_IDLE,
        ST_PREPARE,
        ST_SEND,
        ST_WAIT_RSP,
        ST_FINISH,
        ST_BUS_FREE
    } state_t;

    typedef enum logic [4:0] {
        OP_RESET,
        OP_RFD,
        OP_TX_RESET,
        OP_ENABLE,
        OP_INIT_SR,

        OP_CLEAR_ERR_READ,
        OP_CLEAR_ERR_WRITE,

        OP_START_WRITE,
        OP_POINTER,
        OP_CLEAR_TX_READ,
        OP_CLEAR_TX_WRITE,
        OP_TX_WAIT_ISR,
        OP_TX_WAIT_SR,

        OP_WRITE_STOP,
        OP_WRITE_WAIT_ISR,
        OP_WRITE_WAIT_SR,

        OP_START_READ,
        OP_READ_COUNT,
        OP_RX_WAIT_ISR,
        OP_RX_WAIT_SR,
        OP_READ_RX,

        OP_FINAL_ISR,
        OP_RECOVER
    } operation_t;

    state_t     state;
    operation_t operation;

    logic       request_write;
    logic [6:0] target_device;
    logic [7:0] target_register;
    logic [7:0] target_data;
    logic [4:0] target_length;

    logic [7:0]   isr_snapshot;
    logic [127:0] receive_buffer;
    logic [4:0]   byte_index;

    logic seen_bus_busy;
    logic payload_issued;

    logic        timer_active;
    // Saturates at inclusive TIME_LIMIT; preserve the full uint32 parameter.
    localparam int TIMER_WIDTH = $clog2({1'b0,TIME_LIMIT}+33'd1);
    logic [TIMER_WIDTH-1:0] timer_count;

    wire timed_out = (timer_count >= TIME_LIMIT);

    assign busy      = resetn && (state != ST_IDLE);
    assign cmd_valid = resetn && (state == ST_SEND);
    assign rsp_ready = resetn && (state == ST_WAIT_RSP);
    assign cmd_wstrb = 4'hF;

    // Called only after accepting an AXI response.
    // Never abandon an outstanding AXI transaction.
    task automatic fail_i2c(input logic [7:0] reason);
        begin
            error        <= 1'b1;
            error_code   <= reason;
            timer_active <= 1'b0;
            operation    <= OP_RECOVER;
            state        <= ST_PREPARE;
        end
    endtask

    always_ff @(posedge clk) begin
        if (!resetn) begin
            state           <= ST_IDLE;
            operation       <= OP_RESET;

            request_write   <= 1'b0;
            target_device   <= 7'd0;
            target_register <= 8'd0;
            target_data     <= 8'd0;
            target_length   <= 5'd0;

            cmd_write       <= 1'b0;
            cmd_addr        <= 9'd0;
            cmd_wdata       <= 32'd0;

            done            <= 1'b0;
            error           <= 1'b0;
            error_code      <= 8'h00;
            read_data       <= 128'd0;
            read_count      <= 5'd0;

            isr_snapshot    <= 8'd0;
            receive_buffer  <= 128'd0;
            byte_index      <= 5'd0;

            seen_bus_busy   <= 1'b0;
            payload_issued  <= 1'b0;

            timer_active    <= 1'b0;
            timer_count     <= 32'd0;
            
            bus_free_count <= 32'd0;
        end
        else begin
            done <= 1'b0;

            if (timer_active && !timed_out)
                timer_count <= timer_count + 32'd1;

            case (state)
                ST_IDLE: begin
                    timer_active <= 1'b0;

                    if (start) begin
                        request_write   <= write_en;
                        target_device   <= dev_addr;
                        target_register <= reg_addr;
                        target_data     <= write_data;
                        target_length   <= read_len;

                        error          <= 1'b0;
                        error_code     <= 8'h00;
                        read_data      <= 128'd0;
                        read_count     <= 5'd0;

                        receive_buffer <= 128'd0;
                        byte_index     <= 5'd0;
                        isr_snapshot   <= 8'd0;

                        seen_bus_busy  <= 1'b0;
                        payload_issued <= 1'b0;
                        timer_count    <= 32'd0;

                        operation <= OP_RESET;

                        if (!write_en &&
                            ((read_len == 0) || (read_len > 16))) begin
                            error      <= 1'b1;
                            error_code <= ERR_LENGTH;
                            state      <= ST_FINISH;
                        end
                        else begin
                            state <= ST_PREPARE;
                        end
                    end
                end

                ST_BUS_FREE: begin
                    if (bus_free_count >= BUS_FREE_CYCLES - 1) begin
                        state <= ST_PREPARE;
                    end
                    else begin
                        bus_free_count <= bus_free_count + 32'd1;
                    end
                end
                
                ST_PREPARE: begin
                    cmd_write <= 1'b1;
                    cmd_wdata <= 32'd0;
                    state     <= ST_SEND;

                    case (operation)
                        OP_RESET, OP_RECOVER: begin
                            cmd_addr  <= REG_SOFTR;
                            cmd_wdata <= 32'h0000_000A;
                        end

                        OP_RFD: begin
                            cmd_addr  <= REG_RFD;
                            cmd_wdata <= 32'h0000_000F;
                        end

                        OP_TX_RESET: begin
                            cmd_addr  <= REG_CR;
                            cmd_wdata <= 32'h0000_0002;
                        end

                        OP_ENABLE: begin
                            cmd_addr  <= REG_CR;
                            cmd_wdata <= 32'h0000_0001;
                        end

                        OP_INIT_SR,
                        OP_TX_WAIT_SR,
                        OP_WRITE_WAIT_SR,
                        OP_RX_WAIT_SR: begin
                            cmd_write <= 1'b0;
                            cmd_addr  <= REG_SR;
                        end

                        OP_CLEAR_ERR_READ,
                        OP_CLEAR_TX_READ,
                        OP_TX_WAIT_ISR,
                        OP_WRITE_WAIT_ISR,
                        OP_RX_WAIT_ISR,
                        OP_FINAL_ISR: begin
                            cmd_write <= 1'b0;
                            cmd_addr  <= REG_ISR;
                        end

                        OP_CLEAR_ERR_WRITE: begin
                            // ISR is toggle-on-write.
                            cmd_addr  <= REG_ISR;
                            cmd_wdata <=
                                {24'd0, (isr_snapshot & 8'h03)};
                        end

                        OP_START_WRITE: begin
                            // Dynamic START + 7-bit address + write bit.
                            cmd_addr  <= REG_TX;
                            cmd_wdata <=
                                32'h0000_0100 |
                                {24'd0, target_device, 1'b0};
                        end

                        OP_POINTER: begin
                            cmd_addr  <= REG_TX;
                            cmd_wdata <= {24'd0, target_register};
                        end

                        OP_CLEAR_TX_WRITE: begin
                            // Clear only the observed TX-empty event.
                            cmd_addr  <= REG_ISR;
                            cmd_wdata <=
                                {24'd0, (isr_snapshot & 8'h04)};
                        end

                        OP_WRITE_STOP: begin
                            // One data byte with dynamic STOP.
                            cmd_addr  <= REG_TX;
                            cmd_wdata <=
                                32'h0000_0200 | {24'd0, target_data};
                        end

                        OP_START_READ: begin
                            // Repeated START + address + read bit.
                            cmd_addr  <= REG_TX;
                            cmd_wdata <=
                                32'h0000_0100 |
                                {24'd0, target_device, 1'b1};
                        end

                        OP_READ_COUNT: begin
                            // Receive count with dynamic STOP.
                            // The IP generates the final master NACK.
                            cmd_addr  <= REG_TX;
                            cmd_wdata <=
                                32'h0000_0200 | {27'd0, target_length};
                        end

                        OP_READ_RX: begin
                            cmd_write <= 1'b0;
                            cmd_addr  <= REG_RX;
                        end

                        default: begin
                            error      <= 1'b1;
                            error_code <= ERR_INTERNAL;
                            state      <= ST_FINISH;
                        end
                    endcase
                end

                ST_SEND: begin
                    if (cmd_valid && cmd_ready)
                        state <= ST_WAIT_RSP;
                end

                ST_WAIT_RSP: begin
                    if (rsp_valid && rsp_ready) begin
                        state <= ST_PREPARE;

                        if (rsp_resp != 2'b00) begin
                            // 0x12: SLVERR, 0x13: DECERR.
                            error        <= 1'b1;
                            error_code   <= {6'b000100, rsp_resp};
                            timer_active <= 1'b0;
                            state        <= ST_FINISH;
                        end
                        else begin
                            case (operation)
                                OP_RESET:
                                    operation <= OP_RFD;

                                OP_RFD:
                                    operation <= OP_TX_RESET;

                                OP_TX_RESET:
                                    operation <= OP_ENABLE;

                                OP_ENABLE:
                                    operation <= OP_INIT_SR;

                                OP_INIT_SR: begin
                                    if (rsp_rdata[7:0] != 8'hC0) begin
                                        error      <= 1'b1;
                                        error_code <= ERR_STATUS;
                                        state      <= ST_FINISH;
                                    end
                                    else begin
                                        operation <= OP_CLEAR_ERR_READ;
                                    end
                                end

                                OP_CLEAR_ERR_READ: begin
                                    isr_snapshot <= rsp_rdata[7:0];
                                    operation    <= OP_CLEAR_ERR_WRITE;
                                end

                                OP_CLEAR_ERR_WRITE: begin
                                    operation      <= OP_START_WRITE;
                                    bus_free_count <= 32'd0;
                                    state          <= ST_BUS_FREE;
                                end

                                OP_START_WRITE: begin
                                    timer_count  <= 32'd0;
                                    timer_active <= 1'b1;
                                    operation    <= OP_POINTER;
                                end

                                OP_POINTER:
                                    operation <= OP_CLEAR_TX_READ;

                                OP_CLEAR_TX_READ: begin
                                    isr_snapshot <= rsp_rdata[7:0];
                                    operation    <= OP_CLEAR_TX_WRITE;
                                end

                                OP_CLEAR_TX_WRITE:
                                    operation <= OP_TX_WAIT_ISR;

                                OP_TX_WAIT_ISR: begin
                                    isr_snapshot <= rsp_rdata[7:0];

                                    if (rsp_rdata[0])
                                        fail_i2c(ERR_ARB);
                                    else if (rsp_rdata[1])
                                        fail_i2c(ERR_NACK);
                                    else if (timed_out)
                                        fail_i2c(ERR_TIMEOUT);
                                    else
                                        operation <= OP_TX_WAIT_SR;
                                end

                                OP_TX_WAIT_SR: begin
                                    if (rsp_rdata[2])
                                        seen_bus_busy <= 1'b1;

                                    // ISR[2]: complete TX pipeline empty.
                                    // SR[7] alone is insufficient.
                                    if (isr_snapshot[2] &&
                                        rsp_rdata[2]) begin
                                        if (request_write)
                                            operation <= OP_WRITE_STOP;
                                        else
                                            operation <= OP_START_READ;
                                    end
                                    else if (seen_bus_busy &&
                                             !rsp_rdata[2]) begin
                                        // Check fresh ISR to distinguish
                                        // a late NACK from unexpected STOP.
                                        operation <= OP_FINAL_ISR;
                                    end
                                    else if (timed_out) begin
                                        fail_i2c(ERR_TIMEOUT);
                                    end
                                    else begin
                                        operation <= OP_TX_WAIT_ISR;
                                    end
                                end

                                OP_WRITE_STOP: begin
                                    payload_issued <= 1'b1;
                                    operation      <= OP_WRITE_WAIT_ISR;
                                end

                                OP_WRITE_WAIT_ISR: begin
                                    if (rsp_rdata[0])
                                        fail_i2c(ERR_ARB);
                                    else if (rsp_rdata[1])
                                        fail_i2c(ERR_NACK);
                                    else
                                        operation <= OP_WRITE_WAIT_SR;
                                end

                                OP_WRITE_WAIT_SR: begin
                                    if (seen_bus_busy && !rsp_rdata[2])
                                        operation <= OP_FINAL_ISR;
                                    else if (timed_out)
                                        fail_i2c(ERR_TIMEOUT);
                                    else
                                        operation <= OP_WRITE_WAIT_ISR;
                                end

                                OP_START_READ:
                                    operation <= OP_READ_COUNT;

                                OP_READ_COUNT: begin
                                    payload_issued <= 1'b1;
                                    operation      <= OP_RX_WAIT_ISR;
                                end

                                OP_RX_WAIT_ISR: begin
                                    if (rsp_rdata[0])
                                        fail_i2c(ERR_ARB);
                                    else
                                        operation <= OP_RX_WAIT_SR;

                                    // ISR[1] can mean normal final NACK
                                    // while operating as master receiver.
                                end

                                OP_RX_WAIT_SR: begin
                                    // Drain available data before checking
                                    // whether STOP has already occurred.
                                    if (!rsp_rdata[6]) begin
                                        if (byte_index < target_length)
                                            operation <= OP_READ_RX;
                                        else
                                            fail_i2c(ERR_EXTRA_RX);
                                    end
                                    else if (seen_bus_busy &&
                                             !rsp_rdata[2]) begin
                                        operation <= OP_FINAL_ISR;
                                    end
                                    else if (timed_out) begin
                                        fail_i2c(ERR_TIMEOUT);
                                    end
                                    else begin
                                        operation <= OP_RX_WAIT_ISR;
                                    end
                                end

                                OP_READ_RX: begin
                                    if ((byte_index >= target_length) ||
                                        (byte_index >= 16)) begin
                                        fail_i2c(ERR_EXTRA_RX);
                                    end
                                    else begin
                                        receive_buffer[
                                            byte_index * 8 +: 8
                                        ] <= rsp_rdata[7:0];

                                        byte_index <= byte_index + 5'd1;
                                        operation  <= OP_RX_WAIT_ISR;
                                    end
                                end

                                OP_FINAL_ISR: begin
                                    if (rsp_rdata[0]) begin
                                        fail_i2c(ERR_ARB);
                                    end
                                    else if (!payload_issued) begin
                                        if (rsp_rdata[1])
                                            fail_i2c(ERR_NACK);
                                        else
                                            fail_i2c(ERR_STOP);
                                    end
                                    else if (request_write) begin
                                        // Includes NACK on the last
                                        // transmitted data byte.
                                        if (rsp_rdata[1]) begin
                                            fail_i2c(ERR_NACK);
                                        end
                                        else begin
                                            timer_active <= 1'b0;
                                            state        <= ST_FINISH;
                                        end
                                    end
                                    else if (byte_index != target_length) begin
                                        if (rsp_rdata[1])
                                            fail_i2c(ERR_NACK);
                                        else
                                            fail_i2c(ERR_STOP);
                                    end
                                    else begin
                                        // Publish only a complete,
                                        // successfully finished read.
                                        read_data    <= receive_buffer;
                                        read_count   <= byte_index;
                                        timer_active <= 1'b0;
                                        state        <= ST_FINISH;
                                    end
                                end

                                OP_RECOVER: begin
                                    // Software reset cannot force an
                                    // external device to release SDA/SCL.
                                    state <= ST_FINISH;
                                end

                                default: begin
                                    error      <= 1'b1;
                                    error_code <= ERR_INTERNAL;
                                    state      <= ST_FINISH;
                                end
                            endcase
                        end
                    end
                end

                ST_FINISH: begin
                    timer_active <= 1'b0;
                    done         <= 1'b1;
                    state        <= ST_IDLE;
                end

                default: begin
                    error        <= 1'b1;
                    error_code   <= ERR_INTERNAL;
                    timer_active <= 1'b0;
                    state        <= ST_FINISH;
                end
            endcase
        end
    end

endmodule
