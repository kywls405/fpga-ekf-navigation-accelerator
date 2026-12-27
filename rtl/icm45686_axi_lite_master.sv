`timescale 1ns / 1ps
// Reused from the verified 2026-10-11 sensor bring-up.
module icm45686_axi_lite_master #(
    parameter int unsigned ADDR_WIDTH = 9
)(
    // Clock and reset
    input  logic                  clk,
    input  logic                  resetn,

    // Command from the sensor controller
    input  logic                  cmd_valid,
    output logic                  cmd_ready,
    input  logic                  cmd_write,
    input  logic [ADDR_WIDTH-1:0] cmd_addr,
    input  logic [31:0]           cmd_wdata,
    input  logic [3:0]            cmd_wstrb,

    // Response to the sensor controller
    output logic                  rsp_valid,
    input  logic                  rsp_ready,
    output logic [31:0]           rsp_rdata,
    output logic [1:0]            rsp_resp,

    // AXI write address channel
    output logic [ADDR_WIDTH-1:0] m_axi_awaddr,
    output logic                  m_axi_awvalid,
    input  logic                  m_axi_awready,

    // AXI write data channel
    output logic [31:0]           m_axi_wdata,
    output logic [3:0]            m_axi_wstrb,
    output logic                  m_axi_wvalid,
    input  logic                  m_axi_wready,

    // AXI write response channel
    input  logic [1:0]            m_axi_bresp,
    input  logic                  m_axi_bvalid,
    output logic                  m_axi_bready,

    // AXI read address channel
    output logic [ADDR_WIDTH-1:0] m_axi_araddr,
    output logic                  m_axi_arvalid,
    input  logic                  m_axi_arready,

    // AXI read data channel
    input  logic [31:0]           m_axi_rdata,
    input  logic [1:0]            m_axi_rresp,
    input  logic                  m_axi_rvalid,
    output logic                  m_axi_rready
);

    // Control logic
        typedef enum logic [2:0] {
        ST_IDLE,
        ST_WRITE_SEND,
        ST_WRITE_RESP,
        ST_READ_ADDR,
        ST_READ_DATA,
        ST_RESPONSE
    } state_t;

    state_t state;

    // Accept a command only when idle.
    assign cmd_ready = resetn && (state == ST_IDLE);

    // Hold the response until the controller accepts it.
    assign rsp_valid = resetn && (state == ST_RESPONSE);

    // Accept AXI responses in the corresponding states.
    assign m_axi_bready = resetn && (state == ST_WRITE_RESP);
    assign m_axi_rready = resetn && (state == ST_READ_DATA);

    always_ff @(posedge clk) begin
        if (!resetn) begin
            state         <= ST_IDLE;

            m_axi_awaddr  <= '0;
            m_axi_awvalid <= 1'b0;

            m_axi_wdata   <= 32'd0;
            m_axi_wstrb   <= 4'b0000;
            m_axi_wvalid  <= 1'b0;

            m_axi_araddr  <= '0;
            m_axi_arvalid <= 1'b0;

            rsp_rdata     <= 32'd0;
            rsp_resp      <= 2'b00;
        end
        else begin
            case (state)

                ST_IDLE: begin
                    if (cmd_valid && cmd_ready) begin
                        if (cmd_write) begin
                            // Launch address and data together.
                            m_axi_awaddr  <= cmd_addr;
                            m_axi_awvalid <= 1'b1;

                            m_axi_wdata   <= cmd_wdata;
                            m_axi_wstrb   <= cmd_wstrb;
                            m_axi_wvalid  <= 1'b1;

                            state <= ST_WRITE_SEND;
                        end
                        else begin
                            m_axi_araddr  <= cmd_addr;
                            m_axi_arvalid <= 1'b1;

                            state <= ST_READ_ADDR;
                        end
                    end
                end

                ST_WRITE_SEND: begin
                    // Address and data can be accepted separately.
                    if (m_axi_awvalid && m_axi_awready)
                        m_axi_awvalid <= 1'b0;

                    if (m_axi_wvalid && m_axi_wready)
                        m_axi_wvalid <= 1'b0;

                    // VALID=0 means that channel was already accepted.
                    if ((!m_axi_awvalid || m_axi_awready) &&
                        (!m_axi_wvalid  || m_axi_wready)) begin
                        state <= ST_WRITE_RESP;
                    end
                end

                ST_WRITE_RESP: begin
                    if (m_axi_bvalid && m_axi_bready) begin
                        rsp_rdata <= 32'd0;
                        rsp_resp  <= m_axi_bresp;

                        state <= ST_RESPONSE;
                    end
                end

                ST_READ_ADDR: begin
                    if (m_axi_arvalid && m_axi_arready) begin
                        m_axi_arvalid <= 1'b0;

                        state <= ST_READ_DATA;
                    end
                end

                ST_READ_DATA: begin
                    if (m_axi_rvalid && m_axi_rready) begin
                        rsp_rdata <= m_axi_rdata;
                        rsp_resp  <= m_axi_rresp;

                        state <= ST_RESPONSE;
                    end
                end

                ST_RESPONSE: begin
                    if (rsp_valid && rsp_ready)
                        state <= ST_IDLE;
                end

                default: begin
                    state         <= ST_IDLE;
                    m_axi_awvalid <= 1'b0;
                    m_axi_wvalid  <= 1'b0;
                    m_axi_arvalid <= 1'b0;
                end

            endcase
        end
    end
    
endmodule
