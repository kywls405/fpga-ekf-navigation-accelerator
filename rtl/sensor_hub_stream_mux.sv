// Four independent native streams, one registered round-robin output.
// Source order: IMU, GNSS, MAG, BARO. No sensor record is modified.
module sensor_hub_stream_mux(
    input wire aclk,aresetn,
    input wire [4095:0] s_data,
    input wire [511:0] s_keep,
    input wire [3:0] s_valid,s_last,
    output logic [3:0] s_ready,
    output logic [1023:0] m_data,
    output logic [127:0] m_keep,
    output logic [7:0] m_source,
    output logic m_valid,m_last,
    input wire m_ready
);
    logic [1:0] next_source;
    // Decode a one-hot grant before the wide datapath. No integer-sized index
    // or variable 1024-bit slice is needed for these four fixed input lanes.
    always_comb begin
        s_ready=0;
        if(aresetn && (!m_valid || m_ready)) begin
            case(next_source)
              0:if(s_valid[0]) s_ready=4'b0001;
                else if(s_valid[1]) s_ready=4'b0010;
                else if(s_valid[2]) s_ready=4'b0100;
                else if(s_valid[3]) s_ready=4'b1000;
              1:if(s_valid[1]) s_ready=4'b0010;
                else if(s_valid[2]) s_ready=4'b0100;
                else if(s_valid[3]) s_ready=4'b1000;
                else if(s_valid[0]) s_ready=4'b0001;
              2:if(s_valid[2]) s_ready=4'b0100;
                else if(s_valid[3]) s_ready=4'b1000;
                else if(s_valid[0]) s_ready=4'b0001;
                else if(s_valid[1]) s_ready=4'b0010;
              3:if(s_valid[3]) s_ready=4'b1000;
                else if(s_valid[0]) s_ready=4'b0001;
                else if(s_valid[1]) s_ready=4'b0010;
                else if(s_valid[2]) s_ready=4'b0100;
              default:;
            endcase
        end
    end
    always_ff @(posedge aclk) begin
        if(!aresetn) begin
            next_source<=0;m_data<=0;m_keep<=0;m_source<=0;m_valid<=0;m_last<=0;
        end else if(!m_valid || m_ready) begin
            m_valid<=|s_ready;
            if(|s_ready) begin
                // Grants are one-hot. Mask each fixed lane before the shared OR.
                m_data<=({1024{s_ready[0]}} & s_data[1023:0]) |
                        ({1024{s_ready[1]}} & s_data[2047:1024]) |
                        ({1024{s_ready[2]}} & s_data[3071:2048]) |
                        ({1024{s_ready[3]}} & s_data[4095:3072]);
                m_keep<=({128{s_ready[0]}} & s_keep[127:0]) |
                        ({128{s_ready[1]}} & s_keep[255:128]) |
                        ({128{s_ready[2]}} & s_keep[383:256]) |
                        ({128{s_ready[3]}} & s_keep[511:384]);
                m_source<={5'b0,s_ready[3],(s_ready[1]|s_ready[2]),(s_ready[0]|s_ready[2])};
                m_last<=|(s_last & s_ready);
                next_source<={(s_ready[1]|s_ready[2]),(s_ready[0]|s_ready[2])};
            end // With no grant, retain the same invalid payload and turn.
        end
    end
endmodule

