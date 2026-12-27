`timescale 1ns / 1ps
// Exact rational body difference count -> IEEE754 binary32 Tesla, RNE.
// 3.0517578125e-9 = 1 / (625 * 2**19). No real/shortreal, FPU or HLS IP.
// Fixed-latency conversion in the same clock domain. Divide by 625 with two
// restoring steps per cycle; no combinational divider/multiplier or DSP.
// A start is accepted only while !busy. done pulses 22 cycles after acceptance.
// binary32 holds the last completed value, including while converting.
module mmc5603_tesla_binary32 (
    input  wire clk, resetn, start,
    input  wire signed [31:0] count,
    output logic [31:0] binary32,
    output wire busy,
    output logic done
);
    typedef enum logic [2:0] {IDLE, LEAD, NORMALIZE, SETUP, DIVIDE, ROUND, PACK} state_t;
    state_t state;
    logic sign_bit, is_zero;
    logic [4:0] leading_bit, digits_left;
    logic [31:0] magnitude, normalized;
    logic [33:0] numerator;
    logic [9:0] remainder_value;
    logic [24:0] quotient, rounded;
    logic [7:0] exponent_bits;
    assign busy = state != IDLE;

    // Balanced five-level leading-one search rather than a 32-entry mux chain.
    function automatic logic [4:0] highest_one(input logic [31:0] value);
        logic [31:0] probe;
        logic [4:0] position;
        begin
            probe=value; position=0;
            if (|probe[31:16]) begin probe={16'd0,probe[31:16]}; position[4]=1; end
            if (|probe[15:8]) begin probe={24'd0,probe[15:8]}; position[3]=1; end
            if (|probe[7:4]) begin probe={28'd0,probe[7:4]}; position[2]=1; end
            if (|probe[3:2]) begin probe={30'd0,probe[3:2]}; position[1]=1; end
            position[0]=probe[1];
            highest_one=position;
        end
    endfunction

    // Remainder is always <625. Each trial fits in 12 signed bits, and its
    // sign supplies both the quotient bit and the restore decision.
    wire [10:0] shifted_a = {remainder_value,numerator[33]};
    wire [11:0] trial_a = {1'b0,shifted_a} - 12'd625;
    wire [9:0] remain_a = trial_a[11] ? shifted_a[9:0] : trial_a[9:0];
    wire [10:0] shifted_b = {remain_a,numerator[32]};
    wire [11:0] trial_b = {1'b0,shifted_b} - 12'd625;
    wire [9:0] remain_b = trial_b[11] ? shifted_b[9:0] : trial_b[9:0];
    wire [10:0] twice_remainder = {remainder_value,1'b0};

    always_ff @(posedge clk) begin
        if (!resetn) begin
            state<=IDLE; done<=0; binary32<=0;
            sign_bit<=0; is_zero<=1; leading_bit<=0; digits_left<=0;
            magnitude<=0; normalized<=0; numerator<=0;
            remainder_value<=0; quotient<=0; rounded<=0; exponent_bits<=0;
        end else begin
            done<=0;
            case (state)
                IDLE: if (start) begin
                    sign_bit<=count[31]; is_zero<=count==0;
                    magnitude<=count[31] ? (~$unsigned(count)+32'd1) : $unsigned(count);
                    state<=LEAD;
                end
                LEAD: begin leading_bit<=highest_one(magnitude); state<=NORMALIZE; end
                NORMALIZE: begin
                    normalized<=magnitude << (5'd31-leading_bit);
                    state<=SETUP;
                end
                SETUP: begin
                    // N = normalized*2 or normalized*4. This replaces the
                    // previous second variable shift and retains every bit.
                    numerator<=normalized>=32'd2621440000 ?
                        {1'b0,normalized,1'b0} : {normalized,2'b0};
                    exponent_bits<={3'd0,leading_bit} +
                        (normalized>=32'd2621440000 ? 8'd99 : 8'd98);
                    quotient<=0; remainder_value<=0; digits_left<=16;
                    state<=DIVIDE;
                end
                DIVIDE: begin
                    numerator<={numerator[31:0],2'd0};
                    quotient<={quotient[22:0],!trial_a[11],!trial_b[11]};
                    remainder_value<=remain_b;
                    if (digits_left==0) state<=ROUND;
                    else digits_left<=digits_left-1'b1;
                end
                ROUND: begin
                    rounded<=quotient + ((twice_remainder>11'd625 ||
                        (twice_remainder==11'd625 && quotient[0])) ? 25'd1 : 25'd0);
                    state<=PACK;
                end
                PACK: begin
                    binary32<=is_zero ? 32'd0 :
                        {sign_bit,(exponent_bits+(rounded[24] ? 8'd1 : 8'd0)),
                         (rounded[24] ? rounded[23:1] : rounded[22:0])};
                    done<=1; state<=IDLE;
                end
                default: state<=IDLE;
            endcase
        end
    end
endmodule
