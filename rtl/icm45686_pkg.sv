`timescale 1ns/1ps
package icm45686_pkg;
    // IMU1/v2 keeps the 64-byte envelope; axis words are IEEE754 binary32 SI.
    // Unit scale only. Device-specific six-point scale/offset stay outside IP.
    localparam logic [7:0] IMU_RECORD_VERSION=8'd2;
    localparam logic [31:0] ACCEL_SI_SCALE_BITS=32'h3C1CE803; // 0.0095768f
    localparam logic [31:0] GYRO_SI_SCALE_BITS=32'h3B0B7DA2; // 0.00212846f
    localparam int SI_PUBLISH_STAGES=4;
    typedef struct packed {
        logic negative;
        logic zero;
        logic [7:0] exponent;
        logic [23:0] significand;
        logic guard_bit;
        logic sticky_bit;
    } si_normalized_t;
    localparam logic [7:0] ERR_ID=8'h11, ERR_CONFIG=8'h12,
        ERR_IREG=8'h13, ERR_DRDY_TIMEOUT=8'h14, ERR_OVERRUN=8'h15,
        ERR_AXI=8'h20, ERR_TRANSPORT_TIMEOUT=8'h21, ERR_SPI=8'h22,
        ERR_LENGTH=8'h23;
    localparam int INIT_STEPS=28;
    function automatic logic [127:0] init_tx(input int n);
        case(n)
          0,2: return 128'h00F2;
          1: return 128'h027F;
          3: return 128'h0F10;
          4: return 128'h051B;
          5: return 128'h051C;
          6: return 128'h0267A27C;
          8: return 128'h67A27C;
          10,15,20: return 128'h00FE;
          11: return 128'h81ACA47C;
          13: return 128'hACA47C;
          16: return 128'h0183A57C;
          18: return 128'h83A57C;
          21: return 128'h0018;
          22: return 128'h0416;
          23: return 128'h0090;
          24: return 128'h009B;
          25: return 128'h009C;
          26: return 128'h0098;
          27: return 128'h0096;
          default: return 128'h00FF;
        endcase
    endfunction
    function automatic logic [4:0] init_len(input int n);
        case(n)
          6,11,16: return 4;
          8,13,18: return 3;
          default: return 2;
        endcase
    endfunction
    function automatic logic is_ireg_poll(input int n);
        return n==7 || n==9 || n==12 || n==14 || n==17 || n==19;
    endfunction
    function automatic logic [7:0] check_mask(input int n);
        case(n)
          0,2,10,15,20,27: return 8'hFF;
          23: return 8'h0F;
          24,25: return 8'h7F;
          26: return 8'h07;
          default: return 0;
        endcase
    endfunction
    function automatic logic [7:0] check_value(input int n);
        case(n)
          0,2: return 8'hE9;
          10: return 8'h02;
          15: return 8'h81;
          20: return 8'h01;
          23: return 8'h0F;
          24,25: return 8'h05;
          27: return 8'h04;
          default: return 0;
        endcase
    endfunction
    function automatic logic signed [31:0] sext16(input logic [15:0] n);
        return {{16{n[15]}},n};
    endfunction

    // Exact integer times the binary32 scale significand. All integer input
    // bits are retained, including body Z=+32768 after sign-extended negation.
    function automatic logic [55:0] si_product(input logic signed [31:0] n,
                                              input logic gyro);
        logic [31:0] magnitude;
        logic [23:0] coefficient;
        magnitude=n[31] ? (~$unsigned(n)+32'd1) : $unsigned(n);
        coefficient=gyro ? {1'b1,GYRO_SI_SCALE_BITS[22:0]} :
                           {1'b1,ACCEL_SI_SCALE_BITS[22:0]};
        return {24'b0,magnitude} * {32'b0,coefficient};
    endfunction

    // Balanced leading-one search; no 56-element priority encoder chain.
    // Zero is encoded separately, so its arbitrary leading index is harmless.
    function automatic logic [5:0] si_leading(input logic [55:0] product);
        logic [63:0] value;
        logic [5:0] leading;
        value={8'b0,product};leading=0;
        if(|value[63:32]) begin value=value>>32;leading[5]=1;end
        if(|value[31:16]) begin value=value>>16;leading[4]=1;end
        if(|value[15:8]) begin value=value>>8;leading[3]=1;end
        if(|value[7:4]) begin value=value>>4;leading[2]=1;end
        if(|value[3:2]) begin value=value>>2;leading[1]=1;end
        if(value[1]) leading[0]=1;
        return leading;
    endfunction

    // Align the leading bit to a fixed position. Guard/sticky then use fixed
    // slices instead of dynamic bit selects and a variable-length reduction.
    function automatic si_normalized_t si_normalize(input logic [55:0] product,
        input logic [5:0] leading,input logic negative,input logic gyro);
        logic [55:0] aligned;
        si_normalized_t value;
        aligned=product<<(6'd55-leading);
        value.negative=negative;
        value.zero=product==0;
        value.exponent={2'b0,leading}+(gyro ? 8'd95 : 8'd97);
        value.significand=aligned[55:32];
        value.guard_bit=aligned[31];
        value.sticky_bit=|aligned[30:0];
        return value;
    endfunction

    // Round once, round-to-nearest/ties-to-even. Values are finite normal
    // binary32 numbers or exactly +0 for the supported native count domain.
    function automatic logic [31:0] si_round(input si_normalized_t value);
        logic [24:0] rounded;
        logic [7:0] exponent;
        logic [22:0] fraction;
        rounded={1'b0,value.significand}+
            {{24{1'b0}},(value.guard_bit && (value.sticky_bit || value.significand[0]))};
        exponent=value.exponent+{7'b0,rounded[24]};
        fraction=rounded[24] ? rounded[23:1] : rounded[22:0];
        if(value.zero) return 32'b0;
        return {value.negative,exponent,fraction};
    endfunction

    // Combinational composition for numerical checks. The synthesizable
    // frontend registers the three operations separately after the product.
    function automatic logic [31:0] si_encode(input logic [55:0] product,
        input logic negative,input logic gyro);
        return si_round(si_normalize(product,si_leading(product),negative,gyro));
    endfunction
endpackage
