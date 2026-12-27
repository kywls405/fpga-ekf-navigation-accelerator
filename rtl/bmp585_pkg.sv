`timescale 1ns/1ps
package bmp585_pkg;
    localparam logic [7:0] ERR_ID=8'h11, ERR_NVM=8'h12,
        ERR_CONFIG=8'h13, ERR_DRDY_TIMEOUT=8'h14, ERR_STATUS=8'h15,
        ERR_RANGE=8'h16, ERR_POR=8'h17, ERR_AXI=8'h21,
        ERR_TRANSPORT_TIMEOUT=8'h22, ERR_LENGTH=8'h23, ERR_SPI=8'h24;
    localparam logic [7:0] OSR_CONFIG=8'h58;
    // ODR field 12 (80 Hz) is compatible with x8/x1. Forced trigger timing is
    // independently controlled by the 13 ms FPGA schedule, not this ODR field.
    localparam logic [7:0] STANDBY_CONFIG=8'hB0, FORCED_CONFIG=8'hB2;
    // Default pad drive, enabled, push-pull, active HIGH, LATCHED.
    localparam logic [7:0] INTERRUPT_CONFIG=8'h3B;
    localparam logic [31:0] RECORD_MAGIC=32'h31524142; // bytes "BAR1"

    localparam logic [31:0] CONVERTED_MAGIC=32'h32524142; // withdrawn reference prototype "BAR2"
    localparam logic [31:0] SI_RECORD_MAGIC=32'h33524142; // active "BAR3"
    localparam logic [7:0] SI_RECORD_VERSION=8'd3;
    // All public physical values are binary32 bit patterns. Native BAR1 stays internal.
    function automatic logic [31:0] fixed_to_f32(input logic signed [63:0] value,input integer frac);
        logic signbit; logic [63:0] magnitude,mantissa,remainder,halfway;
        integer msb,shift,exponent;
        signbit=value[63];magnitude=signbit ? (~$unsigned(value)+64'd1) : $unsigned(value);
        if(magnitude==0) return 32'b0;
        msb=-1;
        for(integer i=63;i>=0;i=i-1) if(msb<0 && magnitude[i]) msb=i;
        exponent=msb-frac+127;shift=msb-23;
        if(shift>0) begin
            mantissa=magnitude>>shift;
            remainder=magnitude&((64'd1<<shift)-1);
            halfway=64'd1<<(shift-1);
            if(remainder>halfway || (remainder==halfway && mantissa[0])) mantissa=mantissa+1;
            if(mantissa[24]) begin mantissa=mantissa>>1;exponent=exponent+1;end
        end else mantissa=magnitude<<(-shift);
        if(exponent<=0) return 32'b0;
        if(exponent>=255) return {signbit,8'hff,23'b0};
        return {signbit,exponent[7:0],mantissa[22:0]};
    endfunction

    function automatic logic signed [63:0] f32_to_fixed(input logic [31:0] bits,input integer frac);
        logic [63:0] magnitude,remainder,halfway;
        integer shift;
        magnitude={40'b0,1'b1,bits[22:0]};
        if(bits[30:23]==0) magnitude={41'b0,bits[22:0]};
        shift=(bits[30:23]==0 ? -126 : integer'(bits[30:23])-127)-23+frac;
        if(shift>=40) magnitude=64'h7fff_ffff_ffff_ffff;
        else if(shift>=0) magnitude=magnitude<<shift;
        else if(shift<=-64) magnitude=0;
        else begin
            remainder=magnitude&((64'd1<<(-shift))-1);
            halfway=64'd1<<(-shift-1);
            magnitude=magnitude>>(-shift);
            if(remainder>halfway || (remainder==halfway && magnitude[0])) magnitude=magnitude+1;
        end
        return bits[31] ? -$signed(magnitude) : $signed(magnitude);
    endfunction

    function automatic logic reference_fields_ok(input logic [31:0] p,t,h);
        logic signed [63:0] tc,hq;
        tc=f32_to_fixed(t,16);hq=f32_to_fixed(h,16);
        return p[30:23]!=8'hff && t[30:23]!=8'hff && h[30:23]!=8'hff &&
            !p[31] && p>=32'h46ea6000 && p<=32'h47f42400 &&
            tc>=-64'sd2621440 && tc<=64'sd5570560 &&
            hq>=-64'sd3276800000 && hq<=64'sd3276800000;
    endfunction

endpackage
