`timescale 1ns/1ps
package packet_pkg;
    localparam int V3_MAX_BYTES=769, V3_FRAME_BITS=6152;
    localparam logic [7:0] V3_RUN=1,V3_INIT=2,V3_CONTROL=3,V3_ERROR=4;
    localparam logic [7:0] CTL_PREPARE=1,CTL_POLL=2,CTL_SESSION=3;
    localparam logic [7:0] ACK_APPLIED=1,ACK_ALREADY=2,ACK_BUSY=3,ACK_REJECT=4;
    localparam logic [15:0] NOT_APPLIED=1,BAD_FORMAT=2,IDENTITY_CONFLICT=3,FRAME_ORDER=4,SESSION_POLICY=5;
    localparam logic [31:0] V3_AUX_FAULT=512,V3_LAYOUT_FAULT=1024;
    function automatic logic [31:0] v3_crc_byte(input logic [31:0] state,input logic [7:0] data);
        logic [31:0] c;
        c=state^{24'b0,data};
        for(int i=0;i<8;i++) c=c[0] ? (c>>1)^32'hedb88320 : c>>1;
        return c;
    endfunction
    function automatic logic [255:0] v3_control(input logic [7:0] op,input logic [63:0] s,
            input logic [31:0] f,input logic [15:0] n,input logic [31:0] crc);
        logic [255:0] b;
        b='0;b[0+:32]=32'h334c5443;b[32+:8]=3;b[40+:8]=op;b[48+:16]=32;
        b[64+:64]=s;b[128+:32]=f;b[160+:16]=n;b[176+:8]=8'hc1;b[192+:32]=crc;
        return b; // CRC added sequentially by controller.
    endfunction
    function automatic logic [383:0] v3_event(input logic [31:0] e,w,f,t,status,detail,
            input logic [15:0] n,input logic [7:0] kind,present,input logic [31:0] seq,
            input logic [63:0] s,input logic [31:0] generation,input logic [7:0] ext_present);
        logic [383:0] b;
        b='0;b[0+:32]=e;b[32+:32]=w;b[64+:32]=f;b[96+:32]=t;
        b[128+:32]=status;b[160+:32]=detail;b[192+:16]=n;b[208+:8]=kind;
        b[216+:8]=present;b[224+:32]=seq;b[256+:64]=s;b[320+:32]=generation;b[352+:8]=ext_present;
        return b;
    endfunction
endpackage
