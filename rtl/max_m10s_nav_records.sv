`timescale 1ns/1ps
// Preserve every checksum-valid 92-byte NAV-PVT, including no-fix and duplicate
// reports. Use-for-navigation is separate from packet validity.
module max_m10s_nav_records #(parameter bit OBSERVE_ONLY=1)(
    input logic clk,resetn,pps_seen,audit_complete,
    input logic [63:0] pps_ticks,
    input logic packet_valid,
    input logic [7:0] packet_class,packet_id,
    input logic [15:0] packet_len,
    input logic [4095:0] packet_payload,
    input logic [63:0] packet_start_ticks,packet_done_ticks,
    output logic record_push,have_record,
    output logic [1023:0] latest_record,
    output logic [31:0] packet_count,fix_count,duplicate_count,bad_nav_length_count
);
    logic have_epoch;
    logic [31:0] previous_itow;
    wire [31:0] itow=packet_payload[31:0];
    wire itow_range_ok=itow<604800000;
    wire duplicate=have_epoch && itow==previous_itow;
    wire [31:0] delta=itow>=previous_itow ? itow-previous_itow : 32'd604800000-previous_itow+itow;
    wire fix_ok=(packet_payload[20*8+:8]==3 || packet_payload[20*8+:8]==4) && packet_payload[21*8];
    wire [7:0] flags={1'b0,itow_range_ok,OBSERVE_ONLY,have_epoch && delta==100,duplicate,audit_complete,pps_seen,fix_ok};
    always_ff @(posedge clk) begin
        if(!resetn) begin record_push<=0;have_record<=0;latest_record<=0;packet_count<=0;
            fix_count<=0;duplicate_count<=0;bad_nav_length_count<=0;have_epoch<=0;previous_itow<=0;end
        else begin
            record_push<=0;
            if(packet_valid && packet_class==1 && packet_id==7) begin
                if(packet_len!=92) bad_nav_length_count<=bad_nav_length_count+1;
                else begin
                    record_push<=1;have_record<=1;packet_count<=packet_count+1;
                    if(fix_ok) fix_count<=fix_count+1;
                    if(duplicate) duplicate_count<=duplicate_count+1;
                    latest_record<={packet_payload[735:0],have_epoch && itow_range_ok ? delta:32'd0,
                        pps_ticks,packet_done_ticks,packet_start_ticks,packet_count+32'd1,flags,8'd1,16'h4e47};
                    if(itow_range_ok) begin have_epoch<=1;previous_itow<=itow;end
                end
            end
        end
    end
endmodule
