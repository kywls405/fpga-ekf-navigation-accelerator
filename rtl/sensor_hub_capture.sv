// Observe only the final native-stream acceptance. This is NOT an EKF tap.
module sensor_hub_capture(
    input wire aclk,aresetn,
    input wire [63:0] time_ticks,
    input wire accept,
    input wire [7:0] source,
    input wire [1023:0] data,
    input wire [127:0] keep,
    input wire last,
    output logic [127:0] accepted_counts,valid_counts,invalid_counts,
    output logic [4095:0] latest_records,
    output logic [255:0] latest_source_ticks,latest_accept_ticks,
    output logic [127:0] latest_sequences,
    output logic [3:0] have_record,latest_valid,
    output logic [31:0] bad_format_count
);
    import sensor_hub_pkg::*;
    wire record_format_ok=format_ok(source,data,keep,last);
    wire record_valid=record_format_ok && native_valid(source,data);
    always_ff @(posedge aclk) begin
        if(!aresetn) bad_format_count<=0;
        else if(accept && !record_format_ok) bad_format_count<=bad_format_count+1;
    end
    // Constant bank slices remove the dynamic packed-array read/modify/write.
    // Each counter still wraps at 32 bits; every accepted byte is preserved.
    for(genvar lane=0;lane<4;lane++) begin:g_capture
        localparam logic [7:0] LANE_SOURCE=8'(lane+1);
        always_ff @(posedge aclk) begin
            if(!aresetn) begin
                accepted_counts[lane*32+:32]<=0;
                valid_counts[lane*32+:32]<=0;
                invalid_counts[lane*32+:32]<=0;
                latest_records[lane*1024+:1024]<=0;
                latest_source_ticks[lane*64+:64]<=0;
                latest_accept_ticks[lane*64+:64]<=0;
                latest_sequences[lane*32+:32]<=0;
                have_record[lane]<=0;latest_valid[lane]<=0;
            end else if(accept && source==LANE_SOURCE) begin
                accepted_counts[lane*32+:32]<=accepted_counts[lane*32+:32]+1;
                latest_records[lane*1024+:1024]<=data;
                latest_source_ticks[lane*64+:64]<=source_timestamp(LANE_SOURCE,data);
                latest_accept_ticks[lane*64+:64]<=time_ticks;
                latest_sequences[lane*32+:32]<=source_sequence(LANE_SOURCE,data);
                have_record[lane]<=1;latest_valid[lane]<=record_valid;
                if(record_valid) valid_counts[lane*32+:32]<=valid_counts[lane*32+:32]+1;
                else invalid_counts[lane*32+:32]<=invalid_counts[lane*32+:32]+1;
            end
        end
    end
endmodule
